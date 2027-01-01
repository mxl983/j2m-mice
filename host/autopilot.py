"""Policy autopilot: runs the trained policy (j2mouse.Brain, numpy only) on live Pico data.

Off until someone presses Start on the page (or POST /api/autopilot {"action": "start"}).
One control step per Pico "S" packet (50 Hz):

    S packet + latest ToF frames -> Measurements (sim conventions, see j2mouse/brain.py)
    -> Brain.step -> (v, w), capped by v_cap / w_cap
    -> LowLevelController (the sim's own controller: slew limits, kinematics, wheel PI, ToF
       safety limiter) at 50 Hz on the encoder speeds -> left / right duty -> "M a b"

Disabled ToF sensors (config "tof_enabled"): the policy still needs six sensors. "side" fills
front_left / front_right from side_left / side_right (they look within 12 deg of each other);
"none" reports them as "no target". Either way their frames never look new, so the motion
detector ignores them. scripts in j2-mouse tested both in the simulator before this was shipped.

It stops (motors brake, state "stopped: <reason>") on: Stop / manual drive, time limit, the page
not polling for 1.5 s, Pico telemetry late > 100 ms or gone, an enabled ToF sensor quiet > 250 ms,
IMU read failure, encoder-pin noise, or a wheel that doesn't follow its command (wrong motor /
encoder direction or mapping, dead encoder).
"""

from __future__ import annotations

import math
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
LATE_S = 0.10
TOF_QUIET_S = 0.25
HEARTBEAT_S = 1.5
CALIB_PACKETS = 50  # 1 s standing still: gyro bias + sign


class Autopilot:
    def __init__(self, link, cfg: dict):
        self.link, self.cfg = link, cfg
        self.st = link.state
        self.lock = threading.Lock()
        self.thread = None
        self.stop_evt = threading.Event()
        self.heartbeat = 0.0
        self.brain = None
        self.load_error = None
        self.status = dict(running=False, phase="off", reason="", steps=0)
        self.last_stop_reason = ""

    # ---------------- control from the web page ----------------
    def beat(self) -> None:
        self.heartbeat = time.time()

    def start(self, v_cap: float, w_cap: float, seconds: float, dry: bool = False) -> tuple[bool, str]:
        """dry: everything runs and is shown, but the motors stay braked."""
        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                return False, "already running"
            ok, why = self._precheck()
            if not ok:
                return False, why
            self.stop_evt.clear()
            self.beat()
            args = (max(0.05, min(float(v_cap), 2.5)), max(0.3, min(float(w_cap), 6.0)), max(1.0, min(float(seconds), 600.0)),
                    bool(dry))
            self.thread = threading.Thread(target=self._run_safe, args=args, daemon=True)
            self.thread.start()
            return True, "started"

    def stop(self, reason: str = "stop pressed") -> None:
        if self.thread is not None and self.thread.is_alive():
            self.last_stop_reason = reason
            self.stop_evt.set()
        self.link.stop()

    def running(self) -> bool:
        return self.thread is not None and self.thread.is_alive()

    def snapshot(self) -> dict:
        with self.lock:
            s = dict(self.status)
        s["running"] = self.running()
        s["policy"] = self.cfg["policy"]["npz"]
        s["load_error"] = self.load_error
        return s

    # ---------------- setup ----------------
    def _load(self):
        if self.brain is None:
            from j2mouse.brain import Brain  # numpy import: only when first needed
            self.brain = Brain(str((HERE.parent / self.cfg["policy"]["npz"]).resolve()), reflex=True)
        return self.brain

    def enabled(self) -> list[bool]:
        return [bool(x) for x in self.cfg["tof_enabled"]]

    def _precheck(self) -> tuple[bool, str]:
        st, now = self.st, time.time()
        if not st.connected or st.s is None or now - (st.s_wall or 0) > 0.2:
            return False, "Pico not connected / no telemetry"
        if not st.s["imu_ok"]:
            return False, "IMU not reading"
        if st.s["noise"]:
            return False, "encoder/INT1 noise flagged: fix wiring first"
        if st.tof_mask is not None and st.tof_mask != self.cfg_mask():
            return False, "ToF sensors are being switched (wait for the Pico to re-init)"
        for i, on in enumerate(self.enabled()):
            t = st.tof[i]
            if on and (t["wall"] is None or now - t["wall"] > TOF_QUIET_S):
                return False, f"ToF S{i + 1} has no fresh frames"
        try:
            self._load()
        except Exception as e:  # noqa: BLE001
            self.load_error = f"{type(e).__name__}: {e}"
            return False, f"policy failed to load: {self.load_error}"
        m = self.cfg["policy"]["sensor_map"]
        for name in ("front", "rear", "side_left", "side_right"):  # limiter + stand-ins need these
            s = int(m[name])
            if not self.enabled()[s - 1]:
                return False, f"{name} sensor (S{s}) must stay enabled: only front_left / front_right can be off"
        return True, ""

    def cfg_mask(self) -> int:
        return sum(1 << i for i, on in enumerate(self.enabled()) if on)

    def _set(self, **kw) -> None:
        with self.lock:
            self.status.update(kw)

    # ---------------- the loop ----------------
    def _run_safe(self, v_cap: float, w_cap: float, seconds: float, dry: bool) -> None:
        reason = "done"
        try:
            reason = self._run(v_cap, w_cap, seconds, dry)
        except Exception as e:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            reason = f"error: {type(e).__name__}: {e}"
        finally:
            self.link.stop()
            self._set(phase="stopped", reason=reason)
            self.st.note(f"autopilot stopped: {reason}")

    def _wait_packet(self, last_t: int | None, timeout: float):
        """Block until an S packet newer than last_t; returns (s, tof_copy) or None."""
        st = self.st
        with st.cond:
            ok = st.cond.wait_for(lambda: st.s is not None and st.s["t_us"] != last_t, timeout=timeout)
            if not ok:
                return None
            return dict(st.s), [(t["dist"], t["status"], t["t_us"], t["wall"]) for t in st.tof]

    def _run(self, v_cap: float, w_cap: float, seconds: float, dry: bool) -> str:
        import numpy as np
        from j2mouse.brain import Measurements, level_rows
        from j2mouse.controller import LowLevelController

        cfg, pc = self.cfg, self.cfg["policy"]
        brain = self._load()
        sc = brain.cfg
        R = sc.tof.resolution
        n_s = len(brain.sensors)
        smap = [int(pc["sensor_map"][name]) - 1 for name in brain.sensors]  # sim sensor k -> S index
        enabled = self.enabled()
        flips = [pc["zone_flip"].get(f"S{i + 1}", pc["zone_flip"]["default"]) for i in range(6)]
        fill = pc["disabled_fill"]
        sub = {brain.sensors.index("front_left"): brain.sensors.index("side_left"),
               brain.sensors.index("front_right"): brain.sensors.index("side_right")}
        circ = 2 * math.pi * cfg["wheel_radius_m"]
        cpr = cfg["encoder_cpr"]
        li = int(cfg["left_encoder"]) - 1
        esign = [-1 if cfg[f"invert_encoder_{k + 1}"] else 1 for k in range(2)]
        ctrl = LowLevelController(sc.controller, sc.wheels, sc.motor)
        r_wheel = sc.wheels.radius
        lim_s = (brain.sensors.index("front"), brain.sensors.index("rear"))
        lim_rows = [level_rows(sc, s) for s in lim_s]
        self._set(phase="calibrating", reason="", steps=0, v=0.0, w=0.0, duty=[0, 0], think_ms=0.0,
                  v_cap=v_cap, w_cap=w_cap, seconds=seconds, dry=dry, t=0.0, brain_state="idle", unwedges=0)

        # ---- 1 s standing still: gyro bias and which way up the IMU is ----
        self.link.stop()
        gz, az, encs, last = [], [], [], None
        while len(gz) < CALIB_PACKETS:
            if self.stop_evt.is_set():
                return self.last_stop_reason
            p = self._wait_packet(last, 0.3)
            if p is None:
                return "no telemetry during calibration"
            s, _ = p
            last = s["t_us"]
            gz.append(s["gyro"][2])
            az.append(s["accel"][2])
            encs.append(s["enc"])
        gz, az, encs = np.array(gz), np.array(az), np.array(encs)
        if gz.std() > 0.05 or np.abs(encs[-1] - encs[0]).max() > 20:
            return "robot moved during the 1 s calibration: keep it still and press Start again"
        sign_cfg = pc.get("gyro_z_sign", "auto")
        g_sign = (1.0 if az.mean() > 0 else -1.0) if sign_cfg == "auto" else float(sign_cfg)
        g_bias = float(gz.mean())
        self._set(phase="dry run (motors off)" if dry else "running", gyro_bias=round(g_bias, 4), gyro_sign=g_sign)

        # ---- control loop ----
        frozen = np.zeros(n_s)
        last_new = [time.time()] * 6
        last_tof_t = [None] * 6
        prev = None
        t0_wall = time.time()
        bad_track = [0.0, 0.0]
        lim_stamp = None
        step = skipped = 0
        while True:
            if self.stop_evt.is_set():
                return self.last_stop_reason
            p = self._wait_packet(last, LATE_S)
            now = time.time()
            if p is None:
                return f"Pico telemetry late > {LATE_S * 1e3:.0f} ms"
            s, tof = p
            dt = (s["t_us"] - last) / 1e6
            last = s["t_us"]
            if step and dt > 0.03:  # the Pi was slower than 50 Hz: packets in between were skipped
                skipped += int(round(dt / 0.02)) - 1
            if now - self.heartbeat > HEARTBEAT_S:
                return "web page stopped polling (closed or lost connection)"
            if now - t0_wall > seconds:
                return f"time limit ({seconds:.0f} s)"
            if not s["imu_ok"]:
                return "IMU read failed"
            if s["noise"]:
                return "encoder/INT1 edge storm (noisy wire)"
            for i in range(6):
                if enabled[i] and tof[i][2] is not None and tof[i][2] != last_tof_t[i]:
                    last_tof_t[i], last_new[i] = tof[i][2], now
                if enabled[i] and now - last_new[i] > TOF_QUIET_S:
                    return f"ToF S{i + 1} went quiet"

            # measurements in the simulator's conventions
            dist = np.full((n_s, R, R), sc.tof.max_range)
            valid = np.zeros((n_s, R, R), bool)
            stamps = frozen.copy()
            for k, si in enumerate(smap):
                if not enabled[si] or tof[si][0] is None:
                    continue
                d = np.array(tof[si][0], float).reshape(R, R) / 1000.0
                ok = np.isin(np.array(tof[si][1]).reshape(R, R), (5, 9)) & (d > 0)
                fr, fc = flips[si]
                if fr:
                    d, ok = d[::-1], ok[::-1]
                if fc:
                    d, ok = d[:, ::-1], ok[:, ::-1]
                dist[k], valid[k], stamps[k] = d, ok, tof[si][2] / 1e6
            for k, si in enumerate(smap):
                if not enabled[si] and fill == "side" and k in sub:
                    dist[k], valid[k] = dist[sub[k]], valid[sub[k]]
            enc = np.array([s["enc"][li], s["enc"][1 - li]], float) * np.array([esign[li], esign[1 - li]])
            wheels = np.zeros(2) if prev is None or dt <= 0 else (enc - prev) / cpr * circ / dt
            prev = enc
            gyro_z = g_sign * (s["gyro"][2] - g_bias)
            m = Measurements(s["t_us"] / 1e6, dist, valid, stamps, wheels, gyro_z)

            t_think = time.perf_counter()
            v, w = brain.reset(m) if step == 0 else brain.step(m)
            think = (time.perf_counter() - t_think) * 1e3
            v = float(np.clip(v, -v_cap, v_cap))
            w = float(np.clip(w, -w_cap, w_cap))

            # the sim's controller: safety limiter on the front / rear frames, then wheel PI
            st_lim = (stamps[lim_s[0]], stamps[lim_s[1]])
            if st_lim != lim_stamp:
                lim_stamp = st_lim
                free = [float(np.where(valid[k][r][:, 1:3], dist[k][r][:, 1:3], sc.tof.max_range).min())
                        for k, r in zip(lim_s, lim_rows)]
                ctrl.set_clearance(*free)
            dl, dr = ctrl.update(v, w, float(wheels[0]) / r_wheel, float(wheels[1]) / r_wheel, max(float(dt), 1e-3))
            if step == 0:
                dl = dr = 0.0
            if dry:
                self.link.stop()
            else:
                self.link.drive(dl, dr)
                self.link.push()

            # a wheel pushed hard that doesn't follow: wrong direction / mapping / dead encoder
            for k, (du, ref, meas) in enumerate(((dl, ctrl.wl_ref * r_wheel, wheels[0]), (dr, ctrl.wr_ref * r_wheel, wheels[1]))):
                wrong = abs(du) > 0.45 and abs(ref) > 0.15 and (meas * ref < 0 or abs(meas) < 0.03)
                bad_track[k] = bad_track[k] + dt if wrong and not dry else 0.0
                if bad_track[k] > 0.6:
                    side = ("left", "right")[k]
                    why = "turns the wrong way" if meas * ref < 0 else "doesn't turn (or its encoder reads nothing)"
                    return (f"{side} wheel {why} while driven at duty {du:+.2f}: check left_motor / invert_motor_* / "
                            f"left_encoder / invert_encoder_* with the Motors panel, wheels lifted")
            step += 1
            self._set(steps=step, skipped=skipped, t=round(now - t0_wall, 1), v=round(v, 3), w=round(w, 3),
                      duty=[round(dl, 3), round(dr, 3)], wheels=[round(float(x), 3) for x in wheels],
                      gyro_z=round(gyro_z, 3), think_ms=round(think, 2), brain_state=brain.state,
                      unwedges=brain.unwedges, limit=[round(ctrl.v_limit_fwd, 2), round(ctrl.v_limit_rev, 2)])
