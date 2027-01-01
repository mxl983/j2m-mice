"""Robot-side policy runtime for the Pi Zero 2: numpy only (no MuJoCo, torch or gymnasium).

    brain = Brain("out/policy_round15.npz")     # from scripts/export_policy.py
    v, w = brain.reset(m)                       # first measurement (fills the frame history)
    while running:                              # 50 Hz
        m = read_pico()                         # Measurements: ToF frames, encoders, gyro
        v, w = brain.step(m)                    # -> send (v m/s, ω rad/s) to the Pico

Per step this does exactly what training saw (`build_frame` is also what the sim's ObsBuilder
calls, and tests/test_brain.py checks the actions match the trained policy step for step):
ToF distances / max range, wheel speeds / wheel_v_max, gyro z / w_max, the previous action, the
motion detector's 48 values / 2 -> frame; frames at lags (0, 3, 6, 12, 25, 50) control steps ->
observation; normalise with the training running mean / variance (clip ±10) -> 2 × 128 tanh MLP
-> mean action clipped to [-1, 1] -> (v, ω).

Measurement conventions the Pico side must match (see `Measurements`):
  * ToF zone (row 0, col 0) is the TOP-LEFT zone as seen from BEHIND the sensor (looking out
    along it): highest elevation, most to the robot's left of that sensor. Rows go down, columns
    go right. The VL53L5CX's own zone order is mirrored relative to the scene (its lens flips the
    image); `zone_flip` remaps it. Check it on the bench: a box at the left edge of one sensor's
    view must shorten column 0 (`scripts/robot_run.py zones`).
  * Sensor order: `SENSORS` (the order of ToFConfig.mounts).
  * A zone with no valid target (target status not 5 / 9, or beyond max range): valid False; its
    distance is then ignored and replaced by max range, as in the sim.
  * stamps: each sensor's latest frame time, on the same clock as `t` (the Pico's clock is the
    natural choice). A stamp that does not change means "no new frame from that sensor".
  * Wheel speeds: encoder surface speed (m/s, + forward), averaged over the last control step,
    (left, right). Gyro z: rad/s, + counter-clockwise seen from above, bias-corrected if you can
    (training randomised an uncorrected bias of σ 0.03 rad/s).
"""

from __future__ import annotations

import dataclasses
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .config import SimConfig
from .motion import MotionDetector, level_rows  # noqa: F401 (re-export)


# ---- shared with the simulator (j2mouse/env.py ObsBuilder) ---------------------------------
def build_frame(cfg: SimConfig, motion: MotionDetector | None, t: float, dist: np.ndarray, valid: np.ndarray,
                stamps: np.ndarray, wheels_n: np.ndarray, gyro_n: np.ndarray, prev_action: np.ndarray) -> np.ndarray:
    """One frame of policy input. wheels_n = wheel speeds / wheel_v_max (2,), gyro_n = gyro z / w_max
    (1,), both already as measured (noise included); dist / valid (n_sensors, R, R); stamps (n_sensors,)."""
    c = cfg
    parts = [(dist / c.tof.max_range).ravel(), wheels_n, gyro_n, prev_action]
    if motion is not None:
        v = float(np.mean(wheels_n)) * c.controller.wheel_v_max
        w = float(gyro_n[0]) * c.controller.w_max
        parts.append(motion.update(t, v, w, stamps, dist, valid) / 2.0)
    return np.concatenate(parts).astype(np.float32)


class VisitMemory:
    """Where the robot has been lately (round 18): dead reckoning from the encoders + gyro, a
    0.25 m grid of last-visit times in that odometry frame, and an egocentric summary for the
    policy. Without it the policy (≈1 s of sensor history) cannot tell new floor from old and
    can circle one patch of a room for minutes (the 'trapped in the bedroom' report, seed 0).

    features() = 8 sectors (45°, sector 0 straight ahead, counter-clockwise) × 2 rings (0.35-1.2 m,
    1.2-2.5 m): how much of that patch was visited, weighted by recency exp(-age / TAU), as a
    covered-area fraction clipped to 1; then 'boredom' = time since the robot last entered a cell
    it had not visited for ≥ FRESH_AGE s, / BORED_S, clipped to 1. 17 numbers, in every
    observation once (not per lagged frame). Old visits fade (TAU), which also forgets the
    odometry drift: only the last minute or so has to be roughly right. Costs a few hundred
    numpy flops per step on the Pi."""

    CELL = 0.25  # m
    TAU = 45.0  # s, recency decay
    FRESH_AGE = 60.0  # s: a cell not visited for this long counts as new again
    BORED_S = 30.0
    RINGS = (0.35, 1.2, 2.5)  # m
    SECTORS = 8
    N = 2 * 8 + 1
    PRUNE_AGE = 150.0  # s: forget cells older than this

    def __init__(self):
        r0, r1, r2 = self.RINGS
        sec = 2 * math.pi / self.SECTORS
        self.bin_area = np.array([(r1 ** 2 - r0 ** 2) * sec / 2] * self.SECTORS + [(r2 ** 2 - r1 ** 2) * sec / 2] * self.SECTORS)
        self.clear()

    def clear(self) -> None:
        self.t = None
        self.x = self.y = self.th = 0.0
        self.index: dict[tuple[int, int], int] = {}
        self.cxy = np.zeros((0, 2))
        self.ct = np.zeros(0)
        self.t_new = 0.0
        self.last_prune = 0.0

    def update(self, t: float, v: float, w: float) -> None:
        """t: now (s); v (m/s, mean wheel speed) and w (rad/s, gyro z) measured over the last step."""
        if self.t is None:
            self.t = self.t_new = self.last_prune = t
        else:
            dt = t - self.t
            th = self.th + 0.5 * w * dt
            self.x += v * math.cos(th) * dt
            self.y += v * math.sin(th) * dt
            self.th = (self.th + w * dt + math.pi) % (2 * math.pi) - math.pi
            self.t = t
        c = (int(math.floor(self.x / self.CELL)), int(math.floor(self.y / self.CELL)))
        k = self.index.get(c)
        if k is None:
            self.index[c] = len(self.ct)
            self.cxy = np.vstack([self.cxy, [(c[0] + 0.5) * self.CELL, (c[1] + 0.5) * self.CELL]])
            self.ct = np.append(self.ct, t)
            self.t_new = t
        else:
            if t - self.ct[k] >= self.FRESH_AGE:
                self.t_new = t
            self.ct[k] = t
        if t - self.last_prune > 10.0:
            self.last_prune = t
            keep = t - self.ct < self.PRUNE_AGE
            if not keep.all():
                self.cxy, self.ct = self.cxy[keep], self.ct[keep]
                cells = np.floor(self.cxy / self.CELL).astype(int)
                self.index = {(int(a), int(b)): i for i, (a, b) in enumerate(cells)}

    def features(self) -> np.ndarray:
        out = np.zeros(self.N, np.float32)
        if self.t is None:
            return out
        dx, dy = self.cxy[:, 0] - self.x, self.cxy[:, 1] - self.y
        r = np.hypot(dx, dy)
        r0, r1, r2 = self.RINGS
        m = (r >= r0) & (r < r2)
        if m.any():
            ang = (np.arctan2(dy[m], dx[m]) - self.th + math.pi / self.SECTORS) % (2 * math.pi)
            sec = np.minimum((ang / (2 * math.pi / self.SECTORS)).astype(int), self.SECTORS - 1)
            b = sec + self.SECTORS * (r[m] >= r1)
            acc = np.zeros(2 * self.SECTORS)
            np.add.at(acc, b, np.exp(-(self.t - self.ct[m]) / self.TAU) * self.CELL ** 2)
            out[:-1] = np.minimum(acc / self.bin_area, 1.0)
        out[-1] = min((self.t - self.t_new) / self.BORED_S, 1.0)
        return out


def memory_update(mem: VisitMemory, cfg: SimConfig, t: float, wheels_n: np.ndarray, gyro_n: np.ndarray) -> None:
    """Feed one control step's measured wheel speeds / gyro (normalised, as in build_frame)."""
    mem.update(t, float(np.mean(wheels_n)) * cfg.controller.wheel_v_max, float(gyro_n[0]) * cfg.controller.w_max)


def action_to_command(a: np.ndarray, sim_cfg: SimConfig, v_reverse: float) -> tuple[float, float]:
    a0, a1 = float(np.clip(a[0], -1, 1)), float(np.clip(a[1], -1, 1))
    v = a0 * (sim_cfg.controller.v_max if a0 >= 0 else v_reverse)
    return v, a1 * sim_cfg.controller.w_max


def config_to_dict(cfg: SimConfig) -> dict:
    return dataclasses.asdict(cfg)


def config_from_dict(d: dict) -> SimConfig:
    """Inverse of config_to_dict (tuples come back from JSON as lists)."""
    def tup(v):
        return tuple(tup(x) for x in v) if isinstance(v, (list, tuple)) else v

    def build(cls, val):
        proto, kw = cls(), {}
        for f in dataclasses.fields(cls):
            if f.name in val:
                sub = getattr(proto, f.name)
                kw[f.name] = (build(type(sub), val[f.name]) if dataclasses.is_dataclass(sub)
                              else tup(val[f.name]) if isinstance(sub, tuple) else val[f.name])
        return cls(**kw)
    return build(SimConfig, d)


# ---- robot side ------------------------------------------------------------------------------
@dataclass
class Measurements:
    t: float  # s, now (end of the control step that just ran)
    dist: np.ndarray  # (n_sensors, R, R) m, each sensor's latest frame
    valid: np.ndarray  # (n_sensors, R, R) bool
    stamps: np.ndarray  # (n_sensors,) s, when each latest frame was taken
    wheels: np.ndarray  # (2,) m/s, (left, right) encoder surface speed over the last step
    gyro_z: float  # rad/s


class StuckReflex:
    """Unwedge reflex around the policy (the policy never learned one: 60 s training episodes
    almost never hold a long wedge; in 5-minute sim roams it pushed into a door-jamb corner with
    slipping wheels for 2+ minutes).

    Stuck = for the last WINDOW s it was trying to move (mean |a_v| > EFFORT_V or mean |a_w| >
    EFFORT_W) yet the scene did not change (median change of the top two rows of ToF zones,
    valid then and now, < STILL_M) and it did not turn (|mean gyro| < STILL_W). Then: reverse
    turning away from the nearer side (skipped if something is right behind), spin, hand back.
    A second trigger soon after turns the other way and reverses longer. Works on normalised
    actions; the executed action is what the next frame's "previous action" carries, as in training."""

    WINDOW = 3.0  # s (2 s fired ~0.3 / min during cat play for some policies, pushing into a corner)
    EFFORT_V, EFFORT_W = 0.25, 0.3  # normalised action
    STILL_M, STILL_W = 0.03, 0.3  # m, rad/s
    BACK_S, SPIN_S, COOLDOWN_S, REPEAT_S = 0.7, 0.45, 2.0, 8.0

    def __init__(self, cfg: SimConfig, dt: float):
        self.n = int(round(self.WINDOW / dt))
        self.dt = dt
        names = [m[0] for m in cfg.tof.mounts]
        self.front, self.rear = names.index("front"), names.index("rear")
        self.fl, self.fr = names.index("front_left"), names.index("front_right")
        self.clear()

    def clear(self) -> None:
        self.D, self.V, self.A, self.G = [], [], [], []
        self.plan: list[np.ndarray] = []
        self.cool = 0.0
        self.last_t, self.sign, self.count = -1e9, 1.0, 0

    def _stuck(self) -> bool:
        if len(self.D) < self.n:
            return False
        A = np.array(self.A)
        if not (np.abs(A[:, 0]).mean() > self.EFFORT_V or np.abs(A[:, 1]).mean() > self.EFFORT_W):
            return False
        if abs(float(np.mean(self.G))) > self.STILL_W:
            return False
        ok = self.V[0] & self.V[-1]
        if ok.sum() < 8:
            return False
        return float(np.median(np.abs(self.D[-1] - self.D[0])[ok])) < self.STILL_M

    def _maneuver(self, m: "Measurements", t: float) -> None:
        d = np.where(m.valid, m.dist, 9.0)[:, :2]  # top two rows
        left = min(d[self.fl].min(), d[self.front][:, :2].min())
        right = min(d[self.fr].min(), d[self.front][:, 2:].min())
        repeat = t - self.last_t < self.REPEAT_S
        self.sign = -self.sign if repeat else (1.0 if right < left else -1.0)  # + = turn left
        self.count = self.count + 1 if repeat else 1
        back = 0.0 if d[self.rear].min() < 0.12 else self.BACK_S * min(self.count, 3)
        nb, ns = int(round(back / self.dt)), int(round(self.SPIN_S * min(self.count, 3) / self.dt))
        self.plan = [np.array([-0.5, 0.4 * self.sign], np.float32)] * nb + [np.array([0.0, 0.8 * self.sign], np.float32)] * ns
        self.last_t = t

    def update(self, m: "Measurements", action: np.ndarray) -> np.ndarray:
        """m: the latest measurements; action: the policy's. Returns the action to execute."""
        self.D.append(np.asarray(m.dist, float)[:, :2].ravel())
        self.V.append(np.asarray(m.valid, bool)[:, :2].ravel())
        self.G.append(float(m.gyro_z))
        if self.plan:
            out = self.plan.pop(0)
        else:
            self.cool -= self.dt
            if self.cool <= 0 and self._stuck():
                self._maneuver(m, m.t)
                self.cool = self.COOLDOWN_S + len(self.plan) * self.dt
                self.D, self.V, self.A, self.G = [], [], [], []
                out = self.plan.pop(0)
            else:
                out = action
        self.A.append(np.asarray(out, float))
        for buf in (self.D, self.V, self.A, self.G):
            del buf[: max(len(buf) - self.n, 0)]
        return np.asarray(out, np.float32)

    @property
    def active(self) -> bool:
        return bool(self.plan)


class StartleReflex:
    """Hard-wired escape from FAST approaches (round 18, the user's goal: a cat or a person coming at
    the mouse fast scares it into running; slow approaches don't matter). Like a real mouse's
    looming response it bypasses the learned policy: rounds 18-18d could not teach a 4×4-ToF
    policy to recognise and flee fast approaches without the lesson leaking into all its driving.

    Trigger: the motion detector (free-space violation, motion.py) reports an intrusion of at least
    TRIG_SPEED m/s within TRIG_RANGE m on at least TRIG_K of the last TRIG_N control steps (one-frame
    flicker of chair legs can't fire). Threat bearing = speed-weighted mean bearing of the firing
    zones. Escape: score each sensor's look direction by its free range (level rows, capped 2 m),
    how directly it points away from the threat, and how far it is to turn; turn in place to it,
    then sprint, slower when the way is short (the Pico's limiter still caps speed near
    obstacles), for SPRINT_S; hand back; COOLDOWN_S before it can fire again. Normalised actions,
    like StuckReflex."""

    TRIG_SPEED, TRIG_RANGE = 0.8, 2.5  # m/s, m
    TRIG_N, TRIG_K = 6, 4  # control steps
    SPRINT_S, TURN_MAX_S, COOLDOWN_S = 1.0, 0.6, 1.0
    V_SPRINT = 1.8  # m/s cap

    def __init__(self, cfg: SimConfig, dt: float, v_reverse: float):
        from .robot import sensor_mounts
        self.cfg, self.dt, self.v_reverse = cfg, dt, v_reverse
        tc = cfg.tof
        R = tc.resolution
        half = math.tan(math.radians(tc.fov_deg) / 2)
        zw = 2 * half / R
        col_ang = np.arctan(half - (np.arange(R) + 0.5) * zw)  # col 0 = leftmost = +angle
        self.yaw = np.array([m["yaw"] for m in sensor_mounts(cfg)])
        rows = MotionDetector.ROWS
        self.zone_bearing = np.array([[self.yaw[s] + col_ang[c] for _ in rows for c in range(R)] for s in range(len(self.yaw))])
        self.zone_rc = [(r, c) for r in rows for c in range(R)]
        self.level = [level_rows(cfg, s) for s in range(len(self.yaw))]
        self.clear()

    def clear(self) -> None:
        self.hits: list[bool] = []
        self.plan: list[np.ndarray] = []
        self.cool = 0.0
        self.count = 0
        self.last_bearing = None

    def _escape(self, m: "Measurements", threat: float) -> None:
        d = np.where(m.valid, m.dist, self.cfg.tof.max_range)
        c = self.cfg.controller
        best = None
        for s, yaw in enumerate(self.yaw):
            clear = float(np.min(d[s][self.level[s]][:, 1:3]))  # middle columns ≈ robot width
            away = math.cos((yaw - (threat + math.pi) + math.pi) % (2 * math.pi) - math.pi)
            score = min(clear, 2.0) + 1.2 * away - 0.25 * abs(yaw)
            if clear < 0.35:
                score -= 3.0
            if best is None or score > best[0]:
                best = (score, yaw, clear)
        _, yaw, clear = best
        n_turn = int(min(abs(yaw) / 5.5, self.TURN_MAX_S) / self.dt)
        w = math.copysign(1.0, yaw) if abs(yaw) > 0.2 else 0.0
        v = min(self.V_SPRINT, 0.4 + 1.0 * max(clear - 0.3, 0.0))
        self.plan = [np.array([0.0, w], np.float32)] * n_turn + \
                    [np.array([v / c.v_max, 0.0], np.float32)] * int(self.SPRINT_S / self.dt)

    def update(self, m: "Measurements", motion_out: np.ndarray | None, action: np.ndarray) -> np.ndarray:
        if motion_out is None:
            return action
        sp = np.asarray(motion_out, float).reshape(len(self.yaw), -1)
        d = np.where(m.valid, m.dist, 9.0)
        rng = np.array([[d[s][r, c] for (r, c) in self.zone_rc] for s in range(len(self.yaw))])
        fire = (sp >= self.TRIG_SPEED) & (rng <= self.TRIG_RANGE)
        self.hits.append(bool(fire.any()))
        del self.hits[: max(len(self.hits) - self.TRIG_N, 0)]
        if fire.any():
            wgt = np.where(fire, sp, 0.0)
            self.last_bearing = float(np.angle(np.sum(wgt * np.exp(1j * self.zone_bearing))))
        if self.plan:
            return self.plan.pop(0)
        self.cool -= self.dt
        if self.cool <= 0 and sum(self.hits) >= self.TRIG_K and self.last_bearing is not None:
            self._escape(m, self.last_bearing)
            self.count += 1
            self.cool = self.COOLDOWN_S + len(self.plan) * self.dt
            self.hits = []
            return self.plan.pop(0)
        return action

    @property
    def active(self) -> bool:
        return bool(self.plan)


class ThreatDetector:
    """IDLE <-> SCARED switch (round 20): a small network trained supervised on simulator labels
    (scripts/train_detector.py) says P(something is coming at me fast) and from where, from the same
    frame history the policy sees (minus the previous action). SCARED is entered when P >= threshold
    on enter_n consecutive steps and left after hold_s s with P below it.

    Per step: frames at the lags -> keep columns -> (x - mean) / std -> ReLU MLP -> (logit, cos, sin).
    """

    def __init__(self, path: str | Path):
        z = np.load(path, allow_pickle=False)
        self.meta = json.loads(str(z["meta"]))
        self.lags = tuple(self.meta["lags"])
        self.keep = np.asarray(self.meta["keep"], int)
        self.mean, self.std = z["mean"].astype(np.float64), z["std"].astype(np.float64)
        self.layers = [(z[f"W{i}"].astype(np.float64), z[f"b{i}"].astype(np.float64)) for i in range(int(z["n_layers"]))]
        self.threshold = float(self.meta["threshold"])
        self.enter_n, self.hold_s = int(self.meta["enter_n"]), float(self.meta["hold_s"])
        self.clear()

    def clear(self) -> None:
        self.p, self.bearing = 0.0, 0.0
        self.scared = False
        self.run = 0
        self.quiet_s = 0.0
        self.entries = 0

    def update(self, hist: list[np.ndarray], dt: float) -> bool:
        """hist: the frame history (oldest first, newest last), as Brain keeps it."""
        x = np.concatenate([hist[-1 - lag][self.keep] for lag in self.lags])
        h = (x - self.mean) / self.std
        for W, b in self.layers[:-1]:
            h = np.maximum(W @ h + b, 0.0)
        W, b = self.layers[-1]
        o = W @ h + b
        self.p = float(1.0 / (1.0 + math.exp(-float(np.clip(o[0], -30, 30)))))
        hi = self.p >= self.threshold
        if hi:
            self.bearing = float(math.atan2(o[2], o[1]))
        self.run = self.run + 1 if hi else 0
        if not self.scared and self.run >= self.enter_n:
            self.scared, self.quiet_s = True, 0.0
            self.entries += 1
        elif self.scared:
            self.quiet_s = 0.0 if hi else self.quiet_s + dt
            if self.quiet_s >= self.hold_s:
                self.scared = False
        return self.scared


class Brain:
    def __init__(self, path: str | Path, reflex: bool = True, startle: bool = False,
                 detector: str | Path | None = None, escape: str | Path | None = None):
        """path: the (IDLE) policy. Round 20: detector = ThreatDetector .npz (IDLE / SCARED state);
        escape = the SCARED policy .npz (scripts/train_escape.py), used while SCARED. Its input is
        the idle input + the detector's (P, cos, sin of the threat bearing)."""
        z = np.load(path, allow_pickle=False)
        self.meta = json.loads(str(z["meta"]))
        self.cfg = config_from_dict(self.meta["sim_cfg"])
        self.lags = tuple(self.meta["lags"])
        self.v_reverse = float(self.meta["v_reverse"])
        self.sensors = tuple(self.meta["sensors"])
        self.mean, self.std = z["mean"].astype(np.float64), np.sqrt(z["var"].astype(np.float64) + float(z["eps"]))
        self.clip = float(z["clip"])
        self.layers = [(z[f"W{i}"].astype(np.float64), z[f"b{i}"].astype(np.float64)) for i in range(int(z["n_layers"]))]
        self.aux = (z["aux_W"], z["aux_b"]) if "aux_W" in z else None
        self.motion = MotionDetector(self.cfg) if self.meta["approach"] else None
        self.memory = VisitMemory() if self.meta.get("memory") else None
        self.hist: list[np.ndarray] = []
        self.action = np.zeros(2, np.float32)
        self.threat = 0.0  # aux head: P(fast cat close), debugging only (not used for control)
        self.obs_dim = int(self.mean.shape[0])
        self.reflex = StuckReflex(self.cfg, self.cfg.control_dt) if reflex else None
        self.startle = (StartleReflex(self.cfg, self.cfg.control_dt, self.v_reverse)
                        if startle and self.motion is not None else None)
        self.policy_action = self.action.copy()  # what the network asked for (logging)
        self.unwedges = 0
        self.detector = ThreatDetector(detector) if detector else None  # round 20: IDLE / SCARED
        self.escape = None
        if escape:
            assert self.detector is not None, "the escape policy needs the threat detector"
            e = np.load(escape, allow_pickle=False)
            self.escape = dict(mean=e["mean"].astype(np.float64), std=np.sqrt(e["var"].astype(np.float64) + float(e["eps"])),
                               clip=float(e["clip"]),
                               layers=[(e[f"W{i}"].astype(np.float64), e[f"b{i}"].astype(np.float64)) for i in range(int(e["n_layers"]))])
            assert self.escape["mean"].shape[0] == self.obs_dim + 3, "escape policy input != idle input + 3"

    @property
    def state(self) -> str:
        return "scared" if self.detector is not None and self.detector.scared else "idle"

    # the deployed controller
    def _frame(self, m: Measurements) -> np.ndarray:
        c = self.cfg.controller
        dist = np.where(m.valid, np.clip(m.dist, self.cfg.tof.min_range, self.cfg.tof.max_range), self.cfg.tof.max_range)
        wheels_n, gyro_n = np.asarray(m.wheels, float) / c.wheel_v_max, np.array([m.gyro_z / c.w_max])
        if self.memory is not None:
            memory_update(self.memory, self.cfg, m.t, wheels_n, gyro_n)
        return build_frame(self.cfg, self.motion, m.t, dist, np.asarray(m.valid, bool), np.asarray(m.stamps, float),
                           wheels_n, gyro_n, self.action)

    def _act(self, m: Measurements) -> tuple[float, float]:
        if self.detector is not None:
            self.detector.update(self.hist, self.cfg.control_dt)
        obs = np.concatenate([self.hist[-1 - lag] for lag in self.lags]
                             + ([self.memory.features()] if self.memory is not None else []))
        if self.escape is not None and self.detector.scared:  # SCARED: the escape policy drives
            d = self.detector
            e = self.escape
            obs = np.concatenate([obs, [d.p, math.cos(d.bearing), math.sin(d.bearing)]])
            h = np.clip((obs - e["mean"]) / e["std"], -e["clip"], e["clip"])
            for W, b in e["layers"][:-1]:
                h = np.tanh(W @ h + b)
            W, b = e["layers"][-1]
            x = W @ h + b
        else:
            h = np.clip((obs - self.mean) / self.std, -self.clip, self.clip)
            for W, b in self.layers[:-1]:
                h = np.tanh(W @ h + b)
            W, b = self.layers[-1]
            x = W @ h + b
            if self.aux is not None:
                self.threat = float(1.0 / (1.0 + math.exp(-float(self.aux[0][0] @ h + self.aux[1][0]))))
        self.policy_action = np.clip(x, -1.0, 1.0).astype(np.float32)
        self.action = self.policy_action
        startled = False
        if self.startle is not None:
            self.action = self.startle.update(m, self.motion.out.ravel(), self.policy_action)
            startled = self.action is not self.policy_action
        if self.reflex is not None and not startled:
            was = self.reflex.active
            self.action = self.reflex.update(m, self.policy_action)
            self.unwedges += int(self.reflex.active and not was)
        return action_to_command(self.action, self.cfg, self.v_reverse)

    def reset(self, m: Measurements) -> tuple[float, float]:
        if self.motion is not None:
            self.motion.clear()
        if self.memory is not None:
            self.memory.clear()
        self.action = np.zeros(2, np.float32)
        if self.reflex is not None:
            self.reflex.clear()
        if self.startle is not None:
            self.startle.clear()
        if self.detector is not None:
            self.detector.clear()
        f = self._frame(m)
        self.hist = [f] * (max(self.lags) + 1)
        return self._act(m)

    def step(self, m: Measurements) -> tuple[float, float]:
        self.hist.append(self._frame(m))
        del self.hist[: len(self.hist) - (max(self.lags) + 1)]
        return self._act(m)


def zone_flip(frame: np.ndarray, rows: bool, cols: bool) -> np.ndarray:
    """Remap one sensor's (R, R) zones from the part's order to the sim's (see module docstring)."""
    f = frame[::-1] if rows else frame
    return f[:, ::-1] if cols else f
