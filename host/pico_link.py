"""Serial link to the Pico 2 firmware (firmware/src/main.c documents the line protocol).

A background thread keeps the port open (reconnecting after unplug / reflash), parses every line
into `PicoState`, and the motor duty is re-sent at 20 Hz while fresh (the firmware stops the
motors by itself if commands stop for 400 ms; this side stops them after 300 ms of no drive input).
"""

from __future__ import annotations

import math
import random
import threading
import time
from collections import deque

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # --fake works without pyserial
    serial = None

N_TOF = 6
PICO_VID = 0x2E8A
SDK_CDC_PID = 0x0009  # Pico SDK USB serial on RP2350 (MicroPython boards use other PIDs)
PRODUCT = "j2m-mouse"  # set in firmware/CMakeLists.txt
DRIVE_FRESH_S = 0.3


def find_port() -> str | None:
    """Our firmware only: never open another Pico on the same Pi (e.g. a MicroPython motor board)."""
    if serial is None:
        return None
    ports = list_ports.comports()
    for p in ports:
        if p.vid == PICO_VID and p.product == PRODUCT:
            return p.device
    for p in ports:  # firmware flashed before the product name existed
        if p.vid == PICO_VID and p.pid == SDK_CDC_PID and (p.product or "") == "Pico":
            return p.device
    return None


class PicoState:
    def __init__(self, zones: int = 16):
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)  # notified on every S packet (autopilot pacing)
        self.zones = zones
        self.tof_mask = None  # as the firmware reports it ("I tof_mask"); None = unknown / old fw
        self.connected = False
        self.port = None
        self.fw = None
        self.i2c_hz = None
        self.scan: list[str] = []
        self.imu_name = "unknown"
        self.imu_addr = None
        self.reset = None
        self.tof = [dict(id=i + 1, state="unknown", addr=None, msg="", dist=None, status=None, t_us=None,
                         wall=None, times=deque(maxlen=60)) for i in range(N_TOF)]
        self.s = None  # last S packet (dict)
        self.s_wall = None
        self.s_times = deque(maxlen=100)
        self.enc_hist = deque(maxlen=12)  # (t_s, enc1, enc2) for speed
        self.log = deque(maxlen=120)
        self.bad_lines = 0

    # ---- parsing ----
    def feed(self, line: str) -> None:
        parts = line.split()
        if not parts:
            return
        now = time.time()
        try:
            kind = parts[0]
            if kind == "S" and len(parts) >= 20:
                v = parts[1:]
                s = dict(t_us=int(v[0]), enc=[int(v[1]), int(v[2])], adc=int(v[3]),
                         edges=[int(v[4]), int(v[5]), int(v[6]), int(v[7])], bad=[int(v[8]), int(v[9])],
                         gyro=[float(x) for x in v[10:13]], accel=[float(x) for x in v[13:16]],
                         imu_ok=v[16] == "1", duty=[int(v[17]), int(v[18])],
                         int1=int(v[19]) if len(v) > 19 else None,
                         noise=int(v[20]) if len(v) > 20 else 0)
                with self.lock:
                    self.s, self.s_wall = s, now
                    self.s_times.append(now)
                    self.enc_hist.append((s["t_us"] / 1e6, s["enc"][0], s["enc"][1], s["int1"] or 0))
                    self.cond.notify_all()
            elif kind == "F":
                i = int(parts[1]) - 1
                z = (len(parts) - 3) // 2
                d = [int(x) for x in parts[3:3 + z]]
                st = [int(x) for x in parts[3 + z:3 + 2 * z]]
                with self.lock:
                    t = self.tof[i]
                    t.update(dist=d, status=st, t_us=int(parts[2]), wall=now)
                    t["times"].append(now)
                    if t["state"] != "ok":
                        t["state"] = "ok"
            elif kind == "I":
                self._info(parts[1:], line)
            else:
                self.bad_lines += 1
        except (ValueError, IndexError):
            self.bad_lines += 1

    def _info(self, p: list[str], line: str) -> None:
        with self.lock:
            self.log.append(f"{time.strftime('%H:%M:%S')} {line[2:]}")
            key = p[0] if p else ""
            if key in ("fw", "boot"):
                self.fw = " ".join(p[1:])
                if key == "boot":
                    self.tof_mask = None
            elif key == "reset":
                self.reset = " ".join(p[1:])
            elif key == "tof_mask":
                self.tof_mask = int(p[1], 16)
            elif key == "i2c_hz":
                self.i2c_hz = int(p[1])
            elif key == "scan":
                self.scan = p[1:]
            elif key in ("imu", "imu_detect"):
                self.imu_addr = p[-1]
                self.imu_name = " ".join(p[1:-1])
            elif key == "tof" and len(p) >= 4:
                t = self.tof[int(p[1]) - 1]
                t.update(state=p[2], addr=p[3], msg=" ".join(p[4:]))

    def note(self, text: str) -> None:
        with self.lock:
            self.log.append(f"{time.strftime('%H:%M:%S')} host: {text}")

    # ---- view ----
    def snapshot(self, cfg: dict) -> dict:
        now = time.time()
        with self.lock:
            tof = []
            for t in self.tof:
                times = [x for x in t["times"] if now - x < 1.0]
                tof.append(dict(id=t["id"], name=cfg["tof_names"][t["id"] - 1], state=t["state"], addr=t["addr"],
                                msg=t["msg"], dist=t["dist"], status=t["status"], hz=len(times),
                                age_ms=None if t["wall"] is None else round((now - t["wall"]) * 1e3)))
            s = self.s
            out = dict(connected=self.connected, port=self.port, fw=self.fw, reset=self.reset, tof_mask=self.tof_mask, i2c_hz=self.i2c_hz, scan=self.scan,
                       imu=dict(name=self.imu_name, addr=self.imu_addr), tof=tof, log=list(self.log)[-80:],
                       status_hz=len([x for x in self.s_times if now - x < 1.0]), bad_lines=self.bad_lines,
                       s_age_ms=None if self.s_wall is None else round((now - self.s_wall) * 1e3))
            if s is not None:
                out.update(self._derived(s, cfg))
        return out

    def _derived(self, s: dict, cfg: dict) -> dict:
        h = self.enc_hist
        cps, int1_hz = [0.0, 0.0], 0.0
        if len(h) >= 2 and h[-1][0] > h[0][0]:
            dt = h[-1][0] - h[0][0]
            cps = [(h[-1][1] - h[0][1]) / dt, (h[-1][2] - h[0][2]) / dt]
            int1_hz = (h[-1][3] - h[0][3]) / dt
        circ = 2 * math.pi * cfg["wheel_radius_m"]
        encs = []
        for k in range(2):
            sign = -1 if cfg[f"invert_encoder_{k + 1}"] else 1
            encs.append(dict(count=sign * s["enc"][k], cps=round(sign * cps[k], 1),
                             mps=round(sign * cps[k] / cfg["encoder_cpr"] * circ, 3),
                             edges_a=s["edges"][2 * k], edges_b=s["edges"][2 * k + 1], bad=s["bad"][k]))
        pin_v = s["adc"] * 3.3 / 4095
        return dict(enc=encs, adc=dict(raw=s["adc"], pin_v=round(pin_v, 3), scaled_v=round(pin_v * cfg["adc_divider"], 3)),
                    gyro=s["gyro"], accel=s["accel"], imu_ok=s["imu_ok"], int1=s["int1"], int1_hz=round(int1_hz),
                    noise=[n for k, n in enumerate(("E1A", "E1B", "E2A", "E2B", "INT1")) if s["noise"] >> k & 1], duty=s["duty"], pico_t=s["t_us"] / 1e6)


class PicoLink:
    def __init__(self, cfg: dict, fake: bool = False):
        self.cfg = cfg
        self.state = PicoState()
        self.fake = fake
        self.ser = None
        self.wlock = threading.Lock()
        self.duty = (0, 0)
        self.duty_t = 0.0
        self.stop_evt = threading.Event()
        self._fake = FakePico() if fake else None
        self.mask_sent = 0.0

    def start(self) -> None:
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._driver, daemon=True).start()

    def close(self) -> None:
        self.stop_evt.set()
        self.send("M 0 0")

    # ---- commands ----
    def send(self, line: str) -> None:
        if self.fake:
            self._fake.command(line)
            return
        with self.wlock:
            if self.ser is not None:
                try:
                    self.ser.write((line + "\n").encode())
                except Exception:
                    pass

    def set_duty(self, a: int, b: int) -> None:
        m = int(self.cfg["max_duty"])
        self.duty = (max(-m, min(m, int(a))), max(-m, min(m, int(b))))
        self.duty_t = time.time()

    def push(self) -> None:
        """Send the current duty now instead of waiting for the 20 Hz resend."""
        a, b = self.duty
        self.send(f"M {a} {b}")

    def wanted_mask(self) -> int:
        return sum(1 << i for i, on in enumerate(self.cfg["tof_enabled"]) if on)

    def _sync_mask(self) -> None:
        """Switch ToF sensors on / off to match config "tof_enabled" (firmware 0.4+ reports its mask)."""
        st, want = self.state, self.wanted_mask()
        if st.tof_mask is None or st.tof_mask == want or time.time() - self.mask_sent < 20.0:
            return
        self.mask_sent = time.time()
        st.note(f"switching ToF sensors to mask 0x{want:02x} (config tof_enabled), Pico re-inits them")
        with st.lock:
            st.tof_mask = None
            for i, t in enumerate(st.tof):
                if not want >> i & 1:
                    t.update(state="off", dist=None, status=None, t_us=None, wall=None, msg="disabled")
        self.send(f"E {want}")

    def stop(self) -> None:
        self.duty, self.duty_t = (0, 0), 0.0
        self.send("M 0 0")

    def drive(self, left: float, right: float) -> None:
        """left / right in [-1, 1] -> TB6612 channel duties through the config mapping."""
        c = self.cfg
        l, r = (max(-1.0, min(1.0, float(x))) for x in (left, right))
        a, b = (l, r) if c["left_motor"].upper() == "A" else (r, l)
        a *= -1 if c["invert_motor_a"] else 1
        b *= -1 if c["invert_motor_b"] else 1
        self.set_duty(round(a * 1000), round(b * 1000))

    # ---- threads ----
    def _driver(self) -> None:
        while not self.stop_evt.is_set():
            a, b = self.duty if time.time() - self.duty_t < DRIVE_FRESH_S else (0, 0)
            self.send(f"M {a} {b}")
            self._sync_mask()
            time.sleep(0.05)

    def _reader(self) -> None:
        st = self.state
        if self.fake:
            st.connected, st.port = True, "fake"
            while not self.stop_evt.is_set():
                for line in self._fake.lines():
                    st.feed(line)
                time.sleep(0.01)
            return
        while not self.stop_evt.is_set():
            port = self.cfg["port"] if self.cfg["port"] != "auto" else find_port()
            if port is None:
                st.connected, st.port = False, None
                time.sleep(1.0)
                continue
            try:
                ser = serial.Serial(port, 115200, timeout=0.2)
            except Exception:
                st.connected = False
                time.sleep(1.0)
                continue
            with self.wlock:
                self.ser = ser
            st.connected, st.port = True, port
            self.send("I")  # boot log may have gone out before we opened the port
            buf = b""
            try:
                while not self.stop_evt.is_set():
                    # block for the first byte, then take whatever is waiting: lines reach the
                    # parser as they arrive (read(4096) waited for 4 KB, i.e. bursts every ~0.2 s)
                    chunk = ser.read(max(1, min(ser.in_waiting, 65536)))
                    if not chunk:
                        continue
                    buf += chunk
                    *lines, buf = buf.split(b"\n")
                    for ln in lines:
                        st.feed(ln.decode(errors="replace").strip())
            except Exception:
                pass
            finally:
                with self.wlock:
                    self.ser = None
                try:
                    ser.close()
                except Exception:
                    pass
                st.connected = False
                time.sleep(0.5)


class FakePico:
    """Stand-in that speaks the firmware's protocol, for running the page without hardware."""

    def __init__(self):
        self.t0 = time.time()
        self.next_s = self.t0
        self.next_f = [self.t0 + i / 180 for i in range(N_TOF)]
        self.enc = [0.0, 0.0]
        self.duty = [0, 0]
        self.cmd_t = 0.0
        self.mask = 0x3F
        self.pending = ["I boot fake", "I fw fake 0.0", "I i2c_hz 1000000", "I scan 0x30 0x31 0x32 0x33 0x34 0x35",
                        "I imu BMI160 spi0"] + [f"I tof {i} ok 0x{0x2f + i:02x} " for i in range(1, 6)] + \
                       ["I tof 6 ok 0x35", "I tof_mask 0x3f", "I ready"]

    def command(self, line: str) -> None:
        p = line.split()
        if p and p[0] == "M":
            self.duty, self.cmd_t = [int(p[1]), int(p[2])], time.time()
        elif p and p[0] == "Z":
            self.enc = [0.0, 0.0]
        elif p and p[0] == "I":
            self.pending += ["I fw fake 0.0", f"I tof_mask 0x{self.mask:02x}", "I ready"]
        elif p and p[0] == "E":
            self.mask = int(p[1], 0)
            self.pending += ["I boot fake"] + [f"I tof {i + 1} {'ok' if self.mask >> i & 1 else 'off'} 0x{0x30 + i:02x}"
                                               for i in range(6)] + [f"I tof_mask 0x{self.mask:02x}", "I ready"]

    def lines(self) -> list[str]:
        out, self.pending = self.pending, []
        now = time.time()
        if now - self.cmd_t > 0.4:
            self.duty = [0, 0]
        while now >= self.next_s:
            self.next_s += 0.02
            for k in range(2):
                self.enc[k] += self.duty[k] / 1000 * 3000 * 0.02
            t = int((self.next_s - self.t0) * 1e6)
            w = 0.002 * (self.duty[1] - self.duty[0])
            out.append(f"S {t} {int(self.enc[0])} {int(self.enc[1])} 2480 {int(abs(self.enc[0]))} {int(abs(self.enc[0]))} "
                       f"{int(abs(self.enc[1]))} {int(abs(self.enc[1]))} 0 0 0.01 -0.02 {w + random.gauss(0, 0.01):.4f} "
                       f"0.12 -0.05 9.79 1 {self.duty[0]} {self.duty[1]} {int((self.next_s - self.t0) * 100)}")
        for i in range(N_TOF):
            if not self.mask >> i & 1:
                self.next_f[i] = now
                continue
            while now >= self.next_f[i]:
                self.next_f[i] += 1 / 30
                t = int((self.next_f[i] - self.t0) * 1e6)
                base = 300 + 400 * i + 200 * math.sin(now + i)
                d = [int(base + 40 * (z % 4) + 25 * (z // 4) + random.gauss(0, 8)) for z in range(16)]
                st = [5 if random.random() > 0.05 else 255 for _ in range(16)]
                out.append(f"F {i + 1} {t} " + " ".join(map(str, d)) + " " + " ".join(map(str, st)))
        return out
