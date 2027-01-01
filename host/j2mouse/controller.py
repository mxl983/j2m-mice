"""Low-level controller: (v_cmd, ω_cmd) -> left/right PWM duty in [-1, 1].

Pipeline (runs every inner-loop tick, 500 Hz in sim):
    1. clip commands to (v_max, w_max)
    2. asymmetric slew limiting  (accel < decel, capped |dω/dt|)
    3. differential-drive kinematics with saturation that preserves ω and caps |v·ω|
    4. per-wheel speed loop on encoder-measured wheel speed: feed-forward (back-EMF + static
       friction + inertia·acceleration, so the PWM jumps the instant a change is asked for)
       plus a well-damped PI that only trims the remaining error

Deliberately written with plain floats and no numpy so it ports 1:1 to C or
MicroPython on the Pico 2. It only knows NOMINAL motor constants: domain
randomisation of the simulated plant must not leak in here.
"""

from __future__ import annotations

from .config import ControllerConfig, MotorConfig, WheelConfig


def _clip(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


def _sign(x: float) -> float:
    return (x > 0) - (x < 0)


def slew(current: float, target: float, rate_up: float, rate_down: float, dt: float) -> float:
    """Move toward target; rate_up when |value| grows, rate_down when it shrinks."""
    delta = target - current
    growing = current == 0.0 or (current > 0) == (delta > 0)
    step = (rate_up if growing else rate_down) * dt
    return current + _clip(delta, -step, step)


def wheel_targets(v: float, w: float, track: float, wheel_v_max: float,
                  a_lat_max: float = float("inf")) -> tuple[float, float, float, float]:
    """Kinematics with saturation. Returns (v_left, v_right, v_used, w_used).

    |v_L|,|v_R| <= vmax  <=>  |v| + |w|·track/2 <= vmax. Turning has priority:
    clip ω first, then shrink |v| to the remaining headroom, so a saturated
    command never turns into an unintended spin or a missed turn. |v| is also
    capped so the lateral acceleration |v·ω| stays below a_lat_max (no skids).
    """
    half = track / 2
    w = _clip(w, -wheel_v_max / half, wheel_v_max / half)
    v_room = wheel_v_max - abs(w) * half
    if abs(w) > 1e-6:
        v_room = min(v_room, a_lat_max / abs(w))
    v = _clip(v, -v_room, v_room)
    return v - half * w, v + half * w, v, w


class WheelPI:
    def __init__(self, kp: float, ki: float, kff: float, ks_duty: float, ka: float = 0.0):
        self.kp, self.ki, self.kff, self.ks, self.ka = kp, ki, kff, ks_duty, ka
        self.integ = 0.0

    def reset(self) -> None:
        self.integ = 0.0

    def update(self, w_ref: float, w_meas: float, dt: float, a_ref: float = 0.0) -> float:
        """a_ref: reference wheel angular acceleration (rad/s²) for the inertia feed-forward."""
        err = w_ref - w_meas
        ff = self.kff * w_ref + self.ks * _sign(w_ref) + self.ka * a_ref
        u_unsat = ff + self.kp * err + self.ki * self.integ
        u = _clip(u_unsat, -1.0, 1.0)
        # Conditional integration (anti-windup): stop integrating into saturation.
        if u == u_unsat or _sign(err) != _sign(u_unsat):
            self.integ += err * dt
        if w_ref == 0.0 and abs(w_meas) < 0.5:
            self.integ *= 0.9  # bleed off at standstill so the robot doesn't creep
        return u


class LowLevelController:
    def __init__(self, ctrl: ControllerConfig, wheels: WheelConfig, motor: MotorConfig):
        self.c = ctrl
        self.r = wheels.radius
        self.track = wheels.track
        kff = motor.ke / motor.v_supply  # duty per rad/s to cancel back-EMF
        ks = ctrl.ks / motor.v_supply
        # duty per rad/s² to accelerate the nominal inertia each wheel drives (tau = J·alpha)
        ka = ctrl.wheel_inertia * motor.resistance / (motor.kt * motor.v_supply)
        self.pi_l = WheelPI(ctrl.kp, ctrl.ki, kff, ks, ka)
        self.pi_r = WheelPI(ctrl.kp, ctrl.ki, kff, ks, ka)
        self.reset()

    def reset(self) -> None:
        self.v_ref = 0.0  # slew-limited body commands
        self.w_ref = 0.0
        self.v_used = 0.0  # after saturation
        self.w_used = 0.0
        self.wl_ref = 0.0  # wheel angular speed references, rad/s
        self.wr_ref = 0.0
        self.pi_l.reset()
        self.pi_r.reset()
        self.v_limit_fwd = float("inf")  # safety limiter (set_clearance)
        self.v_limit_rev = float("inf")

    def set_clearance(self, front: float, rear: float) -> None:
        """Free distance (m) ahead / behind from the latest ToF frames; caps forward / reverse
        speed so the robot can always stop in time (see ControllerConfig.limit_*)."""
        c = self.c

        def cap(d: float) -> float:
            v = (2 * c.limit_decel * max(d - c.limit_margin, 0.0)) ** 0.5
            v -= c.limit_decel * c.limit_latency  # it keeps going for limit_latency before braking
            return max(v, c.limit_crawl)

        self.v_limit_fwd, self.v_limit_rev = cap(front), cap(rear)

    def update(self, v_cmd: float, w_cmd: float, wl_meas: float, wr_meas: float,
               dt: float) -> tuple[float, float]:
        """wl_meas / wr_meas: measured wheel angular speeds (rad/s). Returns duties."""
        c = self.c
        v_cmd = _clip(v_cmd, -min(c.v_max, self.v_limit_rev), min(c.v_max, self.v_limit_fwd))
        w_cmd = _clip(w_cmd, -c.w_max, c.w_max)
        # Cornering limit |v·ω| <= a_lat_max, applied BEFORE the slew so speed comes down at
        # `decel`, never in one jump: capping v after the slew dropped the wheel references
        # instantly on a sharp turn at speed, the inertia feed-forward slammed both motors to full
        # reverse, the wheels locked and skidded, and encoder odometry read nonsense.
        if abs(w_cmd) > 1e-6:
            v_cmd = _clip(v_cmd, -c.a_lat_max / abs(w_cmd), c.a_lat_max / abs(w_cmd))
        # friction circle: grip used for cornering is not available for braking
        a_lat = abs(self.v_ref * self.w_ref)
        decel = min(c.decel, max(c.grip * c.grip - a_lat * a_lat, 0.25) ** 0.5)
        self.v_ref = slew(self.v_ref, v_cmd, c.accel, decel, dt)
        self.w_ref = slew(self.w_ref, w_cmd, c.w_accel, c.w_accel, dt)
        # ... and while it is still coming down the turn waits for it
        w_lim = c.a_lat_max / max(abs(self.v_ref), 1e-6)
        self.w_ref = _clip(self.w_ref, -w_lim, w_lim)
        vl, vr, self.v_used, self.w_used = wheel_targets(self.v_ref, self.w_ref, self.track, c.wheel_v_max,
                                                                c.a_lat_max)
        wl_ref, wr_ref = vl / self.r, vr / self.r
        al, ar = (wl_ref - self.wl_ref) / dt, (wr_ref - self.wr_ref) / dt
        self.wl_ref, self.wr_ref = wl_ref, wr_ref
        return (self.pi_l.update(wl_ref, wl_meas, dt, al),
                self.pi_r.update(wr_ref, wr_meas, dt, ar))

