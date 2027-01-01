"""Moving-object detector for the ToF array: free-space violation against recent frames.

Why this works: a VL53L5CX zone reports the CLOSEST return in its cone, so every reading proves the
cone was empty up to that distance. Keep the last ~0.5 s of frames (all sensors) together with the
odometry pose they were taken from. For each new zone reading, place its point in the odometry
frame and look it up in each old frame: if it sits well inside space an old frame saw as EMPTY,
something moved there. Walls and furniture can never do that, however the robot drives or spins;
a cat walking or running toward (or across in front of) the robot does it all the time.

Output per sensor, for the top two zone rows (the lower rows mostly see the floor): the intrusion
speed in m/s (how far into the old free space ÷ how old that frame is), 0 when nothing moved.

Robustness choices:
  * a reading only says "the closest thing is somewhere in this cone at d", so it is tested as 4
    points near the cone's corners (±0.45 zone across, ±0.25 up/down) and ALL must be in old free
    space — a table edge or a chair leg in one part of the cone can't fire. ±0.25 across (round 7-11)
    let legs and door frames sliding between zones fire on 30 % of steps in furnished rooms with no
    cat; ±0.45 brings that to ~1 % but halves detection of a cat walking straight in (flagged from
    ~1.6 m instead of ~2.6 m). Wider up/down reaches the floor-seeing row and misses the cat;
  * each point is compared against the min of the old zones within ±BAND zone of it;
  * "no target" counts as free up to max range (open doorways, long rooms) only when the zone's
    neighbours agree; an isolated no-return (dropout) inherits its nearest valid neighbour;
  * at least AGREE old frames must show the intrusion (one-frame flicker can't fire);
  * the intrusion must exceed MARGIN = 4 cm + 10 % of the old distance (~4σ of range noise + odometry).

Robot port: odometry from the encoders (v) + gyro (ω) at 50 Hz, each ToF frame timestamped by the
Pico. Per frame: 32 points × ≤ ~100 stored frames, a 3×3 transform and 4 lookups each — tiny.
"""

from __future__ import annotations

import math

import numpy as np

from .config import SimConfig
from .robot import sensor_mounts


def _rotz(t: float) -> np.ndarray:
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _mount_rot(yaw: float, pitch: float) -> np.ndarray:
    """Sensor -> robot rotation, Rz(yaw) · Ry(-pitch) (as the sim mounts it)."""
    cp, sp = math.cos(-pitch), math.sin(-pitch)
    return _rotz(yaw) @ np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])


def _tilt(roll: float, pitch: float) -> np.ndarray:
    """Body attitude (from the IMU's attitude filter): Ry(pitch) · Rx(roll), pitch + = nose down."""
    cp, sp, cr, sr = math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    return np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]) @ np.array(
        [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])


def level_rows(cfg: SimConfig, s: int, floor_margin_deg: float = 1.0) -> np.ndarray:
    """Zone rows of sensor s whose whole cone stays above the horizon (lower edge ≥ -margin), i.e.
    never see the floor: the rows the safety limiter may brake on. Unpitched sensors: rows 0-1;
    the CAD robot's front sensor (pitch -11.8°): row 0 only."""
    tc = cfg.tof
    half = math.tan(math.radians(tc.fov_deg) / 2)
    edges = np.degrees(np.arctan(half - 2 * half * (np.arange(tc.resolution) + 1) / tc.resolution))
    rows = np.nonzero(edges + tc.mounts[s][2] >= -floor_margin_deg)[0]
    return rows if len(rows) else np.array([0])


class MotionDetector:
    WINDOW = 0.5  # s of past frames compared against
    MIN_AGE = 0.05  # s: skip frames too recent to show movement above the noise
    MARGIN = (0.04, 0.10)  # intrusion must exceed m0 + m1 · old distance (m)
    ROWS = (0, 1)
    CLIP = 3.0  # m/s
    AGREE = 2  # old frames that must independently show the intrusion
    BAND = (0.2, 0.2)  # old-zone lookup: min over zones within ± (across, up/down) zone of the point
    SPREAD = (0.45, 0.25)  # test points at ± (horizontal, vertical) zone from the zone centre
    RECT = False  # round 18: compare against the whole old footprint (see _intrusion)

    def __init__(self, cfg: SimConfig):
        tc = cfg.tof
        self.R = R = tc.resolution
        self.max_range = tc.max_range
        self.half = math.tan(math.radians(tc.fov_deg) / 2)
        self.zw = 2 * self.half / R  # zone width in tangent space
        self.n_s = len(tc.mounts)
        self.zone_idx = np.array([r * R + c for r in self.ROWS for c in range(R)])
        # 4 rays per zone near its corners (sensor frame): the new reading is tested as a cone, not a ray
        u = self.half - (np.arange(R) + 0.5) * self.zw  # zone centres, tangent space (left/top first)
        off = np.array(self.SPREAD) * self.zw * np.array([[1, 1], [1, -1], [-1, 1], [-1, -1]])
        ty = u[None, :, None] + off[None, None, :, 0]  # (1, R, 4) columns
        tz = u[:, None, None] + off[None, None, :, 1]  # (R, 1, 4) rows
        ty, tz = np.broadcast_arrays(ty, tz)
        c = np.stack([np.ones_like(ty), ty, tz], -1)
        c /= np.linalg.norm(c, axis=-1, keepdims=True)
        self.c = c.reshape(R * R, 4, 3)[self.zone_idx]  # (zones, 4, 3)
        mounts = sensor_mounts(cfg)
        self.r_s = np.array([m["pos"] for m in mounts], dtype=float)  # robot frame
        self.R_m = np.array([_mount_rot(m["yaw"], m["pitch"]) for m in mounts])
        # rows that see the floor (the pitched front sensor's row 1) are masked: the floor never moves,
        # but its range swings as the body pitches under acceleration, which would read as intrusion
        zone_rows = self.zone_idx // R
        self.row_ok = np.array([np.isin(zone_rows, level_rows(cfg, s)) for s in range(self.n_s)])
        self.n_out = self.n_s * len(self.zone_idx)
        self.K = int(self.n_s * (self.WINDOW * tc.rate_hz + 4))  # ring buffer of frames
        self.clear()

    def clear(self) -> None:
        self.t = None
        self.pose = np.zeros(3)  # odometry (x, y, yaw), arbitrary origin
        self.t_prev, self.pose_prev = None, np.zeros(3)
        self.stamp = np.full(self.n_s, -np.inf)
        self.bt = np.full(self.K, -np.inf)
        self.bo = np.zeros((self.K, 3))
        self.bR = np.tile(np.eye(3), (self.K, 1, 1))
        self.bD = np.zeros((self.K, self.R, self.R))
        self.head = 0
        self.out = np.zeros((self.n_s, len(self.zone_idx)))

    def update(self, t: float, v: float, w: float, stamps: np.ndarray, dist: np.ndarray,
               valid: np.ndarray, tilt: tuple[float, float] = (0.0, 0.0)) -> np.ndarray:
        """t: now (s); v (m/s), w (rad/s): measured over the control step that just ended;
        stamps (n_s,), dist (n_s, R, R) m, valid (n_s, R, R): each sensor's latest frame.
        Returns (n_s · 8,) intrusion speeds, m/s; held between a sensor's frames."""
        if self.t is None:
            self.t_prev = self.t = t
        else:
            dt = t - self.t
            th = self.pose[2] + 0.5 * w * dt
            self.pose_prev, self.t_prev = self.pose.copy(), self.t
            self.pose = self.pose + np.array([v * math.cos(th) * dt, v * math.sin(th) * dt, w * dt])
            self.t = t
        for s in np.nonzero(stamps != self.stamp)[0]:
            st = float(stamps[s])
            self.stamp[s] = st
            span = self.t - self.t_prev
            f = 1.0 if span <= 0 else min(max((st - self.t_prev) / span, 0.0), 1.0)
            x, y, th = self.pose_prev + f * (self.pose - self.pose_prev)  # pose when it was taken
            Rz = _rotz(th)
            Rw = Rz @ _tilt(*tilt) @ self.R_m[s]
            o = np.array([x, y, 0.0]) + Rz @ self.r_s[s]
            free = self._free_space(dist[s], valid[s])
            d_new = np.where(valid[s], dist[s], 0.0).ravel()[self.zone_idx]
            self.out[s] = np.where(self.row_ok[s], self._intrusion(st, o, Rw, d_new), 0.0)
            k = self.head
            self.bt[k], self.bo[k], self.bR[k], self.bD[k] = st, o, Rw, free
            self.head = (k + 1) % self.K
        return self.out.ravel()

    def _free_space(self, dist: np.ndarray, valid: np.ndarray) -> np.ndarray:
        """Per zone, how far the frame proves the cone empty. A zone with no return inherits the
        nearest valid neighbour (an isolated dropout in a wall must not read as open space);
        only if its neighbourhood is empty does it count as open to max range. Neighbours are taken
        from the same row and the row above only: a row below may be seeing the floor (the CAD
        robot's front sensor is pitched -11.8°, its row 1 hits the floor ~0.2 m out), and floor
        range copied into an open zone would hide anything moving next to it."""
        d = np.pad(np.where(valid, dist, np.inf), 1, constant_values=np.inf)
        R = self.R
        nmin = np.min([d[i:i + R, j:j + R] for i in range(2) for j in range(3)], axis=0)
        return np.where(valid, dist, np.where(np.isfinite(nmin), nmin, self.max_range))

    def _intrusion(self, st: float, o: np.ndarray, Rw: np.ndarray, d: np.ndarray) -> np.ndarray:
        nz = len(d)
        age = st - self.bt
        P = (o + (d[:, None, None] * self.c) @ Rw.T).reshape(nz * 4, 3)  # new points, odometry frame
        # only old frames that were looking roughly the same way (boresight within 60° of the
        # new points' centroid) can contain them: ~3× fewer to test
        ctr = P.mean(0) - self.bo
        look = np.einsum("ek,ek->e", self.bR[:, :, 0], ctr) > 0.5 * np.linalg.norm(ctr, axis=1)
        e = np.nonzero((age >= self.MIN_AGE) & (age <= self.WINDOW) & look)[0]
        if len(e) < self.AGREE:
            return np.zeros(nz)
        Q = np.einsum("epk,ekj->epj", P[None] - self.bo[e][:, None], self.bR[e])  # in old frames
        qx = Q[..., 0]
        front = qx > 0.02
        qx = np.where(front, qx, 1.0)
        gc = (self.half - Q[..., 1] / qx) / self.zw  # zone-edge coordinates: zone j = [j, j+1)
        gr = (self.half - Q[..., 2] / qx) / self.zw
        bc, br = self.BAND
        c0, c1 = np.floor(gc - bc).astype(int), np.floor(gc + bc).astype(int)
        r0, r1 = np.floor(gr - br).astype(int), np.floor(gr + br).astype(int)
        R = self.R
        inside = front & (c0 >= 0) & (c1 < R) & (r0 >= 0) & (r1 < R)
        c0, c1, r0, r1 = (np.clip(a, 0, R - 1) for a in (c0, c1, r0, r1))
        Do = self.bD[e]
        if self.RECT:
            # Round 18: the min over EVERY old zone the new cone's footprint touches (the rectangle
            # spanned by its 4 projected test points), not just near each point: a thin leg between
            # the points (sliding across zones as the robot drives past) made 26 % of roaming steps
            # fire. Same for all 4 points of a zone.
            ne = len(e)
            cl = c0.reshape(ne, nz, 4).min(-1)
            ch = c1.reshape(ne, nz, 4).max(-1)
            rl = r0.reshape(ne, nz, 4).min(-1)
            rh = r1.reshape(ne, nz, 4).max(-1)
            ii = np.arange(R)
            m = ((ii[None, None, :, None] >= rl[..., None, None]) & (ii[None, None, :, None] <= rh[..., None, None])
                 & (ii[None, None, None, :] >= cl[..., None, None]) & (ii[None, None, None, :] <= ch[..., None, None]))
            dz = np.where(m, Do[:, None], np.inf).reshape(ne, nz, R * R).min(-1)
            dmin = np.repeat(dz, 4, axis=1)
        else:
            ei = np.arange(len(e))[:, None]
            dmin = np.minimum(np.minimum(Do[ei, r0, c0], Do[ei, r0, c1]),
                              np.minimum(Do[ei, r1, c0], Do[ei, r1, c1]))
        excess = dmin - np.linalg.norm(Q, axis=-1)
        hit = inside & (excess > self.MARGIN[0] + self.MARGIN[1] * dmin)
        speed = np.where(hit, excess / age[e][:, None], 0.0).reshape(len(e), nz, 4)
        # ALL four rays of the zone must be inside old free space (a near edge in one corner of the
        # cone, e.g. a table top, then can't fire) ...
        speed = np.where((d > 0)[None], speed.min(-1), 0.0)
        # ... in at least AGREE old frames (one-frame dropouts / flicker of thin legs can't fire)
        speed = np.sort(speed, axis=0)[-self.AGREE]
        return np.minimum(speed, self.CLIP)
