"""Robot geometry: mouse-shaped shell mesh, wheels, caster, sensor mounts -> MJCF.

Geom groups (used by the ToF ray-caster and the viewer):
    0 = static world (floor, walls, furniture, carpets)
    1 = robot (excluded from ToF rays)
    2 = cat
"""

from __future__ import annotations

import math

import numpy as np

from .config import SimConfig

ROBOT_GROUP = 1


def _footprint(cfg: SimConfig, n: int = 64) -> np.ndarray:
    """Closed superellipse footprint (n, 2), nose at +x, tapered toward the nose."""
    b = cfg.body
    a, w = b.length / 2, b.width / 2
    e = 2.0 / b.footprint_exponent
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    c, s = np.cos(th), np.sin(th)
    x = a * np.sign(c) * np.abs(c) ** e
    y = w * np.sign(s) * np.abs(s) ** e
    y *= 1.0 - b.nose_taper * np.clip(x / a, 0, None)
    return np.stack([x, y], axis=1)


def _ring(cfg: SimConfig, t: float, n: int = 64) -> tuple[np.ndarray, float]:
    """Horizontal cross-section of the shell at normalised height t in [0, 1]."""
    b = cfg.body
    p = b.dome_exponent
    scale = (1.0 - t**p) ** (1.0 / p)
    cx = b.peak_x * t  # cross-sections drift toward the hump as they rise
    fp = _footprint(cfg, n) * scale
    fp[:, 0] += cx * (1 - scale)
    z = b.ground_clearance + t * (b.height - b.ground_clearance)
    return fp, z


def shell_vertices(cfg: SimConfig, rings: int = 12, n: int = 48) -> np.ndarray:
    """Vertices of the shell; MuJoCo takes the convex hull for collision."""
    verts = []
    for t in np.linspace(0.0, 1.0, rings, endpoint=False):
        fp, z = _ring(cfg, float(t), n)
        verts.extend((x, y, z) for x, y in fp)
    verts.append((cfg.body.peak_x, 0.0, cfg.body.height))
    return np.asarray(verts)


def sensor_mounts(cfg: SimConfig) -> list[dict]:
    """Position/orientation of each ToF sensor on the shell surface."""
    b = cfg.body
    mounts = []
    for name, yaw_deg, pitch_deg, height, *xy in cfg.tof.mounts:
        if xy:  # measured position (the real robot)
            mounts.append(dict(name=name, pos=(xy[0], xy[1], height), yaw=math.radians(yaw_deg),
                               pitch=math.radians(pitch_deg)))
            continue
        t = (height - b.ground_clearance) / (b.height - b.ground_clearance)
        fp, _ = _ring(cfg, float(np.clip(t, 0, 0.95)), 720)
        yaw = math.radians(yaw_deg)
        # Point on the cross-section whose polar angle best matches the sensor yaw.
        ang = np.arctan2(fp[:, 1], fp[:, 0])
        k = int(np.argmin(np.abs(np.angle(np.exp(1j * (ang - yaw))))))
        x, y = fp[k]
        r = math.hypot(x, y) + 0.002  # 2 mm proud of the shell
        mounts.append(
            dict(
                name=name,
                pos=(r * math.cos(ang[k]), r * math.sin(ang[k]), height),
                yaw=yaw,
                pitch=math.radians(pitch_deg),
            )
        )
    return mounts


def yaw_pitch_quat(yaw: float, pitch: float) -> tuple[float, float, float, float]:
    """Quaternion (w, x, y, z) for Rz(yaw) · Ry(-pitch): +pitch tilts the x-axis up."""
    cz, sz = math.cos(yaw / 2), math.sin(yaw / 2)
    cy, sy = math.cos(-pitch / 2), math.sin(-pitch / 2)
    return (cz * cy, -sz * sy, cz * sy, sz * cy)


def _f(v) -> str:
    return " ".join(f"{float(x):.6g}" for x in np.ravel(v))


def shell_mesh(cfg: SimConfig) -> tuple[np.ndarray, np.ndarray | None]:
    """(vertices, faces): the CAD shell if configured, else the generated one (vertices only)."""
    if cfg.body.shell_mesh:
        from pathlib import Path
        z = np.load(Path(__file__).parent / cfg.body.shell_mesh)
        return z["vertices"].astype(float), z["faces"]
    return shell_vertices(cfg), None


def robot_assets_xml(cfg: SimConfig) -> str:
    V, F = shell_mesh(cfg)
    face = f' face="{" ".join(map(str, F.ravel()))}"' if F is not None else ""
    return f'<mesh name="shell" vertex="{_f(V)}"{face}/>'


def robot_body_xml(cfg: SimConfig) -> str:
    b, w, mo = cfg.body, cfg.wheels, cfg.motor
    chassis_mass = b.mass - 2 * w.mass - w.caster_mass * len(tuple(getattr(w, "caster_y", (0.0,))))
    # Box-approximation inertia, shrunk 30 % because mass concentrates near the centre.
    L, W, H = b.length, b.width, b.height - b.ground_clearance
    k = 0.7 * chassis_mass / 12.0
    inertia = (k * (W * W + H * H), k * (L * L + H * H), k * (L * L + W * W))
    damping = mo.kt * mo.ke / mo.resistance  # back-EMF as viscous damping

    sites = []
    for m in sensor_mounts(cfg):
        q = yaw_pitch_quat(m["yaw"], m["pitch"])
        sites.append(
            f'<site name="tof_{m["name"]}" pos="{_f(m["pos"])}" quat="{_f(q)}" '
            f'size="0.004" rgba="1 0.2 0.2 1" group="{ROBOT_GROUP}"/>'
        )

    belly = "".join(
        f'<geom name="belly{i}" type="box" pos="{_f(bx[:3])}" size="{_f(bx[3:])}" rgba="0.3 0.3 0.3 1" '
        f'group="{ROBOT_GROUP}" mass="0" friction="0.3 0.005 0.0001"/>' for i, bx in enumerate(b.belly_boxes))
    cys = tuple(getattr(w, "caster_y", (0.0,)))
    casters = "".join(f"""
      <body name="caster{'' if i == 0 else i}" pos="{w.caster_x} {cy} {w.caster_radius}">
        <joint name="caster{'' if i == 0 else i}" type="ball" damping="{w.caster_damping:.6g}"/>
        <geom name="caster{'' if i == 0 else i}" type="sphere" size="{w.caster_radius}" mass="{w.caster_mass}"
              rgba="0.6 0.6 0.65 1" group="{ROBOT_GROUP}" condim="6"/>
      </body>""" for i, cy in enumerate(cys))

    wheels = []
    for side, sign in (("left", 1), ("right", -1)):
        y = sign * w.track / 2
        wheels.append(f"""
      <body name="wheel_{side}" pos="{_f((w.axle_x, y, w.radius))}">
        <joint name="wheel_{side}" type="hinge" axis="0 1 0" damping="{damping:.6g}"
               armature="{mo.armature:.6g}" frictionloss="{mo.gear_friction:.6g}"/>
        <!-- Collision: an ellipsoid gives ONE rounded contact patch like a rubber tyre. A flat
             cylinder touches at both rim edges, which scrub against each other in turns and
             cost ~25 % of the commanded yaw rate. -->
        <geom name="wheel_{side}" type="ellipsoid" size="{w.radius} {w.radius} {w.width / 2}"
              zaxis="0 1 0" mass="{w.mass}" rgba="0 0 0 0" group="{ROBOT_GROUP}" condim="6"/>
        <geom name="wheel_{side}_visual" type="cylinder" size="{w.radius} {w.width / 2}" zaxis="0 1 0"
              contype="0" conaffinity="0" mass="0" rgba="0.15 0.15 0.15 1" group="{ROBOT_GROUP}"/>
        <geom name="wheel_{side}_mark" type="box" size="{w.radius * 0.8} 0.002 {w.width / 2 + 0.0005}"
              zaxis="0 1 0" pos="0 {sign * 0.0005} 0" contype="0" conaffinity="0" mass="0"
              rgba="0.9 0.6 0.1 1" group="{ROBOT_GROUP}"/>
      </body>""")

    return f"""
    <body name="mouse" pos="0 0 0.001">
      <freejoint name="mouse_root"/>
      <inertial pos="{_f(b.com)}" mass="{chassis_mass:.6g}" diaginertia="{_f(inertia)}"/>
      <geom name="shell" type="mesh" mesh="shell" rgba="0.82 0.84 0.9 0.55" group="{ROBOT_GROUP}"
            friction="0.3 0.005 0.0001"/>
      {belly}
      <site name="imu" pos="{_f((b.com[0], 0, 0.03))}" size="0.003" group="{ROBOT_GROUP}"/>
      {"".join(sites)}
      <camera name="chase" pos="-0.55 0 0.30" xyaxes="0 -1 0 0.45 0 0.9" fovy="60"/>
      <camera name="fpv" pos="{b.length / 2 + 0.005} 0 0.04" xyaxes="0 -1 0 0 0 1" fovy="80"/>
      {"".join(wheels)}
      {casters}
    </body>"""


def robot_actuators_xml(cfg: SimConfig) -> str:
    mo = cfg.motor
    gain = mo.kt / mo.resistance  # N·m per volt at stall
    v = mo.v_supply
    return "".join(
        f'<motor name="motor_{s}" joint="wheel_{s}" gear="{gain:.6g}" ctrlrange="{-v} {v}"/>'
        for s in ("left", "right")
    )


def robot_sensors_xml(cfg: SimConfig) -> str:
    return """
    <gyro name="gyro" site="imu"/>
    <accelerometer name="accel" site="imu"/>
    <jointvel name="wheel_left_vel" joint="wheel_left"/>
    <jointvel name="wheel_right_vel" joint="wheel_right"/>"""
