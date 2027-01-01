"""All physical / simulation parameters in one place.

Units: SI (m, kg, s, rad, V, A, N·m) unless a name says otherwise (e.g. ``*_deg``).
Robot frame: +x forward, +y left, +z up; origin on the floor under the body centre.

Values marked "ASSUMED" are placeholders until measured on the real robot.
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class BodyConfig:
    """Shell and chassis mass properties. From round 17 the shell is the real one from the Fusion 360
    model (`shell_mesh`, made by scripts/import_cad.py; collision = its convex hull). Robot frame:
    origin on the floor at the middle of the shell's length, on the drivetrain centreline (midway
    between the wheels); x forward, y left. The shell is centred on that line (y -5.0 .. +5.0 cm;
    corrected CAD of 2026-12-17: the 2026-12-16 export had it 5 mm to the left, y -4.5 .. +5.5, with
    every sensor opening shifted along with it). The procedural parameters below the line are only
    used when shell_mesh is empty (the generated shell of rounds 1-16)."""

    shell_mesh: str = "assets/shell_cad.npz"  # relative to the j2mouse package; "" = generated shell
    length: float = 0.1654  # CAD
    width: float = 0.100  # CAD, shell only (wheels stick out: 0.124 over the tyres)
    height: float = 0.0795  # floor to top of shell, CAD
    ground_clearance: float = 0.0146  # floor to underside of shell, CAD
    # Lowest part: the caster plate, 1.03 cm above the floor (CAD Body29). Boxes (x, y, z, half-x,
    # half-y, half-z), m, robot frame, added to the chassis for collision.
    belly_boxes: tuple = ((0.0423, 0.0, 0.01245, 0.014, 0.026, 0.00215),)
    mass: float = 0.400  # whole robot, wheels included. ASSUMED: weigh it
    com: tuple[float, float, float] = (-0.0057, 0.0, 0.032)  # ASSUMED: 3 cm ahead of the axle as
    #   before; randomised in training (DomainRandomization.com_shift) since it is not measured
    # ---- generated shell (rounds 1-16) ----
    nose_taper: float = 0.25  # nose is this fraction narrower than the tail
    peak_x: float = -0.025  # x of the dome's highest point (mouse "hump" sits rearward)
    footprint_exponent: float = 3.0  # superellipse exponent: 2 = ellipse, larger = boxier
    dome_exponent: float = 2.5  # vertical profile: larger = more vertical side walls


@dataclass
class WheelConfig:
    """Rear differential-drive wheels plus two front passive ball casters (bull's-eye ball transfer units:
    a ball free to roll in any direction in a housing; no steering, no side grip)."""

    radius: float = 0.0236  # 47.2 mm diameter (CAD; 42 mm until round 16)
    width: float = 0.018  # CAD
    track: float = 0.106  # CAD centre-to-centre; the tyres stick out past the shell
    axle_x: float = -0.0357  # CAD, 3.57 cm behind the middle of the shell
    mass: float = 0.010  # per wheel incl. hub, ASSUMED
    caster_x: float = 0.0423  # CAD, two bull's-eye ball transfer units side by side
    caster_y: tuple[float, ...] = (0.010, -0.010)  # CAD
    caster_radius: float = 0.0069  # CAD, 13.8 mm balls
    caster_mass: float = 0.003
    caster_damping: float = 2e-6  # ball-joint damping: drag of the ball on its support bearings


@dataclass
class MotorConfig:
    """N20 gearmotor, referred to the gearbox OUTPUT shaft.

    Defaults: 1500 rpm no-load at the wheel (157 rad/s -> 3.3 m/s with 42 mm wheels),
    i.e. roughly a 6 V, ~20:1 N20. Stall torque / current / encoder are ASSUMED: measure them.
    Plant model used in MuJoCo:  tau = (kt / R) * V  -  (kt * ke / R) * omega
    (actuator gain kt/R, back-EMF as joint damping kt*ke/R).
    """

    v_supply: float = 6.0  # V at 100 % duty (the voltage the 1500 rpm rating was taken at)
    resistance: float = 4.0  # ohm (≈ 6 V / 1.5 A stall), ASSUMED
    kt: float = 0.027  # N·m/A at output (≈ 0.04 N·m stall / 1.5 A), ASSUMED
    ke: float = 0.0382  # V·s/rad at output (6 V / 157 rad/s no-load)
    gear_friction: float = 0.001  # N·m Coulomb friction at output, ASSUMED
    armature: float = 1e-6  # kg·m², reflected rotor + gear inertia, ASSUMED
    encoder_cpr: int = 560  # counts per WHEEL rev (7 PPR × 4 quadrature × 20:1), ASSUMED


@dataclass
class ControllerConfig:
    """Low-level (v_cmd, ω_cmd) -> wheel duty controller (portable to the Pico 2)."""

    v_max: float = 2.5  # m/s commanded forward-speed limit
    w_max: float = 6.0  # rad/s commanded yaw-rate limit (sim shows wheel lift/slip above ~6-7)
    accel: float = 3.0  # m/s² when |v| increases
    decel: float = 3.0  # m/s² when |v| decreases, driving straight. Braking unloads the rear wheels
    #   onto the caster; above ~4 m/s² they lock and the robot fishtails in sim.
    grip: float = 3.5  # m/s² total budget shared by braking and cornering (friction circle): while
    #   turning, braking is limited to sqrt(grip² - (v·ω)²). Asking for both in full locked the
    #   inner wheel (round 11 and earlier): a hard turn at 1.5 m/s managed ~30° instead of ~110°.
    w_accel: float = 60.0  # rad/s² cap on |dω/dt|
    wheel_v_max: float = 2.8  # m/s per-wheel saturation (~85 % of 3.3 m/s no-load: PI headroom)
    a_lat_max: float = 3.0  # m/s² cap on |v·ω| (2.0 until round 11). Ball caster gives no side grip, so the limit is
    #   ≈ μ·g·(rear-axle load share) ≈ 0.6·9.81·0.68 ≈ 4 m/s² on the slipperiest floor; keep margin.
    kp: float = 0.02  # duty per (rad/s) wheel-speed error (higher amplifies encoder quantisation)
    ki: float = 0.25  # duty per rad of integrated error. 0.6 without the inertia feed-forward
    #   rang: 42 % yaw-rate overshoot on a spin step; now ~5 %, 90 % rise in 0.24 s
    ks: float = 0.15  # V static-friction feed-forward (≈ gear_friction·R/kt)
    wheel_inertia: float = 9.0e-5  # kg·m² nominal inertia per wheel for accel feed-forward (≈ m·r²/2)
    speed_window: int = 5  # inner-loop encoder speed estimate window (samples)
    # Safety limiter (round 12): forward / reverse speed capped so the robot can stop before what
    # the front / rear ToF sees (upper two rows, middle two columns): v <= sqrt(2·a·(d - margin)),
    # never below `crawl` so it can still nose into gaps. Runs on the Pico next to this loop.
    limiter: bool = True
    limit_decel: float = 2.5  # m/s² assumed for the stopping distance (< decel: margin for latency)
    limit_margin: float = 0.06  # m kept free in front of the sensor
    limit_crawl: float = 0.15  # m/s always allowed
    limit_latency: float = 0.05  # s: frame age + reaction, distance travelled meanwhile is subtracted


@dataclass
class ToFConfig:
    """6× VL53L5CX multi-zone time-of-flight sensors."""

    resolution: int = 4  # 4 -> 4×4 zones (≤60 Hz), 8 -> 8×8 zones (≤15 Hz)
    rate_hz: float = 30.0
    fov_deg: float = 45.0  # horizontal = vertical FoV (63° diagonal)
    rays_per_zone: int = 8  # sub-rays per zone per axis. 2 (≤ round 6) left 10 cm gaps at 2 m: a
    #   head-on cat (15 cm wide) fell between them (4: 5 cm gaps at 2 m). The real sensor integrates
    #   the whole cone. Round 19: 4 -> 8. At 4, 2-3 cm chair / table legs dropped in and out between
    #   sub-rays from frame to frame, and each reappearance read as an intrusion: the motion detector
    #   fired (>= 0.8 m/s) on 17 % of threat-free roaming steps (8: 3.3 %), burying the fast-approach
    #   signal every policy up to round 18d trained on. Costs ~1.6x sim time.
    zone_reduce: str = "min"  # "min" (closest target) or "median"
    min_range: float = 0.02
    max_range: float = 3.5
    noise_abs: float = 0.005  # σ = noise_abs + noise_frac · d
    noise_frac: float = 0.02
    dropout_prob: float = 0.01  # probability a zone reports "no target"
    # Mounting: name, yaw (deg, +left), pitch (deg, +up), height (m)[, x, y (m, robot frame)].
    # Without x, y the sensor is placed on the generated shell. From round 17: the real robot,
    # measured from the CAD (centre of each square opening on the outer surface, facing along the
    # surface normal; cad/derived_geometry.json, cad/sensor_layout.png). The front opening is on the
    # sloped nose, so that sensor looks 11.8° down; the two side sensors sit high (6.5 cm) above
    # the wheels. Rounds 13-16 used an even 0 / ±60 / ±120 / 180 layout at 3-3.5 cm.
    # 2026-12-17: corrected CAD (shell centred): every opening 5 mm to the right of the rounds 17-20
    # values (y - 0.005), which makes the layout symmetric.
    mounts: tuple = (
        ("front", 0.0, -11.8, 0.0314, 0.0779, -0.0001),
        ("front_left", 78.2, 0.0, 0.0291, 0.0303, 0.0409),
        ("front_right", -78.4, 0.0, 0.0292, 0.0309, -0.0408),
        ("side_left", 90.0, 0.0, 0.0647, -0.0327, 0.0490),
        ("side_right", -90.0, 0.0, 0.0646, -0.0327, -0.0490),
        ("rear", 180.0, 0.0, 0.0285, -0.0827, -0.0001),
    )


@dataclass
class HouseConfig:
    """Procedural multi-room home, 50-130 m² (a ~1000 sq ft / 93 m² condo is e.g. 12 × 7.8 m with an
    open living/kitchen area, two bedrooms, bathrooms and a hallway (2-4 × 2-3 room grid)."""

    area: tuple[float, float] = (50.0, 130.0)  # m² of floor (1000 sq ft = 92.9 m²); wide so the
    #   policy sees small flats to large homes, not one house style (was 85-100 until round 12)
    aspect: tuple[float, float] = (1.2, 1.8)  # long side / short side
    rooms_long: tuple[int, int] = (2, 4)  # rooms along the long side
    rooms_short: tuple[int, int] = (2, 3)  # rooms along the short side
    max_rooms: int = 9  # 2-bed condo: living/kitchen, 2 bedrooms, baths, hall, closet
    min_room: float = 2.2
    wall_thickness: float = 0.10
    wall_height: float = 2.0
    door_width: tuple[float, float] = (0.75, 1.0)
    extra_door_prob: float = 0.35  # doors beyond the spanning tree (creates loops)
    open_wall_prob: float = 0.25  # no wall at all between two rooms (open plan)
    furniture_density: float = 0.35  # items per m² of room (before rejection)
    carpet_prob: float = 0.5  # per room
    carpet_thickness: tuple[float, float] = (0.002, 0.005)
    floor_friction: tuple[float, float] = (0.6, 0.9)
    carpet_friction: tuple[float, float] = (0.9, 1.2)
    carpet_rolling: tuple[float, float] = (0.0008, 0.002)  # m, rolling-resistance arm
    grid_res: float = 0.05  # occupancy grid resolution
    robot_step_height: float = 0.010  # obstacles lower than this are drivable
    robot_clear_height: float = 0.085  # gaps taller than this can be driven under


@dataclass
class CollisionConfig:
    """Obstacle contact physics + how contacts are turned into collision events."""

    # MuJoCo contact time constant for walls/furniture. The default (0.02 s) lets the shell sink
    # ~14 mm into a wall at 2 m/s (nose sensors end up inside it); 0.005 s gives ~1 mm at normal
    # speeds and ~3 mm at 2 m/s without extra bouncing.
    obstacle_solref: tuple[float, float] = (0.005, 1.0)
    # A touch on an object counts as a NEW collision if the robot was clear of that object for
    # longer than `debounce`, or if it comes back at >= `rehit_speed` (a real second impact).
    # Otherwise (wall-following, grazing, contact chatter) it continues the previous collision.
    debounce: float = 0.5  # s
    rehit_speed: float = 0.25  # m/s
    # Events slower than this are labelled grazes (wall-following, brushing a chair leg).
    graze_speed: float = 0.1  # m/s


# Difficulty levels for the scripted cat (level 0 = no cat). Speeds in m/s, times in s.
#   sight: how far it can see the mouse   reaction: freeze before chasing   lead: how far ahead
#   (s) it aims at a moving mouse   stamina: chase time before it gets tired and rests
CAT_LEVELS = {
    # Level 1 is a kitten on purpose: with the old level 1 (0.6 m/s, 1 s reaction, hears 1 m) even a
    # scripted mouse that KNEW where the cat was got caught in 2/3 of close starts, so RL never got
    # a first foothold. hear = hearing range (m) for a mouse moving > hear_speed.
    1: dict(wander=0.25, chase=0.45, pounce=0.8, sight=2.0, reaction=1.5, lead=0.0, stamina=3.0, hear=0.5),
    2: dict(wander=0.28, chase=0.6, pounce=1.0, sight=2.25, reaction=1.2, lead=0.1, stamina=3.5, hear=0.6),
    3: dict(wander=0.32, chase=0.9, pounce=1.5, sight=3.0, reaction=0.8, lead=0.3, stamina=5.0, hear=0.8),
    4: dict(wander=0.40, chase=1.4, pounce=2.2, sight=4.0, reaction=0.5, lead=0.5, stamina=7.0, hear=1.0),
    5: dict(wander=0.50, chase=2.2, pounce=3.0, sight=5.0, reaction=0.35, lead=0.7, stamina=9.0, hear=1.0),
}

# A person in the house (round 18, user goal: a cat OR a human approaching fast scares the mouse).
# Same behaviour machine as the cat (wander / notice / chase / lunge), at human speeds: a stroll
# is ~0.8-1.3 m/s, a brisk walk at the mouse 1.4-2 m/s, a lunge to grab it 2-3 m/s. A walking
# person is itself a fast mover, so passing by close also teaches "fast = run".
HUMAN_LEVELS = {
    1: dict(wander=0.8, chase=1.0, pounce=1.4, sight=3.0, reaction=1.0, lead=0.0, stamina=3.0, hear=1.0),
    2: dict(wander=0.9, chase=1.2, pounce=1.8, sight=3.5, reaction=0.8, lead=0.1, stamina=4.0, hear=1.0),
    3: dict(wander=1.0, chase=1.5, pounce=2.2, sight=4.0, reaction=0.6, lead=0.2, stamina=5.0, hear=1.2),
    4: dict(wander=1.2, chase=1.8, pounce=2.6, sight=5.0, reaction=0.45, lead=0.35, stamina=6.0, hear=1.5),
    5: dict(wander=1.3, chase=2.2, pounce=3.0, sight=6.0, reaction=0.3, lead=0.5, stamina=7.0, hear=1.5),
}


def charger_params(p: dict) -> dict:
    """The 'charging' variant of a level (round 18: how people play the cat in the viewer): it
    notices fast, sprints at its pounce speed without tiring and keeps re-locking on after a miss."""
    q = dict(p)
    q.update(chase=max(0.9 * p["pounce"], p["chase"]), reaction=min(p["reaction"], 0.35), stamina=1e9,
             lead=max(p["lead"], 0.2), sight=max(p["sight"], 4.0), memory=2.5)
    return q


@dataclass
class CatConfig:
    """Scripted cat that wanders the house and chases the mouse when it notices it."""

    level: int = 0  # 0 = off (the cat body is parked outside and can be placed by hand)
    # Body / reach
    radius: float = 0.15  # clearance from obstacles: legs at ±0.12 × ±0.045 m, 18 mm thick -> 0.146
    clear_height: float = 0.25  # the cat cannot go under anything lower than this...
    step_height: float = 0.05  # ...and steps over anything lower than this
    paw_reach: float = 0.27  # paw point ahead of the cat's centre
    catch_radius: float = 0.12  # paw point within this of the mouse centre (clear line) = caught
    # Motion limits (all levels)
    accel: float = 5.0  # m/s²
    decel: float = 8.0  # m/s²
    turn_rate: float = 5.0  # rad/s
    a_lat: float = 8.0  # m/s², cornering limit: yaw rate <= a_lat / speed
    # Perception
    eye_height: float = 0.30
    fov_deg: float = 220.0
    hear_range: float = 1.0  # a mouse moving faster than hear_speed within this is noticed
    hear_speed: float = 0.4  # through walls
    memory: float = 1.0  # s the cat keeps chasing the last known position after losing it
    # Behaviour timing
    pounce_range: float = 0.7
    pounce_time: float = 0.4
    pounce_cooldown: float = 1.5
    search_time: float = 4.0  # look around at the last known position
    camp_time: float = 6.0  # wait next to a mouse hiding where the cat cannot fit
    rest_time: tuple[float, float] = (3.0, 6.0)  # after running out of stamina
    idle_time: tuple[float, float] = (1.0, 4.0)  # sit-and-look-around pauses while wandering
    plan_hz: float = 4.0
    spawn_min_dist: float = 2.5  # from the mouse


@dataclass
class SimConfig:
    timestep: float = 0.002  # physics step (2 ms)
    substeps: int = 10  # physics steps per control step -> 50 Hz policy
    body: BodyConfig = field(default_factory=BodyConfig)
    wheels: WheelConfig = field(default_factory=WheelConfig)
    motor: MotorConfig = field(default_factory=MotorConfig)
    controller: ControllerConfig = field(default_factory=ControllerConfig)
    tof: ToFConfig = field(default_factory=ToFConfig)
    house: HouseConfig = field(default_factory=HouseConfig)
    collision: CollisionConfig = field(default_factory=CollisionConfig)
    cat: CatConfig = field(default_factory=CatConfig)
    human: CatConfig = field(default_factory=lambda: CatConfig(
        radius=0.25, clear_height=1.2, step_height=0.05, paw_reach=0.25, catch_radius=0.12,
        accel=3.0, decel=6.0, turn_rate=4.0, a_lat=5.0, eye_height=1.5, fov_deg=200.0,
        hear_range=1.5, hear_speed=0.6, memory=1.5, pounce_range=0.9, pounce_time=0.5,
        pounce_cooldown=1.5, search_time=3.0, camp_time=4.0, rest_time=(2.0, 5.0),
        idle_time=(1.0, 3.0), spawn_min_dist=3.0))  # a person: shins + feet at mouse height

    @property
    def control_dt(self) -> float:
        return self.timestep * self.substeps
