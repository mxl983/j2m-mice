"""j2mouse: MuJoCo simulation of an evasive skid-steer micromouse.

The simulator parts load lazily, so the robot runtime (j2mouse.brain: numpy only) imports on the
Pi Zero without MuJoCo installed."""

from .config import SimConfig

__all__ = ["SimConfig", "House", "MouseSim", "build_mjcf", "empty_arena", "generate_house"]


def __getattr__(name):
    if name in ("House", "empty_arena", "generate_house"):
        from . import house
        return getattr(house, name)
    if name in ("MouseSim", "build_mjcf"):
        from . import sim
        return getattr(sim, name)
    raise AttributeError(name)
