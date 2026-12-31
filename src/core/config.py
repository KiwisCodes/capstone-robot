from dataclasses import dataclass

@dataclass(frozen=True)
class RobotConfig:
    wheel_radius_m: float = 0.05
    half_wheel_distance_m: float = 0.15
    body_radius_m: float = 0.20
    max_wheel_speed_rad_per_second: float = 16.0

@dataclass(frozen=True)
class SimConfig:
    time_step: float = 0.05 # how much simulated time one tick covers
    seed: int = 42

@dataclass(frozen=True)
class GridConfig:
    resolution_m: float = 0.20 # side length of one grid square

@dataclass(frozen=True)
class NoiseConfig:
    bias_left: float = 0.005 # reads 0.5% high
    bias_right: float = -0.005 #  0.5% low

    # spread = sigma_rel * |wheel speed| + sigma0
    sigma_rel: float = 0.02 #  random error that GROWS with wheel speed
    sigma0: float = 0.01 #  small random error while moving at ANY speed

LOW = NoiseConfig(0.002, -0.002, 0.01, 0.005)
MEDIUM = NoiseConfig()
HIGH = NoiseConfig(0.015, -0.010, 0.05, 0.02)

