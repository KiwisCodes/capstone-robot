import math
from dataclasses import dataclass
from enum import Enum

class NoiseLevel(Enum):
    """Selects how noisy encoders and lidar are (look up in NOISE_PRESETS)."""
    LOW = "low"
    MEDIUM = "medium"
    HIGH = "high"

class PathPlannerMode(Enum):
    """Selects which PathPlanner subclass runs (switchable via hotkey)."""
    WAVEFRONT = "wavefront"
    ASTAR = "astar"

class PathTrackingMode(Enum):
    """Selects which PathTrackingController subclass drives the robot."""
    SPIN_AND_GO = "spin_and_go"
    LOOKAHEAD = "lookahead"

@dataclass(frozen=True)
class RobotConfig:
    """Physical robot sizes and controller limits passed to kinematics and controllers."""
    body_radius_m: float = 0.20
    wheel_radius_m: float = 0.05
    half_axle_length_m: float = 0.15
    max_wheel_rad_s: float = 16.0  # kept from PR #5 (kinematics.py self-test)
    cell_tolerance_m: float = 0.08
    turn_threshold_rad: float = 0.17  #needs to reconsider
    lookahead_dist_m: float = 0.40
    goal_tolerance_m: float = 0.25

@dataclass(frozen=True)
class SensorConfig:
    """Lidar ray count, front arc angle, and max range used by RangeSensor."""
    num_beams: int = 19
    fov_rad: float = math.pi
    max_range_m: float = 3.6

@dataclass(frozen=True)
class SimulationConfig:
    """Shared tick step, RNG seed, active modes, replan rules, and window size."""
    dt_s: float = 0.05  # 20 Hz fixed simulation step
    seed: int = 42
    path_planner_mode: PathPlannerMode = PathPlannerMode.WAVEFRONT
    path_tracking_mode: PathTrackingMode = PathTrackingMode.SPIN_AND_GO
    noise_level: NoiseLevel = NoiseLevel.MEDIUM
    keep_out_radius_m: float = 0.80
    replan_drift_m: float = 0.60
    replan_cooldown_s: float = 0.25
    window_width_px: int = 1280
    window_height_px: int = 720

@dataclass(frozen=True)
class NoiseConfig:
    """Encoder bias, speed-scaled spread, and lidar range noise used by sensors."""
    encoder_noise_std_ratio: float
    encoder_bias_left: float
    encoder_bias_right: float
    lidar_range_noise_std_m: float

NOISE_PRESETS: dict[NoiseLevel, NoiseConfig] = {
    NoiseLevel.LOW: NoiseConfig(
        encoder_noise_std_ratio=0.02,
        encoder_bias_left=0.005,
        encoder_bias_right=-0.003,
        lidar_range_noise_std_m=0.01,
    ),
    NoiseLevel.MEDIUM: NoiseConfig(
        encoder_noise_std_ratio=0.05,
        encoder_bias_left=0.015,
        encoder_bias_right=-0.010,
        lidar_range_noise_std_m=0.03,
    ),
    NoiseLevel.HIGH: NoiseConfig(
        encoder_noise_std_ratio=0.10,
        encoder_bias_left=0.04,
        encoder_bias_right=-0.03,
        lidar_range_noise_std_m=0.06,
    ),
}

@dataclass(frozen=True)
class GridConfig:
    """Grid cell size, log-odds update scores, occupancy probability cutoffs, and safety padding for OccupancyGrid."""
    #Reconsider this later
    cell_resolution_m: float = 0.20  # 12 m x 8 m -> 60 x 40 cells
    log_odds_occupied: float = 0.85  # score added when a lidar beam hits a cell
    log_odds_free: float = -0.40  # score subtracted when a lidar beam passes through a cell
    free_probability_max: float = 0.35  # below 35% occupancy probability -> FREE
    occupied_probability_min: float = 0.65  # above 65% occupancy probability -> OCCUPIED (between = UNKNOWN)
    safety_margin_m: float = 0.05