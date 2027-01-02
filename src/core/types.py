from dataclasses import dataclass
from enum import Enum

import numpy as np

from src.core.config import PathPlannerMode, PathTrackingMode, NoiseLevel


@dataclass(frozen=True)
class Coordinate:  # NEW
    """Continuous 2D floor point in metres (pass as goal or path waypoint)."""
    x_m: float
    y_m: float

@dataclass(frozen=True)
class Pose:
    """Robot position (m) and heading angle (rad, CCW from +x) for kinematics and sensors."""
    x_m: float
    y_m: float
    theta_rad: float


@dataclass(frozen=True)
class Rectangle:
    """Axis-aligned wall or crate box (x_m, y_m bottom-left corner) for world and ray checks."""
    x_m: float
    y_m: float
    width_m: float
    height_m: float


@dataclass(frozen=True)
class Cell:
    """Discrete (row, col) grid index used by OccupancyGrid and PathPlanner."""
    row: int
    col: int

@dataclass(frozen=True)
class WheelCommand:
    """Target left/right wheel speeds (rad/s) sent from controller to kinematics."""
    left_rad_s: float
    right_rad_s: float

@dataclass(frozen=True)
class EncoderReading:
    """Noisy measured wheel speeds (rad/s) passed from EncoderSensor to odometry."""
    left_rad_s: float
    right_rad_s: float

@dataclass(frozen=True)
class BeamReading:
    """One lidar ray result (relative angle, distance, hit flag) inside ScanReading."""
    angle_rad: float
    range_m: float
    is_hit: bool

@dataclass(frozen=True)
class ScanReading:
    """Full lidar sweep of BeamReading tuples passed from RangeSensor to OccupancyGrid."""
    beams: tuple[BeamReading, ...]

@dataclass(frozen=True)
class BuildingMap:
    """Static floorplan preset (walls, start pose, default goal) loaded by TrueWorld."""
    name: str
    width_m: float
    height_m: float
    known_walls: tuple[Rectangle, ...]
    start_pose: Pose
    goal: Coordinate

class SimulationState(Enum):
    """Current lifecycle state of the simulation loop shown in the UI."""
    IDLE = "idle"
    RUNNING = "running"
    PAUSED = "paused"
    GOAL_REACHED = "goal_reached"
    NO_PATH_FOUND = "no_path_found"

@dataclass(frozen=True)
class SimulationSnapshot:
    """Read-only snapshot of one tick handed to PygameRenderer.draw(snapshot)."""
    seed: int
    step_count: int
    state: SimulationState

    path_planner_mode: PathPlannerMode
    path_tracking_mode: PathTrackingMode
    noise_level: NoiseLevel

    true_pose: Pose
    est_pose: Pose
    last_command: WheelCommand
    known_walls: tuple[Rectangle, ...]
    hidden_obstacles: tuple[Rectangle, ...]
    lidar_scan: ScanReading

    goal: Coordinate
    # 0 = UNKNOWN, 1 = FREE, 2 = OCCUPIED
    grid_states: np.ndarray
    configuration_space_mask: np.ndarray | None
    path: tuple[Cell, ...] | None