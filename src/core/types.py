from dataclasses import dataclass # a named group of values

@dataclass(frozen=True)   # frozen: can't be changed after creation
class Pose:
    x: float      # m
    y: float      # m
    theta: float  # rad, counter-clockwise from +x

@dataclass(frozen=True)
class WheelCmd:
    # How fast should each wheel turn ? 
    left_rad_per_second: float
    right_rad_per_second: float


@dataclass(frozen=True)
class EncoderReading:
    # How fast did the wheels seem to turn? 
    left_rad_per_second: float
    right_rad_per_second: float

@dataclass(frozen=True)
class ScanReading:
    # What did the range sensor see ? 
    # tuple to hold the list that cannot be changed
    # each value of the three will represent a laser 
    angles_rad: tuple[float, ...]
    ranges_m: tuple[float, ...]
    hit: tuple[bool, ...]

@dataclass(frozen=True)
class Rectangle:
    # Where is a wall or box?
    x: float # m
    y: float # m (bottom left corner pair x,y)
    width: float
    height: float

@dataclass(frozen=True)
class Cell:
    # Which grid square?
    row: int 
    col: int

@dataclass(frozen=True)
class BuildingMap:
    # The floor plan - how big the building is, what's in it, and where the robot starts and ends.
    width_m: float
    height_m: float
    walls:  tuple[Rectangle, ...]
    obstacles: tuple[Rectangle, ...]
    start: Pose
    goal: tuple[float, float] # the target point in metres



