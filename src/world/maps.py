from src.core.types import BuildingMap, Coordinate, Pose, Rectangle
from math import hypot
import numpy as np


MAP_WIDTH = 12 # m
MAP_HEIGHT = 8 # m
WALL_THICKNESS = 0.1 # m
LAST_VALID_WIDTH_VALUE = MAP_WIDTH - WALL_THICKNESS
LAST_VALID_HEIGHT_VALUE = MAP_HEIGHT - WALL_THICKNESS
START = Pose(1, 1, 0) # Heading to x axle
GOAL = Coordinate(11, 7)

WALLS = (Rectangle(0, 0, MAP_WIDTH, WALL_THICKNESS),                            # Bottom Wall
         Rectangle(0, 0, WALL_THICKNESS, MAP_HEIGHT),                           # Left
         Rectangle(0, LAST_VALID_HEIGHT_VALUE, MAP_WIDTH, WALL_THICKNESS),      # Top
         Rectangle(LAST_VALID_WIDTH_VALUE, 0, WALL_THICKNESS, MAP_HEIGHT))      # Right

OBSTACLE_COUNT = 12
OBSTACLE_MIN_SIZE = 0.4 # m 
OBSTACLE_MAX_SIZE = 1.0 # m 
KEEP_OUT_RADIUS = 0.6 # m - i.e free space around start and goal

def distance_to_rectangle(pointX: float, pointY: float, rect: Rectangle) -> float:
    """Distance from a point to the closest point of rect (0 if inside).
        Measures a distance from one point to one obstacle
        one point (pointX, pointY) -> coordinate
    """
    closest_x = max(rect.x_m, min(pointX, rect.x_m + rect.width_m))
    closest_y = max(rect.y_m, min(pointY, rect.y_m + rect.height_m))
    return hypot(pointX - closest_x, pointY - closest_y)

def make_obstacles(seed: int) -> tuple[Rectangle, ...]:
    """Random boxes inside the walls, away from start and goal."""
    rng = np.random.default_rng(seed) # reproducible seed
    boxes = []
    while len(boxes) < OBSTACLE_COUNT:
        width = rng.uniform(OBSTACLE_MIN_SIZE, OBSTACLE_MAX_SIZE)
        height = rng.uniform(OBSTACLE_MIN_SIZE, OBSTACLE_MAX_SIZE)
        x = rng.uniform(WALL_THICKNESS, LAST_VALID_WIDTH_VALUE - width)
        y = rng.uniform(WALL_THICKNESS, LAST_VALID_HEIGHT_VALUE - height)
        box = Rectangle(x, y, width, height)

        start_distance = distance_to_rectangle(START.x_m, START.y_m, box)
        goal_distance = distance_to_rectangle(GOAL.x_m, GOAL.y_m, box)
        if start_distance >= KEEP_OUT_RADIUS and goal_distance >= KEEP_OUT_RADIUS:
            boxes.append(box)

    return tuple(boxes)

def make_map() -> BuildingMap:
    """The floor plan the robot is allowed to know (no random boxes)."""
    return BuildingMap(
        name="default_room",
        width_m=MAP_WIDTH,
        height_m=MAP_HEIGHT,
        known_walls=WALLS,
        start_pose=START,
        goal=GOAL,
    )


if __name__ == "__main__":
    building = make_map()
    assert len(building.known_walls) == 4

    for wall in building.known_walls:
        assert wall.x_m >= 0, wall                                # left edge
        assert wall.y_m >= 0, wall                                # bottom edge
        assert wall.x_m + wall.width_m <= building.width_m, wall    # right edge
        assert wall.y_m + wall.height_m <= building.height_m, wall  # top edge

    box = Rectangle(2, 2, 1, 1)
    assert distance_to_rectangle(2.4, 2.5, box) == 0  # inside
    assert distance_to_rectangle(1, 2.5, box) == 1    # left of it
    assert distance_to_rectangle(6, 7, box) == 5      # past the corner

    assert make_obstacles(42) == make_obstacles(42)  # same seed, same boxes
    assert make_obstacles(42) != make_obstacles(43)  # new seed, new boxes

    for box in make_obstacles(42):
        assert distance_to_rectangle(START.x_m, START.y_m, box) >= KEEP_OUT_RADIUS, box
        assert distance_to_rectangle(GOAL.x_m, GOAL.y_m, box) >= KEEP_OUT_RADIUS, box
    print("ok")
