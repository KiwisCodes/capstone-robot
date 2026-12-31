from core.types import BuildingMap, Pose, Rectangle
from math import hypot
import numpy as np


MAP_WIDTH = 12 # m
MAP_HEIGHT = 8 # m
WALL_THICKNESS = 0.1 # m
LAST_VALID_WIDTH_VALUE = MAP_WIDTH - WALL_THICKNESS
LAST_VALID_HEIGHT_VALUE = MAP_HEIGHT - WALL_THICKNESS
START = Pose(1, 1, 0) # Heading to x axle
GOAL = (11, 7)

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
    closest_x = max(rect.x, min(pointX, rect.x + rect.width))
    closest_y = max(rect.y, min(pointY, rect.y + rect.height))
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

        start_distance = distance_to_rectangle(START.x, START.y, box)
        goal_distance = distance_to_rectangle(GOAL[0], GOAL[1], box)
        if start_distance >= KEEP_OUT_RADIUS and goal_distance >= KEEP_OUT_RADIUS:
            boxes.append(box)

    return tuple(boxes)

def make_map(seed: int) -> BuildingMap:
    return BuildingMap(
        MAP_WIDTH,
        MAP_HEIGHT,
        WALLS, 
        obstacles= make_obstacles(seed),
        start= START,
        goal= GOAL
    )


if __name__ == "__main__":
    building = make_map(42)
    assert len(building.walls) == 4

    for wall in building.walls:
        assert wall.x >= 0, wall                                # left edge
        assert wall.y >= 0, wall                                # bottom edge
        assert wall.x + wall.width <= building.width_m, wall    # right edge
        assert wall.y + wall.height <= building.height_m, wall  # top edge

    box = Rectangle(2, 2, 1, 1)
    assert distance_to_rectangle(2.4, 2.5, box) == 0  # inside
    assert distance_to_rectangle(1, 2.5, box) == 1    # left of it
    assert distance_to_rectangle(6, 7, box) == 5      # past the corner

    assert make_map(42) == make_map(42)  # same seed, same map
    assert make_map(42) != make_map(43)  # new seed, new map

    for box in building.obstacles:
        assert distance_to_rectangle(START.x, START.y, box) >= KEEP_OUT_RADIUS, box
        assert distance_to_rectangle(GOAL[0], GOAL[1], box) >= KEEP_OUT_RADIUS, box
    print("ok")
