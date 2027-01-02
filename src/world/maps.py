from src.core.types import BuildingMap, Coordinate, Pose, Rectangle
from math import hypot
from src.core.config import MapConfig
import numpy as np


MAP = MapConfig()
INNER_RIGHT = MAP.width_m - MAP.wall_thickness_m   # where the right wall starts
INNER_TOP = MAP.height_m - MAP.wall_thickness_m    # where the top wall starts

START = Pose(1, 1, 0)  # facing +x
GOAL = Coordinate(11, 7)

WALLS = (
    Rectangle(0, 0, MAP.width_m, MAP.wall_thickness_m),             # bottom
    Rectangle(0, 0, MAP.wall_thickness_m, MAP.height_m),            # left
    Rectangle(0, INNER_TOP, MAP.width_m, MAP.wall_thickness_m),     # top
    Rectangle(INNER_RIGHT, 0, MAP.wall_thickness_m, MAP.height_m),  # right
)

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
    while len(boxes) < MAP.obstacle_count:
        width = rng.uniform(MAP.obstacle_min_size_m, MAP.obstacle_max_size_m)
        height = rng.uniform(MAP.obstacle_min_size_m, MAP.obstacle_max_size_m)
        x = rng.uniform(MAP.wall_thickness_m, INNER_RIGHT - width)
        y = rng.uniform(MAP.wall_thickness_m, INNER_TOP - height)
        box = Rectangle(x, y, width, height)

        start_distance = distance_to_rectangle(START.x_m, START.y_m, box)
        goal_distance = distance_to_rectangle(GOAL.x_m, GOAL.y_m, box)
        if start_distance >= MAP.keep_out_radius_m and goal_distance >= MAP.keep_out_radius_m:
            boxes.append(box)

    return tuple(boxes)

def make_map() -> BuildingMap:
    """The floor plan the robot is allowed to know (no random boxes)."""
    return BuildingMap(
        name="default_room",
        width_m=MAP.width_m,
        height_m=MAP.height_m,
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
        assert distance_to_rectangle(START.x_m, START.y_m, box) >= MAP.keep_out_radius_m, box
        assert distance_to_rectangle(GOAL.x_m, GOAL.y_m, box) >= MAP.keep_out_radius_m, box
    print("ok")
