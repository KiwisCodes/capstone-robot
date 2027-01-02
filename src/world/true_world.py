from src.core.config import RobotConfig, SimulationConfig
from src.core.interfaces import WorldQuery
from src.core.types import BuildingMap, Pose, Rectangle, WheelCommand
from src.motion.kinematics import DifferentialDriveModel
from src.world.maps import distance_to_rectangle, make_map, make_obstacles


class TrueWorld(WorldQuery):
    def __init__(
        self,
        building: BuildingMap,
        hidden_obstacles: tuple[Rectangle, ...],
        robot: RobotConfig,
        sim: SimulationConfig,
    ) -> None:
        self._building = building
        self._hidden_obstacles = hidden_obstacles
        self._robot_radius = robot.body_radius_m
        self._model = DifferentialDriveModel(robot, sim)
        self._true_pose = building.start_pose

    @property
    def true_pose(self) -> Pose:
        """Where the robot really is (read-only)."""
        return self._true_pose

    def get_known_walls(self) -> tuple[Rectangle, ...]:
        return self._building.known_walls

    def get_solid_rectangles(self) -> tuple[Rectangle, ...]:
        return self._building.known_walls + self._hidden_obstacles

    def collides(self, pose: Pose) -> bool:
        """True if the robot's body would overlap a wall or box."""
        for rect in self.get_solid_rectangles():
            if distance_to_rectangle(pose.x_m, pose.y_m, rect) < self._robot_radius:
                return True
        return False

    def step_robot(self, cmd: WheelCommand) -> bool:
        """Move for one tick. Returns False if something blocked the robot."""
        new_pose = self._model.step_pose(self._true_pose, cmd)
        if self.collides(new_pose):
            return False
        self._true_pose = new_pose
        return True
    
if __name__ == "__main__":
    world = TrueWorld(make_map(), make_obstacles(42), RobotConfig(), SimulationConfig())
    assert not world.collides(world._true_pose)

    assert world.step_robot(WheelCommand(10, 10))  # free floor: it moves
    assert world._true_pose.x_m > 1

    for _ in range(1000):  # drive right until something blocks it
        moved = world.step_robot(WheelCommand(10, 10))
    assert not moved
    assert not world.collides(world._true_pose)  # stopped before overlapping

    assert world.step_robot(WheelCommand(-10, -10))  # it can back away
    print("ok")
