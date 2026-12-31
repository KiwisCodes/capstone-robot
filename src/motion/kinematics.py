from math import atan2, cos, isclose, pi, sin

from core.config import RobotConfig, SimConfig
from core.types import WheelCmd, Pose

def wrap_angle(theta: float) -> float:
    """Same direction, expressed within -pi to pi."""
    return atan2(sin(theta), cos(theta))

class DifferentialDriveModel:
    def __init__(self, config: RobotConfig, simConfig: SimConfig) -> None:
        self._r = config.wheel_radius_m
        self._l = config.half_wheel_distance_m
        self._time_step = simConfig.time_step
        self._max_wheel_speed = config.max_wheel_speed_rad_per_second

    def forward_kinematics(self, cmd: WheelCmd) -> tuple[float, float]:
        """Wheel speeds -> (v in m/s, omega in rad/s)."""
        left, right = cmd.left_rad_per_second, cmd.right_rad_per_second
        v = self._r / 2 * (left + right)
        omega = self._r / (2 * self._l) * (right - left)
        return v, omega

    def inverse_kinematics(self, v: float, omega: float) -> WheelCmd:
        """Desired (v, omega) -> wheel speeds."""
        left_rad_per_second= (v - self._l * omega)  / self._r
        right_rad_per_second= (v + self._l * omega) / self._r

        fastest = max(abs(left_rad_per_second), abs(right_rad_per_second))

        if fastest > self._max_wheel_speed:
            scale = self._max_wheel_speed / fastest
            left_rad_per_second *= scale
            right_rad_per_second *= scale
             
        return WheelCmd(
            left_rad_per_second,
            right_rad_per_second
        )

    def step_pose(self, pose: Pose, cmd: WheelCmd) -> Pose:
        """Pose after driving at cmd for self._time_step seconds (midpoint)."""
        v, omega = self.forward_kinematics(cmd)
        theta_mid = pose.theta + omega * self._time_step / 2
        return Pose(
            x = pose.x + v * cos(theta_mid) * self._time_step, # x + d where d = v * dt * cos(theta)
            y = pose.y + v * sin(theta_mid) * self._time_step,
            theta=wrap_angle(pose.theta + omega * self._time_step)
        )

if __name__ == "__main__":
    model = DifferentialDriveModel(RobotConfig(), SimConfig())
    for left, right in [(10, 10), (-10, 10), (8, 12), (12, 8), (0, 10)]:
        v, omega = model.forward_kinematics(WheelCmd(left, right))
        back = model.inverse_kinematics(v, omega)
        print(f"L={left:>3} R={right:>3} -> v={v:.3f} m/s, omega={omega:+.3f} rad/s")
        assert isclose(back.left_rad_per_second, left, abs_tol=1e-9)
        assert isclose(back.right_rad_per_second, right, abs_tol=1e-9)

    v, omega = model.forward_kinematics(WheelCmd(10, 10))
    assert isclose(v, 0.5) and omega == 0  # straight
    v, omega = model.forward_kinematics(WheelCmd(-10, 10))
    assert v == 0 and isclose(omega, 10 / 3)  # spin counter-clockwise
    v, omega = model.forward_kinematics(WheelCmd(8, 12))
    assert v > 0 and omega > 0  # curve left

    pose = Pose(0.0, 0.0, 0.0)
    for tick in range(20):  # 20 ticks * 0.05 s = 1 s at 0.5 m/s
        pose = model.step_pose(pose, WheelCmd(10, 10))
    assert isclose(pose.x, 0.5) and pose.y == 0 and pose.theta == 0

    pose = Pose(1.0, 2.0, 0.0)
    for tick in range(20):  # spin in place, past pi
        pose = model.step_pose(pose, WheelCmd(-10, 10))
    assert pose.x == 1.0 and pose.y == 2.0
    assert isclose(pose.theta, 10 / 3 - 2 * pi)  # wrapped

    cmd = model.inverse_kinematics(1.0, 2.0)  # would need (14, 26)
    assert isclose(cmd.right_rad_per_second, 16.0)
    v, omega = model.forward_kinematics(cmd)
    assert isclose(omega / v, 2.0)  # slower, same curve

    cmd = model.inverse_kinematics(-1.0, 0.0)  # too fast in reverse
    assert isclose(cmd.left_rad_per_second, -16.0)
    assert isclose(cmd.right_rad_per_second, -16.0)
    print("ok")

