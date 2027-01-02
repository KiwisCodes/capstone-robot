from math import atan2, cos, isclose, pi, sin

from src.core.config import RobotConfig, SimulationConfig
from src.core.types import Pose, WheelCommand


def wrap_angle(theta_rad: float) -> float:
    """Same direction, expressed within -pi to pi."""
    return atan2(sin(theta_rad), cos(theta_rad))


class DifferentialDriveModel:
    """Shared FK/IK math (C1) reused by TrueWorld, EncoderOdometry, and controllers."""

    def __init__(self, config: RobotConfig, sim_config: SimulationConfig) -> None:
        self._r = config.wheel_radius_m
        self._l = config.half_axle_length_m
        self._time_step = sim_config.dt_s
        self._max_wheel_speed = config.max_wheel_rad_s

    def forward_kinematics(self, cmd: WheelCommand) -> tuple[float, float]:
        """Wheel speeds -> (v in m/s, omega in rad/s)."""
        left, right = cmd.left_rad_s, cmd.right_rad_s
        v = self._r / 2 * (left + right)
        omega = self._r / (2 * self._l) * (right - left)
        return v, omega

    def inverse_kinematics(self, v: float, omega: float) -> WheelCommand:
        """Desired (v, omega) -> wheel speeds."""
        left_rad_s = (v - self._l * omega) / self._r
        right_rad_s = (v + self._l * omega) / self._r

        fastest = max(abs(left_rad_s), abs(right_rad_s))

        if fastest > self._max_wheel_speed:
            scale = self._max_wheel_speed / fastest
            left_rad_s *= scale
            right_rad_s *= scale

        return WheelCommand(
            left_rad_s,
            right_rad_s
        )

    def step_pose(self, pose: Pose, cmd: WheelCommand) -> Pose:
        """Pose after driving at cmd for self._time_step seconds (midpoint)."""
        v, omega = self.forward_kinematics(cmd)
        theta_mid = pose.theta_rad + omega * self._time_step / 2
        return Pose(
            x_m=pose.x_m + v * cos(theta_mid) * self._time_step,  # x + d where d = v * dt * cos(theta)
            y_m=pose.y_m + v * sin(theta_mid) * self._time_step,
            theta_rad=wrap_angle(pose.theta_rad + omega * self._time_step)
        )


if __name__ == "__main__":
    model = DifferentialDriveModel(RobotConfig(), SimulationConfig())
    for left, right in [(10, 10), (-10, 10), (8, 12), (12, 8), (0, 10)]:
        v, omega = model.forward_kinematics(WheelCommand(left, right))
        back = model.inverse_kinematics(v, omega)
        print(f"L={left:>3} R={right:>3} -> v={v:.3f} m/s, omega={omega:+.3f} rad/s")
        assert isclose(back.left_rad_s, left, abs_tol=1e-9)
        assert isclose(back.right_rad_s, right, abs_tol=1e-9)

    v, omega = model.forward_kinematics(WheelCommand(10, 10))
    assert isclose(v, 0.5) and omega == 0  # straight
    v, omega = model.forward_kinematics(WheelCommand(-10, 10))
    assert v == 0 and isclose(omega, 10 / 3)  # spin counter-clockwise
    v, omega = model.forward_kinematics(WheelCommand(8, 12))
    assert v > 0 and omega > 0  # curve left

    pose = Pose(0.0, 0.0, 0.0)
    for tick in range(20):  # 20 ticks * 0.05 s = 1 s at 0.5 m/s
        pose = model.step_pose(pose, WheelCommand(10, 10))
    assert isclose(pose.x_m, 0.5) and pose.y_m == 0 and pose.theta_rad == 0

    pose = Pose(1.0, 2.0, 0.0)
    for tick in range(20):  # spin in place, past pi
        pose = model.step_pose(pose, WheelCommand(-10, 10))
    assert pose.x_m == 1.0 and pose.y_m == 2.0
    assert isclose(pose.theta_rad, 10 / 3 - 2 * pi)  # wrapped

    cmd = model.inverse_kinematics(1.0, 2.0)  # would need (14, 26)
    assert isclose(cmd.right_rad_s, 16.0)
    v, omega = model.forward_kinematics(cmd)
    assert isclose(omega / v, 2.0)  # slower, same curve

    cmd = model.inverse_kinematics(-1.0, 0.0)  # too fast in reverse
    assert isclose(cmd.left_rad_s, -16.0)
    assert isclose(cmd.right_rad_s, -16.0)
    print("ok")

