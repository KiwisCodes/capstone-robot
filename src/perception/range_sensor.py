import math

import numpy as np

from src.core.config import NoiseConfig, SensorConfig
from src.core.interfaces import WorldQuery
from src.core.types import BeamReading, Pose, Rectangle, ScanReading


class RangeSensor:
    """Simulates a noisy 2D lidar scanning solid walls and obstacles."""

    def __init__(
        self,
        sensor_config: SensorConfig,
        noise_config: NoiseConfig,
        rng: np.random.Generator,  # random number generator (seeded for reproducible noise)
        step_m: float = 0.02,  # size of each footstep along a ray
    ) -> None:
        """Store sensor settings, noise settings, seeded random number generator, and ray step size."""
        self._sensor = sensor_config
        self._noise = noise_config
        self._rng = rng
        self._step_m = step_m

    def scan(self, world_query: WorldQuery, true_pose: Pose) -> ScanReading:
        """Cast all lidar beams from true_pose and return a ScanReading."""
        rects = world_query.get_solid_rectangles() or ()
        beams = []

        for rel_angle_rad in self._beam_angles():
            # Convert robot-local offset to world angle (0 rad = +X right)
            world_angle_rad = true_pose.theta_rad + rel_angle_rad
            distance_m, is_hit = self._cast_ray(
                true_pose.x_m,
                true_pose.y_m,
                world_angle_rad,
                rects,
            )

            if is_hit:
                # Add Gaussian noise only on real hits, then clamp to [step_m, max_range_m]
                noise_m = self._rng.normal(0.0, self._noise.lidar_range_noise_std_m)
                distance_m = min(
                    max(distance_m + noise_m, self._step_m),
                    self._sensor.max_range_m,
                )

            # Store robot-local angle in BeamReading (misses stay exact max_range_m)
            beams.append(BeamReading(rel_angle_rad, distance_m, is_hit))

        return ScanReading(beams=tuple(beams))

    def _beam_angles(self) -> list[float]:
        """Return beam angle offsets relative to the robot's nose."""
        count = self._sensor.num_beams
        if count == 1:
            return [0.0]
        start_rad = -self._sensor.fov_rad / 2  # starts on robot's right (-90 deg)
        gap_rad = self._sensor.fov_rad / (count - 1)  # 19 beams -> 18 gaps
        return [start_rad + i * gap_rad for i in range(count)]  # i = 0..18

    def _cast_ray(
        self,
        origin_x_m: float,
        origin_y_m: float,
        world_angle_rad: float,
        rects: tuple[Rectangle, ...],
    ) -> tuple[float, bool]:
        """Walk forward in small steps until hitting a rectangle or max range."""
        # Length-1 direction arrow along the beam
        dx = math.cos(world_angle_rad)
        dy = math.sin(world_angle_rad)
        distance_m = self._step_m

        while distance_m <= self._sensor.max_range_m:
            x_m = origin_x_m + distance_m * dx
            y_m = origin_y_m + distance_m * dy
            if any(self._point_in_rect(x_m, y_m, rect) for rect in rects):
                return distance_m, True
            distance_m += self._step_m

        # Reached max range without hitting anything
        return self._sensor.max_range_m, False

    def _point_in_rect(self, x_m: float, y_m: float, rect: Rectangle) -> bool:
        """Return True if (x_m, y_m) is inside rect."""
        return (
            rect.x_m <= x_m <= rect.x_m + rect.width_m
            and rect.y_m <= y_m <= rect.y_m + rect.height_m
        )