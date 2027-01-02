from abc import ABC, abstractmethod

from src.core.types import Cell, Rectangle


class PathPlanner(ABC):
    """Contract C4: subclass and implement plan() for Wavefront or A* planners."""

    @abstractmethod
    def plan(self, mask, start: Cell, goal: Cell) -> tuple[Cell, ...] | None:
        """Return cells from start to goal on the C-space mask, or None if blocked."""
        ...


class WorldQuery(ABC):
    """Contract C2: read-only obstacle access used by RangeSensor without editing TrueWorld."""

    @abstractmethod
    def get_solid_rectangles(self) -> tuple[Rectangle, ...] | None:
        """Return all solid walls and hidden obstacles for ray and collision checks."""
        ...

    @abstractmethod
    def get_known_walls(self) -> tuple[Rectangle, ...] | None:
        """Return only the fixed building walls known from the start."""
        ...
