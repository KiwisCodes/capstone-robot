from abc import ABC, abstractmethod
from core.types import Cell, Rectangle

class Planner(ABC):
    @abstractmethod
    def plan(self, mask, start: Cell, goal: Cell) -> list[Cell] | None:
        """Return the cells from start to goal, or None if there is no path."""
        ...

class WorldQuery(ABC):
    @abstractmethod
    def get_solid_rectangles(self) -> tuple[Rectangle, ...] | None:
        ...

    @abstractmethod
    def get_known_walls(self) -> tuple[Rectangle, ...] | None:
        ...
