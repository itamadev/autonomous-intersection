"""Runtime routing state for a single vehicle."""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional


@dataclass
class VehicleRoute:
    """
    Runtime routing state for a single vehicle.

    sequence:      Ordered intersection_ids from origin to destination (inclusive).
    current_index: Index into sequence for the intersection currently being approached
                   or cleared (0-based).
    completed:     True once the vehicle has cleared the final intersection.
    """
    vehicle_id: str
    sequence: List[str]
    current_index: int = 0
    completed: bool = False

    @property
    def current_intersection_id(self) -> Optional[str]:
        if self.current_index < len(self.sequence):
            return self.sequence[self.current_index]
        return None

    @property
    def next_intersection_id(self) -> Optional[str]:
        nxt = self.current_index + 1
        if nxt < len(self.sequence):
            return self.sequence[nxt]
        return None

    def advance(self) -> None:
        """Move the vehicle one step forward in its route."""
        self.current_index += 1
        if self.current_index >= len(self.sequence):
            self.completed = True
