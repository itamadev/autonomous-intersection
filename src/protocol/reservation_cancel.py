from __future__ import annotations
from dataclasses import dataclass
import time


@dataclass
class ReservationCancel:
    """
    Sent by VehicleAgent when plans change mid-approach.
    The IntersectionManager frees the reserved tiles immediately.
    """
    vehicle_id: str
    request_id: str
    reason: str = ""
    timestamp: float = 0.0

    def __post_init__(self) -> None:
        if not self.timestamp:
            self.timestamp = time.time()
