from __future__ import annotations
from typing import Union
from ..i_scheduling_policy import ISchedulingPolicy
from ....protocol import ReservationRequest, ReservationGrant, ReservationDeny
from ....state import ReservationTable

# Vehicle blueprint IDs that receive emergency priority in CARLA
EMERGENCY_BLUEPRINTS = {"vehicle.ford.ambulance", "vehicle.carlamotors.firetruck"}


class PriorityPolicy(ISchedulingPolicy):
    """
    Priority-weighted scheduling — stub for future implementation.

    Intended behaviour:
      - Emergency vehicles (ambulance, fire truck) pre-empt existing grants
        by releasing conflicting reservations and granting immediately.
      - Standard vehicles fall back to FIFO evaluation.

    TODO: implement pre-emption logic once FIFOPolicy is validated.
    """

    def evaluate(
        self,
        request: ReservationRequest,
        table: ReservationTable,
        current_time: float,
    ) -> Union[ReservationGrant, ReservationDeny]:
        raise NotImplementedError(
            "PriorityPolicy is a planned extension. "
            "Use FIFOPolicy for the initial implementation."
        )
