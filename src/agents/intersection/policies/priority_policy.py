from __future__ import annotations
from typing import Union
from src.agents.intersection.i_scheduling_policy import ISchedulingPolicy
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import ReservationGrant
from src.protocol.reservation_request import ReservationRequest
from src.state.reservation_table import ReservationTable

# Vehicle type ids that receive emergency priority
EMERGENCY_BLUEPRINTS = {"emergency_ambulance", "emergency_firetruck"}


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
