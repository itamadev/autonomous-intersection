from __future__ import annotations
from abc import ABC, abstractmethod
from typing import Union
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import ReservationGrant
from src.protocol.reservation_request import ReservationRequest
from src.state.reservation_table import ReservationTable


class ISchedulingPolicy(ABC):
    """
    Pluggable grant algorithm for IntersectionManager.

    Implementations are fully interchangeable (Liskov Substitution).
    To add a new policy: subclass this, implement evaluate(), register
    it in IntersectionManager — no other code changes needed (Open/Closed).

    Current implementations:
      - FIFOPolicy        : first-come, first-served
      - PriorityPolicy    : emergency vehicles pre-empt existing grants  [stub]
      - GreedyLookAhead   : optimises intersection throughput             [stub]
    """

    @abstractmethod
    def evaluate(
        self,
        request: ReservationRequest,
        table: ReservationTable,
        current_time: float,
    ) -> Union[ReservationGrant, ReservationDeny]:
        """
        Inspect the request against the current reservation table
        and return either a Grant or a Deny.

        Must not mutate the table — mutation is the manager's responsibility.
        """
