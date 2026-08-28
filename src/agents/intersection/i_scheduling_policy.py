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
      - FIFOPolicy     : first-come, first-served
      - PriorityPolicy : emergency vehicles pre-empt reservations held by
                         ordinary traffic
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
        A policy that needs an existing reservation released names its holder in
        the grant's preempted_vehicle_ids; the manager performs the release.
        """

    def reset(self) -> None:      # noqa: B027 - optional hook, not abstract
        """
        Discard any per-scenario state before a new run.

        A no-op by default, since a policy that decides from the table alone
        carries nothing. Policies that remember something about the vehicles
        they have granted override this so state cannot leak between scenarios,
        which is exactly the defect the managers themselves once had.

        Deliberately concrete rather than abstract: a stateless policy has
        nothing to reset, and forcing every implementation to write an empty
        override would be noise.
        """

    def mark_committed(self, vehicle_id: str) -> None:  # noqa: B027 - optional hook
        """
        Note that a vehicle has entered the junction and can no longer yield.

        A no-op by default, since a policy that never displaces anyone has no
        use for it. A pre-empting policy must honour it: a vehicle mid-crossing
        cannot stop, so taking its reservation would put two vehicles in the
        same space.
        """

    def is_committed(self, vehicle_id: str) -> bool:
        """
        Whether this vehicle has entered the junction and can no longer yield.

        False by default, matching mark_committed's default of doing nothing.
        The manager asks before releasing a reservation on a vehicle's behalf:
        a vehicle mid-crossing must keep the tiles it is standing on whatever
        else happens to its request.
        """
        return False

    def forget(self, vehicle_id: str) -> None:   # noqa: B027 - optional hook
        """
        Discard anything remembered about one vehicle, once it holds nothing.

        A no-op by default. Policies that keep per-vehicle state implement this
        so the record cannot outlive the reservation it describes.
        """
