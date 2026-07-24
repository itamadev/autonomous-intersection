from __future__ import annotations
from typing import TYPE_CHECKING, Optional, Union
from .trajectory_planner import TrajectoryPlanner
from .speed_controller import SpeedController
from ...carla_interface.i_carla_interface import ICarlaInterface
from ...agents.intersection.intersection_manager import IntersectionManager
from ...protocol import ReservationRequest, ReservationGrant, ReservationDeny, ReservationCancel
from ...state.vehicle_state import VehicleState, ReservationStatus

if TYPE_CHECKING:
    from ...network.intersection_network import IntersectionNetwork


_APPROACH_DISTANCE_M = 50.0     # metres: start reservation process at this distance
_LATE_ARRIVAL_THRESHOLD = 0.5   # seconds: re-request if arrival delta exceeds this


class VehicleAgent:
    """
    Autonomous vehicle agent.

    Each tick the agent:
      1. Reads its current state from WorldStateProvider
      2. Detects whether it is approaching a managed intersection
      3. Sends a ReservationRequest via IntersectionNetwork if needed
      4. Follows the granted speed profile, or decelerates on denial
      5. Notifies the network when it has cleared the intersection

    Depends only on ICarlaInterface and IntersectionNetwork — never
    on concrete CARLA types (Dependency Inversion).
    """

    def __init__(
        self,
        vehicle_id: str,
        carla: ICarlaInterface,
        planner: TrajectoryPlanner,
        controller: SpeedController,
        network: Optional[IntersectionNetwork] = None,
    ) -> None:
        self.vehicle_id = vehicle_id
        self._carla = carla
        self._planner = planner
        self._controller = controller
        self._network: Optional[IntersectionNetwork] = network

        self._current_grant: Optional[ReservationGrant] = None
        self._target_manager: Optional[IntersectionManager] = None
        self._pending_request_id: Optional[str] = None

    # ------------------------------------------------------------------
    # Main tick
    # ------------------------------------------------------------------

    def tick(self, state: VehicleState, sim_time: float) -> None:
        """Call once per simulation tick with the latest vehicle state."""

        if state.reservation_status == ReservationStatus.IDLE:
            self._handle_idle(state, sim_time)

        elif state.reservation_status == ReservationStatus.REQUESTING:
            # Waiting for a response — nothing to do until manager responds
            self._check_late_arrival(state, sim_time)

        elif state.reservation_status == ReservationStatus.GRANTED:
            self._follow_grant(state)

        elif state.reservation_status == ReservationStatus.DENIED:
            self._handle_denial(state)

        elif state.reservation_status == ReservationStatus.CLEARING:
            self._check_cleared(state)

    # ------------------------------------------------------------------
    # State handlers
    # ------------------------------------------------------------------

    def _handle_idle(self, state: VehicleState, sim_time: float) -> None:
        """
        TODO: detect nearby intersection using CARLA waypoint API.
        When within APPROACH_DISTANCE_M, compute trajectory and send request
        via self._network.handle_request() (or directly to self._target_manager).
        """
        if self._network is not None:
            self._target_manager = self._network.current_manager_for(self.vehicle_id)
        # Full implementation depends on CARLA waypoint integration (Phase 2)

    def _follow_grant(self, state: VehicleState) -> None:
        """Apply the confirmed speed profile from the grant."""
        if self._current_grant:
            # TODO: index into speed_profile by elapsed ticks since grant
            target_speed = self._current_grant.speed_profile[0]
            self._controller.set_target_speed(self.vehicle_id, target_speed)

    def _handle_denial(self, state: VehicleState) -> None:
        """Decelerate and schedule a retry."""
        self._controller.decelerate(self.vehicle_id)
        # TODO: retry request when earliest_retry_time is reached

    def _check_late_arrival(self, state: VehicleState, sim_time: float) -> None:
        """Re-request if actual arrival will differ significantly from planned."""
        # TODO: compare projected arrival vs confirmed slot; cancel + re-request if needed
        pass

    def _check_cleared(self, state: VehicleState) -> None:
        """Notify network once the vehicle exits the intersection."""
        # TODO: detect exit via CARLA waypoint (Phase 2)
        # When exit is confirmed:
        if self._network is not None:
            self._target_manager = self._network.on_vehicle_cleared(self.vehicle_id)
        elif self._target_manager is not None:
            self._target_manager.on_vehicle_cleared(self.vehicle_id)
            self._target_manager = None

    # ------------------------------------------------------------------
    # Protocol callbacks (called by IntersectionManager responses)
    # ------------------------------------------------------------------

    def on_grant(self, grant: ReservationGrant) -> None:
        self._current_grant = grant
        self._pending_request_id = None

    def on_deny(self, deny: ReservationDeny) -> None:
        self._current_grant = None
        self._pending_request_id = None
        # SpeedController will handle deceleration on next tick

    def send_cancel(self, manager: IntersectionManager, reason: str = "") -> None:
        if self._pending_request_id:
            cancel = ReservationCancel(
                vehicle_id=self.vehicle_id,
                request_id=self._pending_request_id,
                reason=reason,
            )
            manager.handle_cancel(cancel)
            self._pending_request_id = None
            self._current_grant = None
