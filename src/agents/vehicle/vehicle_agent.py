from __future__ import annotations
from typing import TYPE_CHECKING, Callable, Optional
from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
from src.agents.vehicle.speed_controller import SpeedController
from src.sim_interface.i_sim_interface import ISimInterface
from src.agents.intersection.intersection_manager import IntersectionManager
from src.protocol.reservation_cancel import ReservationCancel
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import ReservationGrant
from src.state.reservation_status import ReservationStatus
from src.state.vehicle_state import VehicleState

if TYPE_CHECKING:  # pragma: no cover - these imports would cycle at runtime
    from src.analytics.simulation_driver import ISimulationDriver
    from src.network.intersection_network import IntersectionNetwork


_DEFAULT_LATE_ARRIVAL_THRESHOLD_S = 0.5


class VehicleAgent:
    """
    Autonomous vehicle agent.

    Each tick the agent:
      1. Reads its current state from WorldStateProvider
      2. Detects whether it is approaching a managed intersection
      3. Sends a ReservationRequest via IntersectionNetwork if needed
      4. Follows the granted speed profile, or decelerates on denial
      5. Notifies the network when it has cleared the intersection

    Depends only on ISimInterface and IntersectionNetwork — never on traci or
    any other concrete simulator type (Dependency Inversion). Every road-network
    question it asks (how far to the next junction, which way through it) goes
    through the interface, which is why the same FSM runs unchanged against
    SimMock and against live SUMO.
    """

    def __init__(
        self,
        vehicle_id: str,
        sim: ISimInterface,
        planner: TrajectoryPlanner,
        controller: SpeedController,
        network: Optional[IntersectionNetwork] = None,
        late_arrival_threshold_s: float = _DEFAULT_LATE_ARRIVAL_THRESHOLD_S,
        driver: Optional["ISimulationDriver"] = None,
    ) -> None:
        """
        Args:
            late_arrival_threshold_s: How far behind its confirmed slot a vehicle
                                      may fall before it cancels and re-requests.
                                      Must match the planner's arrival tolerance;
                                      ScenarioRunner passes one value to both.
            driver:                   World model used to measure the distance to
                                      the junction ahead. It must be the one the
                                      request path uses: asking a different source
                                      let the stop-line rule and the reservation
                                      disagree about whether a junction was even
                                      there. Falls back to the simulator when
                                      absent.
        """
        self.vehicle_id = vehicle_id
        self._late_arrival_threshold_s = late_arrival_threshold_s
        self._sim = sim
        self._planner = planner
        self._controller = controller
        self._network: Optional[IntersectionNetwork] = network
        self._driver = driver

        self._current_grant: Optional[ReservationGrant] = None
        self._current_deny: Optional[ReservationDeny] = None
        self._target_manager: Optional[IntersectionManager] = None
        self._pending_request_id: Optional[str] = None
        self._was_in_junction: bool = False
        # Whether a manager has been told. Separate from _was_in_junction so
        # a commitment missed for want of a manager can still be reported.
        self._committed: bool = False
        self._cancel_observer: Optional[Callable[[ReservationCancel], None]] = None

    # ------------------------------------------------------------------
    # Main tick
    # ------------------------------------------------------------------

    def tick(self, state: VehicleState, sim_time: float) -> None:
        """Call once per simulation tick with the latest vehicle state."""
        self.note_junction_entry(state)

        if state.reservation_status == ReservationStatus.IDLE:
            self._handle_idle(state, sim_time)

        elif state.reservation_status == ReservationStatus.GRANTED:
            self._follow_grant(state, sim_time)
            self._check_late_arrival(state, sim_time)

        elif state.reservation_status == ReservationStatus.DENIED:
            self._handle_denial(state, sim_time)

        elif state.reservation_status == ReservationStatus.CLEARING:
            self._check_cleared(state)

    def note_junction_entry(self, state: VehicleState) -> None:
        """
        Record the moment the vehicle enters the junction, before anything else.

        Public and idempotent, because the ordering matters beyond one agent.
        ScenarioRunner calls it for every vehicle before it evaluates any
        request: within a single tick it asks one agent for a reservation before
        another has ticked, so a vehicle that entered the junction this tick
        would not yet be committed when an emergency request was judged against
        its tiles. tick() still calls it, so an agent driven on its own is
        correct too.

        Entering commits it: from here it cannot stop, so its reservation must
        stop being offered to anyone at any priority.

        This is driven by physical position, not by reservation status, and it
        runs at the top of the tick for the same reason. The drivers move a
        vehicle to CLEARING in after_agent_tick(), which is a tick *after* it is
        physically inside — so a check that waited for CLEARING left a window
        where a vehicle already in the junction was still displaceable. An
        emergency request arriving in that window was granted over its tiles,
        the manager released them, and on_preempted then exempted the crossing
        vehicle from stopping: two vehicles in one space, the exact hazard the
        commitment rule exists to prevent.
        """
        if not state.is_in_junction:
            return

        # Entering is one fact; telling the manager is another, and they are
        # tracked separately because they can happen on different ticks. Setting
        # the latch and returning early meant a vehicle that reached the junction
        # while no manager was attached — the route completed, or _check_cleared
        # having just cleared it — could never be marked committed, and no later
        # tick could recover. A pre-empting policy then saw it as displaceable
        # while on_preempted exempted it from stopping, because the latch was set.
        self._was_in_junction = True
        if self._committed or self._target_manager is None:
            return
        self._committed = True
        self._target_manager.mark_committed(self.vehicle_id)

    # ------------------------------------------------------------------
    # State handlers
    # ------------------------------------------------------------------

    def _handle_idle(self, state: VehicleState, sim_time: float) -> None:
        """
        Track the intersection ahead while cruising.

        The agent stays IDLE until it is within the approach distance of a managed
        junction; ScenarioRunner performs the actual request at that point, since
        it owns the DataCollector instrumentation around the protocol exchange.
        While cruising, speed control belongs to the simulator's own
        car-following model rather than to a stale target speed.
        """
        if self._network is not None:
            self._target_manager = self._network.current_manager_for(self.vehicle_id)
        self._current_grant = None
        self._current_deny = None
        self._hold_at_stop_line(state)

    def _follow_grant(self, state: VehicleState, sim_time: float) -> None:
        """
        Apply the confirmed speed profile from the grant.

        The profile is a per-tick sequence starting at the confirmed arrival
        time; indexing it by elapsed ticks keeps the vehicle on the exact
        space-time path the manager reserved. Before the slot opens the vehicle
        holds the first entry; once the profile is exhausted it holds the last,
        which carries it out of the junction.

        **Only lateness is guarded, and that asymmetry is deliberate.** The
        confirmed arrival is predicted from this vehicle's own kinematics, and
        the profile commands exactly the speed that prediction assumed, so the
        vehicle can be delayed by traffic but cannot outrun its own plan.
        Measured over a live run: 66 junction entries, none earlier than 0.05 s
        before the confirmed time, and none early by more than a tick.

        Holding a vehicle back to wait for its slot was tried and is worse than
        the problem. Braking invalidates the prediction the grant was issued
        from, so the vehicle then misses the slot it was waiting for, cancels,
        re-requests and misses again — the livelock ARCHITECTURE §5.7 describes.
        Measured at Heavy density it halved throughput, 9.5 to 5.0 veh/min, and
        raised mean wait from 0.50 s to 2.29 s.
        """
        if not self._current_grant:
            return

        profile = self._current_grant.speed_profile
        if not profile:
            return

        elapsed = sim_time - self._current_grant.confirmed_arrival_time
        index = self._planner.timestep_at(elapsed)
        index = max(0, min(index, len(profile) - 1))
        self._controller.set_target_speed(self.vehicle_id, profile[index])

    def _handle_denial(self, state: VehicleState, sim_time: float) -> None:
        """
        Decelerate while the slot is unavailable, then retry.

        Returning to IDLE is what triggers the retry: ScenarioRunner re-issues a
        request for any IDLE or DENIED vehicle within approach distance, so the
        next tick produces a fresh request with an updated arrival estimate.
        """
        if self._current_deny and sim_time >= self._current_deny.earliest_retry_time:
            self._current_deny = None
            state.reservation_status = ReservationStatus.IDLE
            return
        self._hold_at_stop_line(state)

    def _hold_at_stop_line(self, state: VehicleState) -> None:
        """
        Enforce the protocol's safety invariant: only a vehicle holding a grant
        may cross into a junction.

        Without this the protocol is merely advisory — a vehicle refused close
        to the junction cannot shed enough speed in time and drives through
        space it never reserved, which is exactly how two ungranted vehicles
        end up meeting inside one. Constraining an ungranted vehicle to a speed
        it can still stop from makes entry impossible rather than unlikely.

        A vehicle with no junction ahead, or already inside one, is left to the
        simulator's own car-following model.

        The distance comes from the same world model the request path measures
        against. It used to come from the simulator directly, which SimMock only
        answers for test-staged vehicles — so on every mock run this found no
        junction ahead and handed the vehicle back to the car-following model.
        The invariant this method exists to enforce was never enforced there at
        all, in the mode used for CI.
        """
        if state.is_in_junction:
            return

        distance_m = self._distance_to_junction_ahead(state)
        if distance_m is None:
            self._sim.release_speed_control(self.vehicle_id)
            return

        self._controller.brake_for_stop_line(self.vehicle_id, distance_m=distance_m)

    def _distance_to_junction_ahead(self, state: VehicleState) -> Optional[float]:
        """Metres to the junction this vehicle is approaching, or None."""
        if self._driver is not None and self._network is not None:
            route = self._network.get_route(self.vehicle_id)
            intersection_id = route.current_intersection_id if route else None
            if intersection_id is None:
                return None
            return self._driver.distance_to_intersection(
                self.vehicle_id, state, intersection_id
            )

        ahead = self._sim.next_junction(self.vehicle_id)
        return None if ahead is None else ahead[1]

    def _check_late_arrival(self, state: VehicleState, sim_time: float) -> None:
        """
        Cancel the reservation if the vehicle can no longer meet its slot.

        Traffic ahead can hold a vehicle back past the time it promised to be in
        the junction. Holding tiles it cannot use would block other vehicles, so
        the reservation is released and the approach restarts from IDLE.

        The deadline comes from the grant when the controller states one. A
        reservation policy times a grant to this vehicle's own kinematics, so
        drifting off that prediction by more than the tolerance means the plan
        is void; a fixed signal instead gives the whole queue until its green
        ends, and a vehicle a few seconds behind is still entitled to cross.
        """
        if self._current_grant is None or self._target_manager is None:
            return

        delta = sim_time - self._current_grant.confirmed_arrival_time
        state.late_arrival_delta = delta

        if sim_time <= self._grant_deadline(self._current_grant) or state.is_in_junction:
            return

        # Only give up the slot if the release actually happened. send_cancel is
        # a no-op when there is nothing to cancel, and returning to IDLE anyway
        # let the vehicle re-request while its own tiles were still reserved
        # under its id — a request it could then never satisfy.
        if self.send_cancel(self._target_manager, reason="late_arrival"):
            state.reservation_status = ReservationStatus.IDLE
            self._sim.release_speed_control(self.vehicle_id)

    def _grant_deadline(self, grant: ReservationGrant) -> float:
        """Latest simulation time a grant may still be used at."""
        if grant.valid_until is not None:
            return grant.valid_until
        return grant.confirmed_arrival_time + self._late_arrival_threshold_s

    def _check_cleared(self, state: VehicleState) -> None:
        """
        Notify the network once the vehicle has fully exited the junction.

        The transition from an internal junction road back to a normal road is
        the simulator's own definition of "clear", so it needs no distance
        threshold and cannot fire early on a wide junction.
        """
        if state.is_in_junction:
            return          # still crossing; entry was recorded at tick start

        if not self._was_in_junction:
            return          # not yet entered — still approaching under its grant

        self._was_in_junction = False
        self._committed = False
        self._current_grant = None
        self._pending_request_id = None
        self._sim.release_speed_control(self.vehicle_id)

        if self._network is not None:
            self._target_manager = self._network.on_vehicle_cleared(self.vehicle_id)
        elif self._target_manager is not None:
            self._target_manager.on_vehicle_cleared(self.vehicle_id)
            self._target_manager = None

        state.reservation_status = ReservationStatus.IDLE

    # ------------------------------------------------------------------
    # Protocol callbacks (called by IntersectionManager responses)
    # ------------------------------------------------------------------

    def set_target_manager(self, manager: IntersectionManager) -> None:
        """
        Record which manager this agent is negotiating with.

        Called when a request is dispatched, which is the only moment the target
        is reliably known. Relying on _handle_idle to set it leaves it unset for
        a vehicle's first junction: the runner issues the request before the
        agent ticks, so a vehicle that starts within approach distance — every
        vehicle on this network, whose entry roads are shorter than the approach
        distance — leaves IDLE without _handle_idle ever running. Cancellation
        then silently does nothing, and a late vehicle holds tiles it cannot use
        until they expire.
        """
        self._target_manager = manager

    def on_grant(self, grant: ReservationGrant) -> None:
        self._current_grant = grant
        self._current_deny = None
        self._pending_request_id = grant.request_id

    def on_deny(self, deny: ReservationDeny) -> None:
        self._current_grant = None
        self._current_deny = deny
        self._pending_request_id = None
        # SpeedController will handle deceleration on next tick

    def set_cancel_observer(self, observer: Callable[[ReservationCancel], None]) -> None:
        """
        Register a callback invoked whenever this agent cancels a reservation.

        Keeps the agent free of any analytics dependency: it announces the
        cancellation, and whoever is collecting metrics decides what to do with
        it (Observer pattern, as with the rest of DataCollector's inputs).
        """
        self._cancel_observer = observer

    def on_preempted(self, state: VehicleState) -> None:
        """
        Give up a reservation that a higher-priority vehicle has taken over.

        The agent must be told: its tiles are already gone, and a vehicle still
        following a granted speed profile would drive into space now reserved
        for the vehicle that displaced it.

        A vehicle that has entered the junction is exempt, whether or not it is
        still inside one right now. Two reasons, and the second is the subtle
        one:

        - It cannot stop mid-junction, and the space it occupies had to be clear
          of the emergency vehicle's trajectory for that grant to be issued.
        - Resetting it to IDLE would strand it. Clearance is detected from the
          CLEARING state; sending the vehicle to IDLE in the window between
          leaving the junction and the next tick skips that check for good, so
          the network is never told it cleared, its route never advances, and it
          spends the rest of the run pointed at a junction it has already
          crossed — unable to request, and braking to a permanent halt at the
          next one.
        """
        if self._was_in_junction or state.is_in_junction:
            return

        # Announced, not just dropped. The observer is what reopens the
        # vehicle's negotiation clock: without it the seconds already spent
        # waiting were discarded, the re-request started a fresh wait from
        # scratch, and the displacement was never counted as a cancellation.
        # The tiles are already gone — the manager released them to make the
        # displacing grant — so there is nothing to ask it to release, only
        # something to report.
        if self._cancel_observer is not None and (
            self._current_grant is not None or self._pending_request_id
        ):
            self._cancel_observer(ReservationCancel(
                vehicle_id=self.vehicle_id,
                request_id=self._pending_request_id
                or (self._current_grant.request_id if self._current_grant else "")
                or "",
                reason="preempted",
            ))

        self._current_grant = None
        self._current_deny = None
        self._pending_request_id = None
        state.reservation_status = ReservationStatus.IDLE
        self._hold_at_stop_line(state)

    def send_cancel(self, manager: IntersectionManager, reason: str = "") -> bool:
        """
        Give up the current reservation. Returns whether there was one to give up.

        Gated on holding a grant, not on holding a request id. Tiles are keyed
        by vehicle id in the reservation table, so the release never needed the
        request id — and gating on it meant a grant carrying an empty id was
        silently never released, while the caller moved the vehicle back to IDLE
        anyway and let it re-request over slots still reserved under its own name.
        """
        if self._current_grant is None and not self._pending_request_id:
            return False

        granted_id = self._current_grant.request_id if self._current_grant else None
        cancel = ReservationCancel(
            vehicle_id=self.vehicle_id,
            request_id=self._pending_request_id or granted_id or "",
            reason=reason,
        )
        manager.handle_cancel(cancel)
        if self._cancel_observer is not None:
            self._cancel_observer(cancel)
        self._pending_request_id = None
        self._current_grant = None
        return True
