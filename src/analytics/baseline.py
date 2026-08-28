from __future__ import annotations
from typing import TYPE_CHECKING, Optional, Union
from src.protocol.deny_reason import DenyReason
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import (
    ReservationGrant,
    flat_speed_profile,
)
from src.protocol.reservation_request import ReservationRequest

if TYPE_CHECKING:  # pragma: no cover - import only for the annotation
    from src.network.intersection_network import IntersectionNetwork


class WebsterBaseline:
    """
    Fixed-signal traffic controller using Webster's cycle formula.

    Models a 4-phase traffic light at each intersection. All intersections
    share the same cycle timing (single intersection is the representative
    unit for a ring topology).

    Webster's formula:
        C = (1.5 * L + 5) / (1 - Y)
        L = lost_time_per_phase * num_phases  (seconds total lost time)
        Y = sum over phases of (phase demand / saturation flow)

    During the tick loop, requests are evaluated against the current signal
    phase. Green → ReservationGrant with zero wait. Red → ReservationDeny
    with earliest_retry_time = end of red phase. This produces genuine wait
    time data in DataCollector comparable to AIM results.

    Usage:
        baseline = WebsterBaseline(spawn_rate=500/3600)
        runner.run_scenario(TrafficDensity.MODERATE, "Webster",
                            request_handler=baseline.handle_request)
    """

    _NUM_PHASES = 4
    _LOST_TIME_PER_PHASE = 2.0     # seconds (amber + all-red)
    _SATURATION_FLOW_VPH = 1800.0  # vehicles/hour per lane (HCM standard)

    def __init__(
        self,
        spawn_rate: float,
        network: Optional["IntersectionNetwork"] = None,
    ) -> None:
        """
        Args:
            spawn_rate: Vehicles per second reaching *one junction*.
                        Used to compute Y (critical flow ratio).
            network:    Reservation network to hold the space a green grants.

        A signal decides *when* a vehicle may go; something else has to stop two
        of them occupying the same space at once. In SUMO that is the
        simulator's own right-of-way, re-enabled for baseline runs. SimMock has
        no such model — set_simulator_right_of_way only stores a flag — so
        without a network a mock green phase discharged an unbounded number of
        vehicles through one junction simultaneously, while the AIM arm of the
        same comparison was serialised by the reservation table. The two arms
        were not measuring the same junction.

        Pass the network wherever the simulator does not arbitrate. The table
        then provides only physical exclusion: the signal has already decided,
        and a vehicle refused here is refused for want of space, not of green.
        """
        if spawn_rate < 0:
            raise ValueError(f"spawn_rate cannot be negative, got {spawn_rate}.")
        self._network = network

        vehicles_per_hour = spawn_rate * 3600.0
        L = self._LOST_TIME_PER_PHASE * self._NUM_PHASES

        # Y is the *sum* of the critical flow ratios, one per phase — Webster's
        # measure of how much of the junction's capacity the demand asks for.
        # Demand is split evenly across the four phases, so each contributes
        # (q/4)/s and the four together come to q/s.
        #
        # Taking a single phase's ratio, as this once did, makes Y four times
        # too small and the cycle barely respond to demand: 17.5 s at 200 veh/hr
        # against 20.4 s at 1200, where Webster gives 19.1 s and 51.0 s. It
        # timed the signal as though the junction were four times its real
        # capacity, which flattered the baseline this study is measured against.
        critical_flow_per_phase = vehicles_per_hour / self._NUM_PHASES
        Y = self._NUM_PHASES * (critical_flow_per_phase / self._SATURATION_FLOW_VPH)
        Y = min(Y, 0.95)  # cap to avoid division by zero at extreme saturation

        self._cycle_length: float = (1.5 * L + 5.0) / (1.0 - Y)
        self._green_duration: float = self._cycle_length / self._NUM_PHASES

    def handle_request(
        self,
        request: ReservationRequest,
        current_time: float,
    ) -> Union[ReservationGrant, ReservationDeny]:
        """
        Simulate a fixed-signal response.

        Phase assignment is geometric: the vehicle's direction of travel picks
        the phase, so all four phases serve one compass direction each and the
        whole queue on an arm discharges together, as at a real signal.

        Current phase is derived from (current_time mod cycle_length).

        The signal is read at the time the vehicle will *reach* the line, not
        at the time it asks. A driver 50 m back who sees green does not get to
        cross on it; what matters is the aspect when they arrive. Judging the
        request instead meant a vehicle granted at the start of its green
        arrived after that green had ended, missed its slot, cancelled and
        waited another full cycle. Queues then grew for the whole run instead of
        discharging — mean delay doubled every time the run was doubled, at a
        demand Webster's own formula puts comfortably under capacity.

        Green on arrival → ReservationGrant at requested speed, valid until
        that green ends.
        Red on arrival   → ReservationDeny, timed so the retry arrives in green.
        """
        vehicle_phase = self.phase_for_bearing(request.approach_bearing)
        arrival = max(request.arrival_time, current_time)

        if self._phase_at(arrival) == vehicle_phase:
            if self._network is not None:
                return self._reserve_through_network(request, arrival, current_time)
            speed_profile = flat_speed_profile(
                request.speed, request.trajectory, request.arrival_timestep
            )
            return ReservationGrant(
                vehicle_id=request.vehicle_id,
                request_id=request.request_id,
                # The vehicle may go as soon as it reaches the line. That is
                # what every consumer takes this field to mean: the drivers
                # hold a granted vehicle back until it arrives, and the speed
                # profile is indexed from it. Setting it to the end of green
                # instead — which is how long the permission *lasts* — made the
                # mock driver park each granted vehicle outside the junction
                # until its own green had expired.
                confirmed_arrival_time=arrival,
                # How long the permission lasts. A signal does not withdraw
                # right of way from a driver held up in the queue ahead: the
                # queue discharges together, and anyone still short of the line
                # when the light changes waits for the next cycle. Without this
                # every delayed vehicle cancelled and re-requested, and those
                # cancellations were what kept the queue from ever clearing.
                valid_until=self._green_ends_after(arrival, vehicle_phase),
                speed_profile=speed_profile,
                reserved_tiles=request.trajectory,
                intersection_id="SIGNAL",
            )

        # Hold the vehicle until arriving would land inside its green. The
        # delay is applied to the retry rather than to the arrival, because the
        # vehicle re-plans its own arrival when it asks again.
        wait = self._time_until_green(arrival, vehicle_phase)
        retry_time = current_time + max(wait, 0.1)

        return ReservationDeny(
            vehicle_id=request.vehicle_id,
            request_id=request.request_id,
            reason=DenyReason.CONFLICT,
            earliest_retry_time=retry_time,
            intersection_id="SIGNAL",
        )

    def _reserve_through_network(
        self,
        request: ReservationRequest,
        arrival: float,
        current_time: float,
    ) -> Union[ReservationGrant, ReservationDeny]:
        """
        Take the space this green permits, or refuse for want of it.

        The signal has already said yes; this only asks whether the space is
        free. A grant is re-stamped with the signal's own arrival and green
        deadline so the vehicle is driven by the light rather than by the
        reservation policy that happened to hold the table.
        """
        result = self._network.handle_request(request, current_time)
        if isinstance(result, ReservationDeny):
            result.intersection_id = "SIGNAL"
            return result

        result.confirmed_arrival_time = arrival
        result.valid_until = self._green_ends_after(
            arrival, self.phase_for_bearing(request.approach_bearing)
        )
        result.intersection_id = "SIGNAL"
        return result

    def _phase_at(self, sim_time: float) -> int:
        """Which phase is green at this moment."""
        phase_time = sim_time % self._cycle_length
        return int(phase_time / self._green_duration) % self._NUM_PHASES

    def _green_ends_after(self, sim_time: float, phase: int) -> float:
        """Absolute time at which the green covering sim_time ends."""
        cycle_start = sim_time - (sim_time % self._cycle_length)
        return cycle_start + (phase + 1) * self._green_duration

    def _time_until_green(self, from_time: float, phase: int) -> float:
        """Seconds from from_time until `phase` next turns green."""
        phase_time = from_time % self._cycle_length
        green_starts_at = phase * self._green_duration
        wait = green_starts_at - phase_time
        return wait if wait >= 0 else wait + self._cycle_length

    def phase_for_bearing(self, bearing_degrees: float) -> int:
        """
        Index of the signal phase that greens a vehicle travelling on this
        bearing (degrees, 0 = North, increasing clockwise).

        The compass is split into four quadrants — northbound, eastbound,
        southbound, westbound — one per phase. This is split phasing: each arm
        of a junction is served alone, so no two conflicting movements are ever
        green together.

        Geometry, rather than an identifier hash, is what makes this correct.
        Hashing an approach id distributes arms over phases at random: crossing
        arms land in the same phase and are greened simultaneously, while other
        phases green nothing and discharge no traffic at all. A signal has to
        partition a junction's arms, and only the arms' directions determine
        that partition.

        Keying on direction rather than on road identity also means the same
        movement is green at every junction at once — a coordinated green wave,
        which is how a real arterial is timed.
        """
        quadrant = ((bearing_degrees + 45.0) % 360.0) / 90.0
        return int(quadrant) % self._NUM_PHASES

    @property
    def cycle_length(self) -> float:
        """Webster-optimal cycle length in seconds."""
        return self._cycle_length

    @property
    def green_duration(self) -> float:
        """Green phase duration per phase in seconds."""
        return self._green_duration
