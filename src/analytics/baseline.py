from __future__ import annotations
from typing import Union
from src.protocol.deny_reason import DenyReason
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import ReservationGrant
from src.protocol.reservation_request import ReservationRequest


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

    def __init__(self, spawn_rate: float) -> None:
        """
        Args:
            spawn_rate: Vehicles per second for this density level.
                        Used to compute Y (critical flow ratio).
        """
        if spawn_rate < 0:
            raise ValueError(f"spawn_rate cannot be negative, got {spawn_rate}.")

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

        Green → ReservationGrant at requested speed.
        Red  → ReservationDeny with retry_time = end of current red phase.
        """
        phase_time = current_time % self._cycle_length
        phase_index = int(phase_time / self._green_duration) % self._NUM_PHASES

        vehicle_phase = self.phase_for_bearing(request.approach_bearing)
        is_green = (phase_index == vehicle_phase)

        if is_green:
            speed_profile = [request.speed] * max(1, len(request.trajectory))
            return ReservationGrant(
                vehicle_id=request.vehicle_id,
                request_id=request.request_id,
                confirmed_arrival_time=request.arrival_time,
                speed_profile=speed_profile,
                reserved_tiles=request.trajectory,
                intersection_id="SIGNAL",
            )

        # Compute time until this vehicle's green phase
        phases_until_green = (vehicle_phase - phase_index) % self._NUM_PHASES
        time_in_phase = phase_time - phase_index * self._green_duration
        time_until_green = (
            (self._green_duration - time_in_phase)
            + (phases_until_green - 1) * self._green_duration
        )
        retry_time = current_time + max(time_until_green, 0.1)

        return ReservationDeny(
            vehicle_id=request.vehicle_id,
            request_id=request.request_id,
            reason=DenyReason.CONFLICT,
            earliest_retry_time=retry_time,
            intersection_id="SIGNAL",
        )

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
