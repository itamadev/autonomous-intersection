from __future__ import annotations
import math
from src.sim_interface.i_sim_interface import ISimInterface

_DEFAULT_DECEL_RATE = 2.0   # m/s² — comfortable deceleration on denial
_MIN_SPEED = 0.0            # m/s
_DEFAULT_CRUISE_SPEED_MS = 8.0   # matches ScenarioRunner's default_speed_ms

# Metres short of the junction at which an ungranted vehicle must come to rest.
# Stopping exactly on the boundary would leave the vehicle's nose inside it.
_STOP_LINE_MARGIN_M = 3.0


class SpeedController:
    """
    Translates high-level speed intentions (a target speed, a stop line)
    into concrete simulator speed commands.

    Kept separate from VehicleAgent (Single Responsibility):
    the agent decides what speed to target; the controller executes it.

    Stateless. It used to keep the last speed commanded to each vehicle, as a
    fallback for a decelerate() that nothing outside the tests ever called — a
    map written on every command, read by no one, and growing for the whole run.
    The agent commands a target or a stop-line limit and hands control back to
    the simulator; neither needs a memory.
    """

    def __init__(
        self,
        sim: ISimInterface,
        decel_rate: float = _DEFAULT_DECEL_RATE,
        cruise_speed_ms: float = _DEFAULT_CRUISE_SPEED_MS,
    ) -> None:
        """
        Args:
            cruise_speed_ms: Fastest speed this controller will ever command.
                             The stop-line law is an upper bound on what is
                             *safe*, not a target: far from the line it works
                             out at 13.71 m/s, so commanding it told a vehicle
                             on an 8 m/s road to accelerate past the limit.
        """
        self._sim = sim
        self._decel_rate = decel_rate
        self._cruise_speed_ms = cruise_speed_ms

    def set_target_speed(self, vehicle_id: str, speed: float) -> None:
        """Command the vehicle to travel at exactly speed m/s."""
        self._sim.set_speed(vehicle_id, max(speed, _MIN_SPEED))

    def brake_for_stop_line(self, vehicle_id: str, distance_m: float) -> None:
        """
        Hold the vehicle at the fastest speed from which it can still halt
        before a stop line distance_m ahead.

        From v² = 2·a·s, a vehicle can stop within distance s from at most
        sqrt(2·a·s). Commanding that speed lets a vehicle keep approaching at
        full speed while it is far away and brings it smoothly to rest exactly
        at the line if no grant arrives — unlike a fixed deceleration ramp,
        which cannot stop a vehicle that was refused close to the junction.

        The limit is commanded directly rather than clamped to the vehicle's
        current speed. Clamping would ratchet: a vehicle that has come to rest
        would be pinned at zero for the rest of the run, because its own stopped
        speed would keep re-imposing itself as the ceiling — every queue at a red
        light would deadlock permanently. The simulator's acceleration limit
        governs how quickly the vehicle takes up the allowance.

        Bounded by the cruise speed, because this is a ceiling on what can
        safely be permitted and not a speed to aim for. Unbounded it reads
        13.71 m/s at 50 m out, and SimMock records a commanded speed as the
        observed one — so a queued vehicle then planned its next crossing at
        13.71 on a road limited to 8, timing its tiles for a crossing it is not
        allowed to make.
        """
        remaining = max(0.0, distance_m - _STOP_LINE_MARGIN_M)
        allowance = math.sqrt(2.0 * self._decel_rate * remaining)
        self.set_target_speed(vehicle_id, min(allowance, self._cruise_speed_ms))

