from __future__ import annotations
import math
from src.sim_interface.i_sim_interface import ISimInterface

_DEFAULT_DECEL_RATE = 2.0   # m/s² — comfortable deceleration on denial
_MIN_SPEED = 0.0            # m/s

# Metres short of the junction at which an ungranted vehicle must come to rest.
# Stopping exactly on the boundary would leave the vehicle's nose inside it.
_STOP_LINE_MARGIN_M = 3.0


class SpeedController:
    """
    Translates high-level speed intentions (set_target, decelerate)
    into concrete simulator speed commands.

    Kept separate from VehicleAgent (Single Responsibility):
    the agent decides what speed to target; the controller executes it.
    """

    def __init__(self, sim: ISimInterface, decel_rate: float = _DEFAULT_DECEL_RATE) -> None:
        self._sim = sim
        self._decel_rate = decel_rate
        self._current_speeds: dict[str, float] = {}

    def set_target_speed(self, vehicle_id: str, speed: float) -> None:
        """Command the vehicle to travel at exactly speed m/s."""
        speed = max(speed, _MIN_SPEED)
        self._current_speeds[vehicle_id] = speed
        self._sim.set_speed(vehicle_id, speed)

    def decelerate(
        self,
        vehicle_id: str,
        current_speed: float | None = None,
        tick_duration: float = 0.05,
    ) -> None:
        """
        Reduce speed by decel_rate × tick_duration each call.

        Callers should pass the vehicle's observed speed. Falling back to the
        last commanded speed would read 0 for a vehicle that has been cruising
        under the simulator's own model and never been commanded, braking it to
        a standstill in a single tick instead of easing it down.
        """
        base = (
            current_speed
            if current_speed is not None
            else self._current_speeds.get(vehicle_id, 0.0)
        )
        new_speed = max(base - self._decel_rate * tick_duration, _MIN_SPEED)
        self.set_target_speed(vehicle_id, new_speed)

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
        """
        remaining = max(0.0, distance_m - _STOP_LINE_MARGIN_M)
        self.set_target_speed(vehicle_id, math.sqrt(2.0 * self._decel_rate * remaining))

    def stop(self, vehicle_id: str) -> None:
        self.set_target_speed(vehicle_id, _MIN_SPEED)

    def current_speed(self, vehicle_id: str) -> float:
        return self._current_speeds.get(vehicle_id, 0.0)
