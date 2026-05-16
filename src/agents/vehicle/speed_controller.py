from __future__ import annotations
from ...carla_interface.i_carla_interface import ICarlaInterface

_DEFAULT_DECEL_RATE = 2.0   # m/s² — comfortable deceleration on denial
_MIN_SPEED = 0.0            # m/s


class SpeedController:
    """
    Translates high-level speed intentions (set_target, decelerate)
    into concrete CARLA speed commands.

    Kept separate from VehicleAgent (Single Responsibility):
    the agent decides what speed to target; the controller executes it.
    """

    def __init__(self, carla: ICarlaInterface, decel_rate: float = _DEFAULT_DECEL_RATE) -> None:
        self._carla = carla
        self._decel_rate = decel_rate
        self._current_speeds: dict[str, float] = {}

    def set_target_speed(self, vehicle_id: str, speed: float) -> None:
        """Command the vehicle to travel at exactly speed m/s."""
        speed = max(speed, _MIN_SPEED)
        self._current_speeds[vehicle_id] = speed
        self._carla.set_speed(vehicle_id, speed)

    def decelerate(self, vehicle_id: str, tick_duration: float = 0.05) -> None:
        """Reduce speed by decel_rate × tick_duration each call."""
        current = self._current_speeds.get(vehicle_id, 0.0)
        new_speed = max(current - self._decel_rate * tick_duration, _MIN_SPEED)
        self.set_target_speed(vehicle_id, new_speed)

    def stop(self, vehicle_id: str) -> None:
        self.set_target_speed(vehicle_id, _MIN_SPEED)

    def current_speed(self, vehicle_id: str) -> float:
        return self._current_speeds.get(vehicle_id, 0.0)
