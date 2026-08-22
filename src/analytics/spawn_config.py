"""One spawn/destination pair for the ring topology."""
from __future__ import annotations

from dataclasses import dataclass

from src.protocol.vehicle_priority import VehiclePriority


@dataclass(frozen=True)
class SpawnConfig:
    """
    One logical spawn/destination pair for the ring topology.

    spawn_x/y: world coordinates used for register_vehicle_route().
    dest_x/y:  world coordinates for the route destination.
    spawn_point_index: passed to ISimInterface.spawn_vehicle(). SumoAdapter maps
                       it to the "approach_<index>" route in routes.rou.xml;
                       SimMock uses it to place the vehicle at x = index * 10.
    blueprint_id: vehicle type identifier — a vType id in routes.rou.xml.
    """
    spawn_x: float
    spawn_y: float
    dest_x: float
    dest_y: float
    spawn_point_index: int
    blueprint_id: str = "aim_vehicle"
    priority: VehiclePriority = VehiclePriority.NORMAL
