"""World-model strategy backed by live SUMO geometry."""
from __future__ import annotations

from typing import List, Optional

from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
from src.analytics.simulation_driver import ISimulationDriver
from src.network.intersection_network import IntersectionNetwork
from src.network.vehicle_route import VehicleRoute
from src.sim_interface.i_sim_interface import ISimInterface
from src.state.tile_grid import TileGrid
from src.state.tile_time_pair import TileTimePair
from src.state.reservation_status import ReservationStatus
from src.state.vehicle_dimensions import (
    DEFAULT_VEHICLE_LENGTH_M,
    DEFAULT_VEHICLE_WIDTH_M,
)
from src.state.vehicle_state import VehicleState


class SumoDriver(ISimulationDriver):
    """
    Drives a scenario against live SUMO geometry.

    Every answer comes from the simulator: approach distance is measured along
    the road, the crossing path is the real turning curve through the junction,
    and junction entry and exit are the simulator's own transitions on and off
    its internal roads. Nothing here is estimated.
    """

    def __init__(
        self,
        sim: ISimInterface,
        network: IntersectionNetwork,
        tile_grid: TileGrid,
        planner: TrajectoryPlanner,
    ) -> None:
        self._sim = sim
        self._network = network
        self._grid = tile_grid
        self._planner = planner

    @property
    def planner(self) -> TrajectoryPlanner:
        return self._planner

    def distance_to_intersection(
        self, vehicle_id: str, state: VehicleState, intersection_id: str
    ) -> Optional[float]:
        ahead = self._sim.next_junction(vehicle_id)
        if ahead is None:
            return None
        junction_id, distance_m = ahead
        # A vehicle whose route says INT_02 but which is physically approaching
        # INT_01 must not reserve tiles at INT_02.
        if junction_id != intersection_id:
            return None
        return distance_m

    def build_trajectory(
        self,
        vehicle_id: str,
        state: VehicleState,
        intersection_id: str,
        sim_time: float,
        distance_m: float,
        speed: float,
    ) -> List[TileTimePair]:
        path = self._sim.junction_path(vehicle_id)
        if not path:
            return []

        node = self._network.topology.nodes.get(intersection_id)
        if node is None:
            return []

        return self._planner.plan_from_path(
            path=path,
            centre_x=node.world_x,
            centre_y=node.world_y,
            arrival_time=self.arrival_time(state, sim_time, distance_m, speed),
            speed=speed,
            vehicle_length=DEFAULT_VEHICLE_LENGTH_M,
            vehicle_width=DEFAULT_VEHICLE_WIDTH_M,
        )

    def arrival_time(
        self, state: VehicleState, sim_time: float, distance_m: float, speed: float
    ) -> float:
        return sim_time + self._planner.time_to_cover(
            distance_m=distance_m,
            current_speed=state.speed,
            cruise_speed=speed,
        )

    def after_agent_tick(
        self, vehicle_id: str, state: VehicleState, intersection_id: Optional[str]
    ) -> None:
        """
        Hand a granted vehicle over to its clearance watch once SUMO reports it
        inside the junction. The vehicle's real position drives the transition,
        so a vehicle that is granted but still approaching stays GRANTED and
        keeps following its speed profile.
        """
        if (
            state.reservation_status == ReservationStatus.GRANTED
            and state.is_in_junction
        ):
            state.reservation_status = ReservationStatus.CLEARING

    def after_clearance(
        self, vehicle_id: str, state: VehicleState, route: VehicleRoute
    ) -> None:
        """Nothing to do — SUMO already moved the vehicle onto the next road."""

    def vanished_vehicle_ids(self) -> List[str]:
        """
        Vehicles gone from the run: those SUMO removed, and those it never
        placed. Both need deregistering, and no clearance event will arrive for
        either — a vehicle abandoned at the departure lane would otherwise stay
        in every registry until the scenario ended.
        """
        return [
            *self._sim.arrived_vehicle_ids(),
            *self._sim.abandoned_vehicle_ids(),
        ]
