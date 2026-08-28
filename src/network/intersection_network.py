from __future__ import annotations
from typing import Dict, List, Optional, Union
from src.agents.intersection.intersection_manager import IntersectionManager
from src.protocol.deny_reason import DenyReason
from src.protocol.reservation_deny import ReservationDeny
from src.protocol.reservation_grant import ReservationGrant
from src.protocol.reservation_request import ReservationRequest
from src.network.topology import NetworkTopology
from src.network.router import IntersectionRouter
from src.network.vehicle_route import VehicleRoute


class IntersectionNetwork:
    """
    Registry and coordinator for all IntersectionManagers in the simulation.

    Responsibilities:
      1. Registry  — holds one IntersectionManager per physical intersection.
      2. Routing   — computes and stores per-vehicle intersection sequences.
      3. Dispatch  — routes handle_request() to the correct manager by vehicle route.
      4. Handoff   — when a vehicle clears intersection A, advances its route and
                     returns the next manager so VehicleAgent can update its target.
      5. Tick      — forwards tick(current_timestep) to all managers.

    Construction:
        Use IntersectionNetworkFactory.build() — do not instantiate directly.

    Thread safety:
        Synchronous (matches the simulator's stepped mode). No locks needed — all calls happen
        on the simulation main thread.
    """

    def __init__(
        self,
        topology: NetworkTopology,
        managers: Dict[str, IntersectionManager],
        router: IntersectionRouter,
    ) -> None:
        """
        Args:
            topology: The road network graph.
            managers: Dict mapping intersection_id → IntersectionManager.
                      Every node in topology must have a corresponding manager.
            router:   Pre-constructed IntersectionRouter for the same topology.
        """
        missing = set(topology.nodes) - set(managers)
        if missing:
            raise ValueError(
                f"No IntersectionManager provided for nodes: {missing}. "
                "Use IntersectionNetworkFactory to build a complete network."
            )
        self._topology = topology
        self._managers = managers
        self._router = router
        self._vehicle_routes: Dict[str, VehicleRoute] = {}

    # ------------------------------------------------------------------
    # Registry access
    # ------------------------------------------------------------------

    @property
    def topology(self) -> NetworkTopology:
        """The road graph this network coordinates. Read-only after construction."""
        return self._topology

    def get_manager(self, intersection_id: str) -> IntersectionManager:
        """Return the IntersectionManager for the given id. Raises KeyError if absent."""
        if intersection_id not in self._managers:
            raise KeyError(f"No IntersectionManager registered for '{intersection_id}'.")
        return self._managers[intersection_id]

    def all_managers(self) -> List[IntersectionManager]:
        """Return all registered managers (order not guaranteed)."""
        return list(self._managers.values())

    def intersection_ids(self) -> List[str]:
        """Return all registered intersection_ids."""
        return list(self._managers.keys())

    # ------------------------------------------------------------------
    # Routing
    # ------------------------------------------------------------------

    def register_vehicle_route(
        self,
        vehicle_id: str,
        origin_x: float,
        origin_y: float,
        destination_x: float,
        destination_y: float,
    ) -> VehicleRoute:
        """
        Compute and store the intersection sequence for a vehicle.

        Maps world coordinates to nearest intersection nodes via the router,
        then runs Dijkstra. Call once per vehicle when spawned or re-routed.

        Returns the VehicleRoute with the full intersection sequence.
        """
        sequence = self.route_between(
            origin_x, origin_y, destination_x, destination_y
        )
        # An empty sequence is a vehicle with nothing to do, and it has to say
        # so. Left at completed=False it could never request (no current
        # manager), never clear (on_vehicle_cleared returns early on a route
        # with no intersection) and was never despawned — the runner only
        # removes routes that report themselves complete. It was ticked, and
        # counted as active, for the rest of the run.
        route = VehicleRoute(
            vehicle_id=vehicle_id, sequence=sequence, completed=not sequence
        )

        self._vehicle_routes[vehicle_id] = route
        return route

    def route_between(
        self,
        origin_x: float,
        origin_y: float,
        destination_x: float,
        destination_y: float,
    ) -> List[str]:
        """
        Intersections a vehicle travelling between these points would pass.

        The same computation register_vehicle_route performs, without recording
        anything. Exposed so the demand actually arriving at a junction can be
        derived before a run: a controller calibrated to the network-wide spawn
        rate is timed for every vehicle in the simulation, not for the ones that
        reach it.
        """
        origin_id = self._router.nearest_intersection(origin_x, origin_y)
        dest_id = self._router.nearest_intersection(destination_x, destination_y)
        if origin_id is None or dest_id is None:
            return []
        return self._router.route(origin_id, dest_id)

    def get_route(self, vehicle_id: str) -> Optional[VehicleRoute]:
        """Return the current VehicleRoute for a vehicle, or None if unregistered."""
        return self._vehicle_routes.get(vehicle_id)

    def current_manager_for(self, vehicle_id: str) -> Optional[IntersectionManager]:
        """
        Return the IntersectionManager the vehicle should currently target.
        Returns None if the vehicle has no route or has completed its route.
        """
        route = self._vehicle_routes.get(vehicle_id)
        if route is None or route.completed:
            return None
        iid = route.current_intersection_id
        return self._managers.get(iid) if iid else None

    # ------------------------------------------------------------------
    # Request dispatch
    # ------------------------------------------------------------------

    def handle_request(
        self,
        request: ReservationRequest,
        current_time: float,
    ) -> Union[ReservationGrant, ReservationDeny]:
        """
        Dispatch a ReservationRequest to the correct IntersectionManager.

        The target manager is determined by the vehicle's current route position,
        not by any field on the request — VehicleAgent does not need to know
        which manager to call. This is the single call point for VehicleAgent.

        Returns ReservationDeny(INVALID_REQUEST) if the vehicle has no registered route.
        """
        manager = self.current_manager_for(request.vehicle_id)
        if manager is None:
            return ReservationDeny(
                vehicle_id=request.vehicle_id,
                request_id=request.request_id,
                reason=DenyReason.INVALID_REQUEST,
                earliest_retry_time=current_time + 1.0,
            )
        return manager.handle_request(request, current_time)

    # ------------------------------------------------------------------
    # Handoff protocol
    # ------------------------------------------------------------------

    def on_vehicle_cleared(self, vehicle_id: str) -> Optional[IntersectionManager]:
        """
        Call when a vehicle has fully exited its current intersection.

        Actions:
          1. Notify the current manager to release tiles.
          2. Advance the vehicle's route index.
          3. Return the next IntersectionManager (or None if route is complete).

        VehicleAgent uses the returned manager to set its _target_manager for the
        next intersection. Returning it here makes handoff a single atomic operation.
        """
        route = self._vehicle_routes.get(vehicle_id)
        if route is None or route.completed:
            return None

        current_iid = route.current_intersection_id
        if current_iid and current_iid in self._managers:
            self._managers[current_iid].on_vehicle_cleared(vehicle_id)

        route.advance()

        if route.completed:
            return None
        next_iid = route.current_intersection_id
        return self._managers.get(next_iid) if next_iid else None

    def drain_preemptions(self) -> List[str]:
        """
        Vehicles displaced at any intersection since this was last called.

        Aggregated across managers because the caller holds the agents and does
        not know, or need to know, which junction displaced whom.
        """
        displaced: List[str] = []
        for manager in self._managers.values():
            displaced.extend(manager.drain_preemptions())
        return displaced

    def reset(self) -> None:
        """
        Clear every manager's state and all vehicle routing, for a new scenario.

        Managers hold per-scenario counters and live reservations; carrying them
        between runs turns each scenario's metrics into a running total.
        """
        for manager in self._managers.values():
            manager.reset()
        self._vehicle_routes.clear()

    def deregister_vehicle(self, vehicle_id: str) -> None:
        """
        Remove all routing state for a vehicle (on despawn or scenario reset).
        Also releases any tiles still held by this vehicle in all managers.
        """
        self._vehicle_routes.pop(vehicle_id, None)
        for manager in self._managers.values():
            manager.on_vehicle_cleared(vehicle_id)

    # ------------------------------------------------------------------
    # Tick orchestration
    # ------------------------------------------------------------------

    def tick(self, current_timestep: int) -> Dict[str, int]:
        """
        Forward tick to all IntersectionManagers.

        Args:
            current_timestep: Current simulation tick index (int).
                              Matches ReservationTable.release_expired()'s parameter type.

        Returns:
            Dict mapping intersection_id → count of expired slots released.
        """
        return {
            iid: manager.tick(current_timestep)
            for iid, manager in self._managers.items()
        }

    # ------------------------------------------------------------------
    # Diagnostics
    # ------------------------------------------------------------------

    def network_denial_rate(self) -> float:
        """Aggregate denial rate across all intersections."""
        total_grants = sum(m.grant_count for m in self._managers.values())
        total_denials = sum(m.deny_count for m in self._managers.values())
        total = total_grants + total_denials
        return total_denials / total if total > 0 else 0.0

    def active_vehicle_count(self) -> int:
        """Count vehicles with a registered, non-completed route."""
        return sum(1 for r in self._vehicle_routes.values() if not r.completed)

    def __repr__(self) -> str:
        return (
            f"IntersectionNetwork("
            f"intersections={len(self._managers)}, "
            f"active_vehicles={self.active_vehicle_count()})"
        )
