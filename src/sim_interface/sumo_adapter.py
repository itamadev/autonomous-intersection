from __future__ import annotations

import os
import shutil
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

from src.config.required_file import (
    NET_FILE_REMEDY,
    SUMO_CONFIG_REMEDY,
    require_file,
)
from src.sim_interface.i_sim_interface import ISimInterface
from src.state.vehicle_state import VehicleState

try:
    import traci
    import sumolib
    from traci import constants as tc
    SUMO_AVAILABLE = True
except ImportError:                                   # pragma: no cover
    SUMO_AVAILABLE = False


# Speed-mode bitmasks.
#
# SUMO's default is 31 = every check on. Bit 3 (value 8) is "respect right of
# way at intersections". Clearing it leaves 23, which keeps safe car-following
# (bit 0), acceleration (bit 1) and deceleration (bit 2) limits intact, so
# vehicles still behave physically — only junction arbitration is handed over.
_SPEED_MODE_ALL_CHECKS = 31
_SPEED_MODE_NO_RIGHT_OF_WAY = 23

# A node is a managed intersection if at least this many roads feed into it.
# The ring's four junctions have 4 incoming edges; the outer spawn stubs have 1.
_MIN_INCOMING_FOR_JUNCTION = 3

_SUBSCRIBED_VARS = (
    tc.VAR_POSITION,
    tc.VAR_SPEED,
    tc.VAR_ANGLE,
    tc.VAR_ROAD_ID,
    tc.VAR_LANE_ID,
    tc.VAR_LANEPOSITION,
) if SUMO_AVAILABLE else ()


# Steps a vehicle may sit unplaced before the adapter gives up on it. SUMO
# defers insertion while the departure lane is occupied, which at 20 Hz is a
# matter of a few steps in normal traffic; ten seconds means it is not coming.
INSERTION_TIMEOUT_STEPS = 200


class SumoAdapter(ISimInterface):
    """
    Concrete ISimInterface backed by a live SUMO process over TraCI.

    Responsibilities are deliberately narrow (Single Responsibility): translate
    interface calls into TraCI calls and SUMO geometry into plain world
    coordinates. It holds no protocol, scheduling or agent state.

    Performance note: naively querying position/speed/road per vehicle per tick
    costs one TraCI round-trip each, which dominates runtime at high density.
    Instead every vehicle is *subscribed* on insertion and the whole world is
    read back in a single call per tick (see _refresh_subscriptions), which is
    what makes a 5-minute scenario complete in seconds.

    Usage:
        adapter = SumoAdapter()
        adapter.connect(config_path="sumo/simulation.sumocfg")
    """

    def __init__(
        self,
        net_file: str = "sumo/network.net.xml",
        route_count: int = 8,
        route_prefix: str = "approach_",
        vehicle_type: str = "aim_vehicle",
    ) -> None:
        if not SUMO_AVAILABLE:
            raise RuntimeError(
                "SUMO Python packages not found. "
                "Install them with: pip install eclipse-sumo traci sumolib"
            )
        self._net_file = net_file
        self._route_count = route_count
        self._route_prefix = route_prefix
        self._vehicle_type = vehicle_type

        self._net: Optional[Any] = None
        self._connected = False
        self._spawn_counter = 0

        # Per-vehicle caches, all cleared on despawn.
        self._routes: Dict[str, Tuple[str, ...]] = {}
        # How far along its route each vehicle has been seen, so an edge visited
        # twice resolves to the leg it is actually on.
        self._route_position: Dict[str, int] = {}
        self._subscriptions: Dict[str, Dict[int, Any]] = {}
        self._pending_insertion: set[str] = set()
        # Step each pending vehicle was added on, so one SUMO never manages to
        # insert can be given up on rather than held for the whole scenario.
        self._pending_since: Dict[str, int] = {}
        # Every vehicle this adapter has added and not yet removed. Neither of
        # the two sets above answers "does SUMO still know about this vehicle":
        # a vehicle enrolled on this step has already left _pending_insertion
        # and does not reach _subscriptions until the next refresh.
        self._known: set[str] = set()
        self._speed_mode: int = _SPEED_MODE_NO_RIGHT_OF_WAY
        self._junction_ids: set[str] = set()
        self._step: int = 0

    # ------------------------------------------------------------------
    # Connection
    # ------------------------------------------------------------------

    def connect(self, **kwargs: Any) -> None:
        """
        Start a SUMO process and attach TraCI to it.

        Keyword args:
            config_path: Path to the .sumocfg (default "sumo/simulation.sumocfg").
            gui:         Launch sumo-gui instead of headless sumo (default False).
            step_length: Seconds per simulation step (default 0.05 = 20 ticks/s).
            seed:        SUMO RNG seed, for reproducible runs (default 42).
        """
        config_path = kwargs.get("config_path", "sumo/simulation.sumocfg")
        gui = bool(kwargs.get("gui", False))
        step_length = float(kwargs.get("step_length", 0.05))
        seed = int(kwargs.get("seed", 42))

        require_file(config_path, "SUMO configuration", SUMO_CONFIG_REMEDY)
        binary = self._find_sumo_binary("sumo-gui" if gui else "sumo")
        self._net = sumolib.net.readNet(
            require_file(self._net_file, "SUMO network", NET_FILE_REMEDY),
            withInternal=True,
        )
        self._junction_ids = {
            node.getID()
            for node in self._net.getNodes()
            if len(node.getIncoming()) >= _MIN_INCOMING_FOR_JUNCTION
        }

        traci.start([
            binary,
            "-c", config_path,
            "--step-length", str(step_length),
            "--seed", str(seed),
        ])
        self._connected = True

    def disconnect(self) -> None:
        """
        Close the TraCI connection and drop every per-vehicle cache.

        Tolerates a connection that has already gone away. disconnect() is
        called from cleanup paths — main.py runs it in a finally block — and a
        SUMO process that crashed mid-run leaves the socket dead. Raising here
        would replace the real failure with a confusing one from the cleanup.
        """
        if self._connected:
            try:
                traci.close()
            except Exception:                      # noqa: BLE001 - cleanup path
                pass
            self._connected = False
        self._routes.clear()
        self._route_position.clear()
        self._subscriptions.clear()
        self._pending_insertion.clear()
        self._pending_since.clear()
        self._known.clear()

    @staticmethod
    def _find_sumo_binary(name: str) -> str:
        """
        Locate a SUMO executable.

        Checks, in order: SUMO_HOME (the conventional install), PATH, and
        finally the directory holding the running interpreter — which is where
        the binary lands when SUMO is installed as the `eclipse-sumo` wheel
        into a virtualenv, the setup this project uses.
        """
        if "SUMO_HOME" in os.environ:
            candidate = os.path.join(os.environ["SUMO_HOME"], "bin", name)
            if os.path.exists(candidate):
                return candidate

        found = shutil.which(name)
        if found:
            return found

        candidate = os.path.join(os.path.dirname(sys.executable), name)
        if os.path.exists(candidate):
            return candidate

        raise RuntimeError(
            f"Could not locate the '{name}' executable. Install SUMO with "
            "`pip install eclipse-sumo`, or set SUMO_HOME."
        )

    # ------------------------------------------------------------------
    # Vehicle management
    # ------------------------------------------------------------------

    def spawn_vehicle(self, blueprint_id: str, spawn_point_index: int) -> str:
        """
        Insert a vehicle on the approach route matching spawn_point_index.

        Route ids are positional ("approach_0".."approach_7") and line up with
        VehicleSpawner.DEFAULT_SPAWN_CONFIGS, so a given index enters from the
        same direction in SUMO as it does under SimMock.

        SUMO may defer insertion when the lane is occupied. The vehicle id is
        returned regardless; it simply will not appear in get_all_vehicle_states()
        until SUMO actually places it on the network.
        """
        vehicle_id = f"veh_{self._spawn_counter}"
        self._spawn_counter += 1
        route_id = f"{self._route_prefix}{spawn_point_index % self._route_count}"

        # Wrapped like every other TraCI call in this class. A duplicate id
        # after a scenario reset, a route missing from routes.rou.xml, or a
        # vType the file does not declare all raise here — and unwrapped, one of
        # them took down a whole 24-run sweep, discarding every scenario already
        # completed because the results are written after the run block.
        try:
            traci.vehicle.add(
                vehID=vehicle_id,
                routeID=route_id,
                typeID=blueprint_id or self._vehicle_type,
                depart="now",
                departSpeed="max",
            )
            self._routes[vehicle_id] = tuple(traci.vehicle.getRoute(vehicle_id))
        except traci.TraCIException as exc:
            raise RuntimeError(
                f"SUMO refused to add vehicle '{vehicle_id}' on route "
                f"'{route_id}' as type '{blueprint_id or self._vehicle_type}': "
                f"{exc}"
            ) from exc

        # A vehicle added mid-step is not on the network until SUMO manages to
        # insert it, which can take several steps if its lane is occupied. Until
        # then it cannot be subscribed to or commanded, so both are deferred to
        # the step SUMO reports it as departed.
        self._note_pending(vehicle_id)
        return vehicle_id

    def _note_pending(self, vehicle_id: str) -> None:
        """Record a vehicle as added but not yet on the network."""
        self._pending_insertion.add(vehicle_id)
        self._pending_since[vehicle_id] = self._step
        self._known.add(vehicle_id)

    def destroy_vehicle(self, vehicle_id: str) -> None:
        """
        Remove a vehicle and tear down everything attached to it.

        The subscription must be cancelled explicitly. It outlives the vehicle
        otherwise, and SUMO then reports one error per subscribed variable on
        every remaining step of the run.

        Membership is decided by _known rather than by the subscription
        snapshot. A vehicle exists inside SUMO from the moment it is added, and
        two states fall outside that snapshot: one still awaiting insertion, and
        one enrolled on this very step, whose data does not arrive until the
        next refresh. Skipping either leaves it running in SUMO with no agent
        and the previous run's speed mode, driving through the scenario that
        follows as traffic nobody asked for.
        """
        known = vehicle_id in self._known
        was_subscribed = vehicle_id not in self._pending_insertion
        self._routes.pop(vehicle_id, None)
        self._route_position.pop(vehicle_id, None)
        self._subscriptions.pop(vehicle_id, None)
        self._pending_insertion.discard(vehicle_id)
        self._known.discard(vehicle_id)
        if not known:
            # Never added, or SUMO already removed it on arrival. Asking TraCI
            # to act on it again is an error, not a no-op.
            return

        # Unsubscribing and removing are attempted independently. A vehicle
        # awaiting insertion has no subscription yet, and TraCI raises rather
        # than ignoring the cancellation - sharing one try block let that error
        # skip the removal, which is the leak this method exists to prevent.
        if was_subscribed:
            try:
                traci.vehicle.unsubscribe(vehicle_id)
            except traci.TraCIException:
                pass
        try:
            traci.vehicle.remove(vehicle_id)
        except traci.TraCIException:
            # Arrived during this step - SUMO has already cleaned it up.
            pass

    def set_speed(self, vehicle_id: str, speed: float) -> None:
        try:
            traci.vehicle.setSpeed(vehicle_id, max(0.0, speed))
        except traci.TraCIException:
            pass

    def set_simulator_right_of_way(self, enabled: bool) -> None:
        """
        Choose whether SUMO enforces its own right-of-way rules.

        Applied to vehicles already on the network as well as to those enrolled
        later. Storing the mode alone would make the call silently ineffective
        for everyone currently driving, so a mid-run switch - the baseline
        handing control back to SUMO's signals, say - would take effect only for
        traffic spawned afterwards.
        """
        self._speed_mode = (
            _SPEED_MODE_ALL_CHECKS if enabled else _SPEED_MODE_NO_RIGHT_OF_WAY
        )
        if not self._connected:
            return
        for vehicle_id in self._subscriptions:
            try:
                traci.vehicle.setSpeedMode(vehicle_id, self._speed_mode)
            except traci.TraCIException:
                # Left the network between the last refresh and now.
                pass

    def release_speed_control(self, vehicle_id: str) -> None:
        """Speed of -1 hands the vehicle back to SUMO's car-following model."""
        try:
            traci.vehicle.setSpeed(vehicle_id, -1)
        except traci.TraCIException:
            pass

    # ------------------------------------------------------------------
    # State queries
    # ------------------------------------------------------------------

    def get_vehicle_state(self, vehicle_id: str) -> VehicleState:
        data = self._subscriptions.get(vehicle_id)
        if data is None:
            raise KeyError(f"No state available for vehicle '{vehicle_id}'.")
        return self._to_vehicle_state(vehicle_id, data)

    def get_all_vehicle_states(self) -> List[VehicleState]:
        self._refresh_subscriptions()
        return [
            self._to_vehicle_state(vid, data)
            for vid, data in self._subscriptions.items()
        ]

    def get_simulation_time(self) -> float:
        return traci.simulation.getTime()

    def collision_count(self) -> int:
        return traci.simulation.getCollidingVehiclesNumber()

    def _refresh_subscriptions(self) -> None:
        """
        Pull every subscribed vehicle's variables in a single TraCI call, after
        enrolling any vehicle SUMO inserted on this step.
        """
        self._enrol_departed_vehicles()
        self._known.difference_update(traci.simulation.getArrivedIDList())
        self._subscriptions = traci.vehicle.getAllSubscriptionResults()

    def _enrol_departed_vehicles(self) -> None:
        """
        Subscribe and configure vehicles that entered the network this step.

        getDepartedIDList() is a per-step list and is consumed exactly once per
        tick, here. A vehicle's subscription data first arrives on the following
        step, which the caller already tolerates: an agent whose vehicle is not
        yet in the cache is simply skipped.
        """
        if not self._pending_insertion:
            return
        for vehicle_id in traci.simulation.getDepartedIDList():
            if vehicle_id not in self._pending_insertion:
                continue
            traci.vehicle.subscribe(vehicle_id, list(_SUBSCRIBED_VARS))
            traci.vehicle.setSpeedMode(vehicle_id, self._speed_mode)
            self._pending_insertion.discard(vehicle_id)
            self._pending_since.pop(vehicle_id, None)

    def abandoned_vehicle_ids(self) -> List[str]:
        """
        Vehicles added long enough ago that SUMO is not going to insert them.

        SUMO defers insertion while the departure lane is occupied, which is
        routine at saturated demand and occasionally permanent. Such a vehicle
        never reaches the state cache, never completes a route and never appears
        among the arrived, so nothing else names it: it stayed in this adapter's
        registries — and in the agent registry and route table with them — for
        the rest of the scenario, inflating the active vehicle count.

        Reported once, and forgotten here as it is reported.
        """
        cutoff = self._step - INSERTION_TIMEOUT_STEPS
        abandoned = sorted(
            vehicle_id for vehicle_id, step in self._pending_since.items()
            if step < cutoff
        )
        for vehicle_id in abandoned:
            self._pending_insertion.discard(vehicle_id)
            self._pending_since.pop(vehicle_id, None)
            self._known.discard(vehicle_id)
        return abandoned

    @staticmethod
    def _to_vehicle_state(vehicle_id: str, data: Dict[int, Any]) -> VehicleState:
        x, y = data[tc.VAR_POSITION]
        return VehicleState(
            vehicle_id=vehicle_id,
            x=x,
            y=y,
            z=0.0,
            speed=data[tc.VAR_SPEED],
            heading=data[tc.VAR_ANGLE],
            road_id=data[tc.VAR_ROAD_ID],
        )

    def arrived_vehicle_ids(self) -> List[str]:
        """
        Vehicle ids that reached their destination during the last step.

        SUMO removes such vehicles itself, so the caller must deregister them
        rather than waiting for a clearance that will never arrive.
        """
        return list(traci.simulation.getArrivedIDList())

    # ------------------------------------------------------------------
    # Road-network queries
    # ------------------------------------------------------------------

    def next_junction(self, vehicle_id: str) -> Optional[Tuple[str, float]]:
        """
        Distance along the current road to the junction at its far end.

        Returns None when the vehicle is already inside a junction, or when the
        road it is on leads to an unmanaged stub rather than an intersection.
        """
        data = self._subscriptions.get(vehicle_id)
        if data is None or self._net is None:
            return None

        road_id = data[tc.VAR_ROAD_ID]
        if road_id.startswith(":"):
            return None                       # already traversing a junction

        try:
            edge = self._net.getEdge(road_id)
        except KeyError:
            return None

        junction_id = edge.getToNode().getID()
        if junction_id not in self._junction_ids:
            return None

        remaining = edge.getLength() - data[tc.VAR_LANEPOSITION]
        return junction_id, max(0.0, remaining)

    def junction_path(self, vehicle_id: str) -> Sequence[Tuple[float, float]]:
        """
        The polyline the vehicle will follow across the junction ahead.

        Resolved from the connection between the vehicle's current lane and the
        next edge on its route; SUMO models that connection as an "internal"
        lane whose shape is the real turning path, so a left turn returns a
        curve rather than a straight line.
        """
        data = self._subscriptions.get(vehicle_id)
        if data is None or self._net is None:
            return ()

        lane_id = data[tc.VAR_LANE_ID]
        if lane_id.startswith(":"):
            return ()

        next_edge_id = self._next_edge_on_route(vehicle_id, data[tc.VAR_ROAD_ID])
        if next_edge_id is None:
            return ()

        try:
            lane = self._net.getLane(lane_id)
        except KeyError:
            return ()

        for connection in lane.getOutgoing():
            if connection.getTo().getID() != next_edge_id:
                continue
            via_id = connection.getViaLaneID()
            if not via_id:
                continue
            try:
                return tuple(self._net.getLane(via_id).getShape())
            except KeyError:
                return ()
        return ()

    def _next_edge_on_route(
        self, vehicle_id: str, current_edge_id: str
    ) -> Optional[str]:
        """
        Edge that follows current_edge_id on the vehicle's cached route.

        Searched forward from where the vehicle was last seen, not from the
        start. route.index() returns the *first* occurrence, so on a route that
        revisits an edge — a loop around the ring, a U-turn, a SUMO re-route —
        it named the successor of the earliest traversal. junction_path then
        returned the turning curve for a different crossing and the driver
        reserved tiles for a crossing the vehicle was not making: through
        unreserved space, while blocking space it never enters.
        """
        route = self._routes.get(vehicle_id)
        if not route:
            return None

        start = self._route_position.get(vehicle_id, 0)
        for index in range(start, len(route)):
            if route[index] == current_edge_id:
                self._route_position[vehicle_id] = index
                return route[index + 1] if index + 1 < len(route) else None

        # Behind the last known position: an edge already passed, or one that is
        # not on the route at all. Fall back to a full scan so a re-route or a
        # stale position cannot make the lookup fail outright.
        try:
            index = route.index(current_edge_id)
        except ValueError:
            return None
        self._route_position[vehicle_id] = index
        return route[index + 1] if index + 1 < len(route) else None

    # ------------------------------------------------------------------
    # Simulation stepping
    # ------------------------------------------------------------------

    def tick(self) -> None:
        self._step += 1
        traci.simulationStep()
