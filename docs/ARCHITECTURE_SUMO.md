# Architecture Document — Autonomous Intersection Manager (SUMO + TraCI)
**Course 20973 — Workshop in Autonomous Systems Simulation**
**Author: Michal Brasal | Platform: SUMO + TraCI**

---

## Table of Contents

1. [System Overview](#1-system-overview)
2. [Architecture Layers](#2-architecture-layers)
3. [Component Reference](#3-component-reference)
4. [Reservation Protocol Flow](#4-reservation-protocol-flow)
5. [SUMO-Specific Design Decisions](#5-sumo-specific-design-decisions)
6. [Alternative Architectural Decisions](#6-alternative-architectural-decisions)
7. [SOLID Principles Mapping](#7-solid-principles-mapping)
8. [Edge Cases & Robustness](#8-edge-cases--robustness)
9. [KPI Definitions](#9-kpi-definitions)

---

## 1. System Overview

### Problem Statement

Conventional traffic signals operate on fixed or adaptive timing cycles, forcing vehicles to idle at red lights even when no conflicting traffic is present. In a world of connected autonomous vehicles, this is unnecessary: a vehicle knows exactly when it will arrive at an intersection, how fast it is travelling, and what path it will take. This information can be used to negotiate passage without physical signals at all.

### Solution

The Autonomous Intersection Manager (AIM) replaces traffic lights entirely with a **reservation-based protocol**. Each vehicle agent approaching an intersection broadcasts its trajectory — the exact set of intersection tiles it will occupy at each simulation timestep — to a dedicated `IntersectionManager` agent. The manager checks for conflicts in a shared `ReservationTable` and either **grants** passage (reserving those tiles) or **denies** it (returning the earliest available retry time).

The result is a fully decentralised execution (each vehicle acts independently) under centralised coordination (each intersection manager holds authority over its tile space).

### Platform: SUMO + TraCI

SUMO (Simulation of Urban MObility) is a purpose-built, open-source microscopic traffic simulator. TraCI (Traffic Control Interface) is its Python API for real-time control — analogous to CARLA's Python SDK but cross-platform and designed for traffic flow research.

**Why SUMO for this project:**
- Runs natively on macOS (`brew install sumo`) — no Ubuntu, no GPU, no blocked start
- Simulation runs at up to 100× real-time — the full experiment grid completes in under 3 minutes
- Purpose-built for traffic flow KPI measurement (exactly what this study measures)
- TraCI API is stable, well-documented, and pip-installable (`pip install traci`)
- Built-in traffic light control API makes the fixed-signal baseline trivial to implement
- Large academic library of validated results — directly comparable to published work

### Scope

- **Platform**: SUMO 1.19+ with TraCI Python API
- **Network**: 4-intersection ring topology (custom `.net.xml`), equivalent to CARLA Town05 in traffic flow terms
- **Traffic calibration**: Real hourly vehicle counts from `traffic_volume.csv`
- **Baseline comparison**: Fixed-signal timing (Webster's formula) via `WebsterBaseline`
- **Evaluation**: Four density levels — Light (200 veh/hr), Moderate (500), Heavy (900), Saturated (1200+)

---

## 2. Architecture Layers

The system retains the same 7-layer structure as the CARLA design. The only layer that changes is the bottom one — the simulator interface.

```
┌─────────────────────────────────────────────────────┐
│                  Analytics Layer                     │
│  DataCollector · MetricsAggregator · ScenarioRunner  │
├─────────────────────────────────────────────────────┤
│                  Network Layer                       │
│    IntersectionNetwork · Router · Topology           │
│    SumoNetworkLoader · IntersectionNetworkFactory    │
├──────────────────────┬──────────────────────────────┤
│    Agent Layer       │      Agent Layer              │
│    (Vehicle)         │      (Intersection)           │
│  VehicleAgent        │  IntersectionManager          │
│  TrajectoryPlanner   │  ConflictDetector             │
│  SpeedController     │  ISchedulingPolicy            │
├──────────────────────┴──────────────────────────────┤
│                  Protocol Layer                      │
│  ReservationRequest · Grant · Deny · Cancel          │
├──────────────────────────────────────────────────────┤
│                   State Layer                        │
│  TileGrid · ReservationTable · VehicleState          │
│  TrafficVolumeConfig                                 │
├──────────────────────────────────────────────────────┤
│                 Interface Layer                      │
│  ISimInterface · SumoAdapter · CarlaSimMock          │
│  WorldStateProvider                                  │
├──────────────────────────────────────────────────────┤
│               SUMO Simulation Layer                  │
│  SUMO Process (sumo/sumo-gui) · TraCI socket         │
│  network.net.xml · routes.rou.xml · simulation.sumocfg│
└──────────────────────────────────────────────────────┘
```

### Layer Responsibilities

| Layer | Responsibility | SUMO Dependency |
|---|---|---|
| SUMO Simulation | 2D microscopic traffic physics, vehicle kinematics | Yes — external process |
| Interface | Abstracts TraCI API; enables OS-agnostic testing | Adapter: Yes; Mock: No |
| State | Shared data structures — tile grid, reservation table | No |
| Protocol | Message definitions — the language agents speak | No |
| Agent (Vehicle) | Individual vehicle decision-making and speed control | Via Interface only |
| Agent (Intersection) | Scheduling, conflict detection, tile management | No |
| Network | Multi-intersection graph, routing, topology loading | Loader: reads `.net.xml` |
| Analytics | Observation, metrics collection, KPI reporting | No |

### What Changed vs. CARLA Architecture

| Layer | CARLA | SUMO |
|---|---|---|
| Bottom layer | Unreal Engine 4 / CARLA server | SUMO process + TraCI socket |
| Interface concrete | `CarlaAdapter` | `SumoAdapter` |
| Interface abstract | `ICarlaInterface` | `ISimInterface` (renamed) |
| Topology loader | `CarlaTopologyLoader` (BFS over waypoints) | `SumoNetworkLoader` (parse `.net.xml`) |
| Trajectory | CARLA waypoint API | SUMO internal edge shapes |
| Agent FSM hooks | `actor.get_transform()` | `traci.vehicle.*` queries |
| Everything else | Unchanged | Unchanged |

---

## 3. Component Reference

### 3.1 SUMO Simulation Layer

#### SUMO Process
SUMO runs as a separate process, controlled entirely via the TraCI socket protocol. It manages vehicle kinematic physics (acceleration/deceleration models, lane changes, following behaviour) using the Krauss car-following model by default.

Operating mode: **synchronous** — `traci.simulationStep()` advances time by one configured step (`--step-length 0.05` for 20 steps/second, matching the original CARLA tick rate). The simulation does not advance until the Python controller calls `simulationStep()`.

#### Network Definition (`.net.xml`)
Describes roads, junctions, and lanes in SUMO's XML format. Generated with `netgenerate` or `netedit`. For this project: a 4-intersection ring with 4-way junctions, 2-lane roads, 200m segments, speed limit 50 km/h.

```xml
<!-- sumo/network.net.xml (excerpt) -->
<junction id="INT_NORTH" type="priority" x="0.0" y="200.0" .../>
<junction id="INT_EAST"  type="priority" x="200.0" y="0.0" .../>
<edge id="NORTH_TO_EAST" from="INT_NORTH" to="INT_EAST" .../>
```

Junction types are set to `"priority"` so that SUMO's built-in right-of-way logic is disabled — AIM protocol takes full control of access.

#### Routes Definition (`.rou.xml`)
Defines vehicle types and 8 named routes through the network (one per direction pair):

```xml
<vType id="DEFAULT_VEHTYPE" accel="2.6" decel="4.5" length="5.0" maxSpeed="13.9"/>
<route id="N_to_S" edges="NORTH_TO_INT INT_TO_SOUTH"/>
<route id="N_to_E" edges="NORTH_TO_INT INT_TO_EAST"/>
<!-- ... 6 more routes ... -->
```

---

### 3.2 Interface Layer

#### `ISimInterface` *(Abstract — renamed from `ICarlaInterface`)*

The single seam between agent code and any simulator. Contract is identical to the original `ICarlaInterface` — only the name changes. All existing unit tests that use `CarlaSimMock` continue to work with zero modification.

```python
class ISimInterface(ABC):
    def connect(self, **kwargs) -> None: ...
    def disconnect(self) -> None: ...
    def spawn_vehicle(self, vehicle_id: str, route_id: str, depart: float) -> str: ...
    def destroy_vehicle(self, vehicle_id: str) -> None: ...
    def set_speed(self, vehicle_id: str, speed: float) -> None: ...
    def get_vehicle_state(self, vehicle_id: str) -> VehicleState: ...
    def get_all_vehicle_states(self) -> dict[str, VehicleState]: ...
    def get_simulation_time(self) -> float: ...
    def tick(self) -> None: ...
```

#### `SumoAdapter`
Concrete `ISimInterface` implementation using TraCI. Starts the SUMO process, opens the TraCI socket, and translates interface calls into TraCI API calls.

Key TraCI calls:

| Interface method | TraCI call |
|---|---|
| `connect()` | `traci.start(["sumo", "-c", config_path])` |
| `disconnect()` | `traci.close()` |
| `spawn_vehicle()` | `traci.vehicle.add(id, route, depart=t)` |
| `destroy_vehicle()` | `traci.vehicle.remove(id)` |
| `set_speed()` | `traci.vehicle.setSpeed(id, speed)` |
| `get_vehicle_state()` | `traci.vehicle.getPosition()` + `getSpeed()` + `getRoadID()` + `getAngle()` |
| `get_simulation_time()` | `traci.simulation.getTime()` |
| `tick()` | `traci.simulationStep()` |

`VehicleState` gains a new `road_id: str` field — the SUMO edge ID the vehicle is currently on. This is used by `VehicleAgent._check_cleared()` to detect intersection exit (internal SUMO edges start with `:`).

#### `CarlaSimMock`
Unchanged. Still the in-memory stub for unit tests. `road_id` defaults to `"road_0"` (non-internal edge) so existing tests are not affected.

#### `WorldStateProvider`
Unchanged. Fetches and caches all vehicle states once per tick before any agent runs. Guarantees consistent world snapshot within a single tick.

---

### 3.3 State Layer

Unchanged from CARLA design.

#### `VehicleState` — one new field

```python
@dataclass
class VehicleState:
    vehicle_id: str
    x: float
    y: float
    speed: float
    heading: float
    road_id: str = ""        # NEW: SUMO edge ID; starts with ":" if inside a junction
```

The `road_id` field enables `_check_cleared()` without any additional TraCI calls in the agent tick — it's already in the state snapshot.

---

### 3.4 Protocol Layer

Unchanged. All four message types (`ReservationRequest`, `ReservationGrant`, `ReservationDeny`, `ReservationCancel`) are pure Python dataclasses with no simulator dependency.

---

### 3.5 Agent Layer — Intersection

Unchanged. `IntersectionManager`, `ConflictDetector`, `FIFOPolicy`, `ISchedulingPolicy` have no simulator dependency and required no modifications.

---

### 3.6 Agent Layer — Vehicle

`VehicleAgent`'s FSM skeleton is unchanged. The five TODO stubs are now implemented using TraCI queries exposed via `ISimInterface`:

#### `_handle_idle()` — detect approaching intersection
Uses `traci.vehicle.getNextTLS()` (accessible via the adapter) to detect proximity to a junction. Traffic Light Systems (TLS) in SUMO are co-located with junctions — this is a reliable proximity signal even when AIM has disabled the actual signals.

```python
def _handle_idle(self, state: VehicleState, sim_time: float) -> None:
    tls_entries = traci.vehicle.getNextTLS(self._vehicle_id)
    if not tls_entries:
        return
    tls_id, _, dist, _ = tls_entries[0]
    if dist < self._config.approach_distance_m:
        trajectory = self._planner.plan(self._vehicle_id, self._adapter,
                                        self._tile_grid, sim_time + dist / state.speed)
        self._send_request(trajectory, sim_time)
        self._state = AgentState.REQUESTING
```

#### `_follow_grant()` — execute speed profile
Indexes into the granted `speed_profile` list by elapsed ticks since `confirmed_arrival_time`. Calls `adapter.set_speed()` each tick.

#### `_handle_denial()` — decelerate and retry
Gradually reduces speed while waiting for `earliest_retry_time`. Transitions back to `IDLE` when retry time is reached, triggering a fresh `ReservationRequest` on the next tick.

#### `_check_late_arrival()` — cancel on trajectory drift
Compares current simulation time against `confirmed_arrival_time`. If delta exceeds `LATE_ARRIVAL_THRESHOLD_S` (default 0.5s), sends `ReservationCancel` and resets to `IDLE`.

#### `_check_cleared()` — detect junction exit
SUMO internal junction edges have IDs starting with `:` (e.g., `:INT_NORTH_0_0`). When `state.road_id` no longer starts with `:`, the vehicle has fully exited the junction.

```python
def _check_cleared(self, state: VehicleState) -> None:
    if self._inside_junction and not state.road_id.startswith(":"):
        self._manager.on_vehicle_cleared(self._vehicle_id)
        self._state = AgentState.IDLE
        self._inside_junction = False
    elif state.road_id.startswith(":"):
        self._inside_junction = True
```

#### `TrajectoryPlanner`
Replaces geometric approximation with SUMO internal edge shape data:

1. Get the vehicle's planned route via `traci.vehicle.getRoute()`
2. Filter to internal junction edges (IDs starting with `:`)
3. Get each edge's lane shape via `traci.lane.getShape(edge + "_0")`
4. Map each coordinate point (inflated by 0.3m safety buffer) to a `tile_id` in `TileGrid`
5. Assign timesteps based on constant-speed traversal at grant speed

`TileGrid` gains a new method `tile_id_from_xy(x, y)` that converts world coordinates (metres, matching SUMO's coordinate system) to a tile ID given the intersection's origin coordinates and tile size.

---

### 3.7 Network Layer

#### `IntersectionNetwork`, `Router`, `Topology`
Unchanged. No simulator dependency.

#### `SumoNetworkLoader`
New class implementing the `NetworkTopologyLoader` strategy for SUMO networks. Uses `sumolib` to parse `.net.xml`:

```python
import sumolib

class SumoNetworkLoader:
    def load(self, net_file: str) -> Topology:
        net = sumolib.net.readNet(net_file)
        topology = Topology()
        junctions = [n for n in net.getNodes()
                     if len(n.getIncoming()) >= 3]  # 3+ incoming = real junction
        for j in junctions:
            x, y = j.getCoord()
            topology.add_node(j.getID(), x=x, y=y)
        for j in junctions:
            for edge in j.getOutgoing():
                dest_id = edge.getToNode().getID()
                if topology.has_node(dest_id):
                    travel_time = edge.getLength() / 13.9  # 50 km/h in m/s
                    topology.add_edge(j.getID(), dest_id, weight=travel_time)
        return topology
```

`make_topology_loader()` updated to accept `source="sumo"` in addition to `"mock"` and `"carla"`.

---

### 3.8 Analytics Layer

#### `DataCollector`, `MetricsAggregator`, `ScenarioRunner`, `ResultsExporter`
Unchanged. No simulator dependency.

#### `ScenarioRunner` — tick loop with SUMO

```python
# Tick execution order (per simulation step)
def _tick(self, sim_time: float) -> None:
    states = self._world_state.refresh()          # pull TraCI state into cache
    for agent in self._agents:
        agent.tick(states, sim_time)              # agents read cache, send protocol msgs
    for manager in self._managers:
        manager.tick(sim_time)                    # purge expired tile reservations
    self._record_throughput(sim_time)             # snapshot vehicles cleared this tick
    self._adapter.tick()                          # traci.simulationStep()
```

#### `WebsterBaseline`
Unchanged. The baseline controller runs through the same `ScenarioRunner` with the AIM managers replaced by `WebsterBaseline` instances. SUMO's TLS system is left in its default disabled state — `WebsterBaseline` issues `deny` responses directly in Python, controlling access timing without touching SUMO's signal API.

---

## 4. Reservation Protocol Flow

Identical to the CARLA design. The protocol is simulator-agnostic.

```
VehicleAgent                IntersectionManager           ReservationTable
     │                              │                            │
     │── detect junction via ──────>│                            │
     │   traci.getNextTLS()         │                            │
     │                              │                            │
     │── ReservationRequest ───────>│                            │
     │   (trajectory, speed,        │── find_conflict() ────────>│
     │    arrival_time)             │<── None / TileTimePair ────│
     │                              │                            │
     │                   [GRANT path]                            │
     │<── ReservationGrant ─────────│── reserve() ─────────────>│
     │   (speed_profile,            │                            │
     │    confirmed_arrival)        │                            │
     │                              │                            │
     │   traci.setSpeed() per tick  │                            │
     │   traverse junction          │                            │
     │   (road_id starts with ":")  │                            │
     │                              │                            │
     │── on_vehicle_cleared() ──────│── release(vehicle_id) ────>│
     │   (road_id no longer ":")    │   [tiles freed]            │
     │                              │                            │
     │                   [DENY path]                             │
     │<── ReservationDeny ──────────│                            │
     │   (earliest_retry_time)      │                            │
     │                              │                            │
     │   traci.setSpeed(decelerate) │                            │
     │   wait for retry_time        │                            │
     │── ReservationRequest ───────>│  [retry]                   │
```

### Tick Execution Order

```
1. world_state_provider.refresh()         — pull all TraCI states into cache
2. for each vehicle_agent:
       agent.tick(state, sim_time)         — agents read cache, send protocol messages
3. for each intersection_manager:
       manager.tick(current_timestep)      — purge expired tile reservations
4. data_collector.notify_throughput(...)  — record vehicles cleared this tick
5. adapter.tick()                         — traci.simulationStep() advances SUMO by 0.05s
```

---

## 5. SUMO-Specific Design Decisions

### 5.1 Junction Detection: `getNextTLS()` vs. Proximity Check

**Chosen:** `traci.vehicle.getNextTLS()` — returns the next traffic light system on the vehicle's route with its distance.

**Rationale:** SUMO junctions are associated with TLS objects even when signals are inactive. `getNextTLS()` gives distance along the planned route — more reliable than Euclidean distance because it respects the road network topology. A vehicle on a parallel road 15m away but not approaching a junction will not trigger a false positive.

**Alternative rejected:** Euclidean distance to junction coordinates. Fails on roads that run close to but not toward a junction.

---

### 5.2 Junction Exit Detection: `road_id.startswith(":")`

**Chosen:** SUMO internal junction edges have IDs starting with `:junction_id_N_M`. When a vehicle transitions from a `:` edge back to a named edge, it has exited the junction.

**Rationale:** Zero extra TraCI calls — `road_id` is already read once per tick as part of `get_vehicle_state()`. Detection is exact: the transition happens at the precise moment SUMO considers the vehicle to have left the junction area.

**Alternative rejected:** Euclidean distance from junction centre. SUMO junctions are not perfect circles — a distance threshold would either miss late-clearing vehicles or trigger early for wide junctions.

---

### 5.3 Speed Control: `traci.vehicle.setSpeed()` vs. SUMO Autopilot

**Chosen:** `traci.vehicle.setSpeed(id, speed)` overrides SUMO's car-following model with a fixed target speed for that tick. The agent calls this every tick while in `GRANTED` state.

**Rationale:** Gives the agent full control of speed independent of SUMO's internal following model. The grant's `speed_profile` is an exact sequence of target speeds — indexing by elapsed ticks and calling `setSpeed()` implements it directly.

**Alternative rejected:** `traci.vehicle.slowDown()` — applies a deceleration over a duration, which conflicts with the per-tick indexed speed profile.

**Note:** Outside of `GRANTED` state, agents call `setSpeed(-1)` to return control to SUMO's car-following model. This prevents vehicles from holding a stale speed target when not in a managed traversal.

---

### 5.4 Disabling SUMO's Built-in Right-of-Way

SUMO junctions with type `"priority"` apply built-in priority rules (yield, stop). This could conflict with the AIM protocol by adding simulator-level delays.

**Solution:** Set all managed junctions to type `"right_before_left"` (no inherent priority) in `.net.xml`, and set all vehicles' `speedFactor` distribution to a fixed value. Agents then have full authority over speed via `setSpeed()`.

**Alternative:** Use junction type `"traffic_light"` and set all signal phases to green. This requires managing SUMO's TLS state via `traci.trafficlight.setPhase()`. Rejected as unnecessarily complex — the `"right_before_left"` approach achieves the same result with zero TraCI overhead.

---

### 5.5 Baseline Implementation Strategy

**Chosen:** `WebsterBaseline` replaces `FIFOPolicy` in the `IntersectionManager` dependency injection. No SUMO traffic light API involved.

`WebsterBaseline.handle_request()` computes a cycle-based grant/deny purely in Python using Webster's formula. The ScenarioRunner is identical for AIM and baseline runs — only the injected handler changes.

**Alternative rejected:** Using SUMO's native TLS system for the baseline (set phase timings via `traci.trafficlight.setPhase()`). This would produce more realistic signal behavior but would make the baseline incomparable — SUMO's TLS model has different latency characteristics than the Python-level `WebsterBaseline`. Keeping both in Python ensures the comparison is controlled.

---

## 6. Alternative Architectural Decisions

### 6.1 Centralised vs. Decentralised Management

Identical analysis as in CARLA architecture. Option A (centralised manager per intersection) is chosen for the same reasons: single source of truth, SOLID compliance, testability.

### 6.2 SUMO vs. CARLA

This is the primary platform decision for this revision.

| Dimension | CARLA | SUMO |
|---|---|---|
| Physics fidelity | Full 3D rigid-body + collision | 2D kinematic (Krauss model) |
| Sensor simulation | LIDAR, cameras, radar | None |
| macOS support | ❌ GPU + Ubuntu required | ✅ Native |
| Setup time | 3–4 days | 1 hour |
| Simulation speed | ~1× real-time | ~100× real-time |
| Purpose fit | AV perception + control | Traffic flow research |
| Academic validity | High (AV papers) | High (traffic engineering papers) |
| Non-AV vehicles | Modellable via sensors | Native SUMO actors |
| Collision detection | Physics-based | Via ReservationTable (tile overlap) |

**Decision:** SUMO is the correct platform for a traffic flow KPI study. The project's primary research question — "does AIM outperform fixed-signal timing at different traffic densities?" — is answered entirely by flow metrics (wait time, throughput, denial rate). CARLA's 3D physics and sensor simulation are irrelevant to these KPIs and add weeks of setup cost.

**Tradeoff acknowledged:** SUMO does not model non-autonomous vehicles via sensor detection, and cannot produce photorealistic visualizations. These are not requirements for this project's KPIs. The `ARCHITECTURE.md` (CARLA version) is retained as documentation of the alternative and its trade-offs.

### 6.3 ISimInterface Abstraction

Same analysis as CARLA's `ICarlaInterface` section. The abstraction is retained and becomes more valuable with SUMO: it means all 111 existing unit tests continue to run against `CarlaSimMock` with zero modification, and `SumoAdapter` only needs integration-level testing.

---

## 7. SOLID Principles Mapping

| Principle | Implementation |
|---|---|
| **Single Responsibility** | `SumoAdapter` only translates TraCI calls. `SumoNetworkLoader` only loads topology from `.net.xml`. `ConflictDetector` only detects conflicts. `DataCollector` only records events. |
| **Open/Closed** | `IntersectionManager` accepts any `ISchedulingPolicy`. `make_topology_loader()` accepts any source type (`"mock"`, `"sumo"`, `"carla"`) without modifying existing loaders. |
| **Liskov Substitution** | `SumoAdapter` and `CarlaSimMock` are fully substitutable implementations of `ISimInterface`. `SumoNetworkLoader` and `MockTopologyLoader` are substitutable topology sources. `FIFOPolicy` and `WebsterBaseline` are both valid `ISchedulingPolicy` implementations. |
| **Interface Segregation** | `ISimInterface` covers only what agents need (8 methods). Agents do not depend on the full TraCI API surface. `ISchedulingPolicy` has a single method. |
| **Dependency Inversion** | `VehicleAgent` depends on `ISimInterface`, not `SumoAdapter`. `IntersectionManager` depends on `ISchedulingPolicy`, not `FIFOPolicy`. `ScenarioRunner` depends on `ISimInterface` — works identically with mock and live adapters. |

---

## 8. Edge Cases & Robustness

| Scenario | Detection | Response |
|---|---|---|
| **Late vehicle arrival** | `_check_late_arrival()` compares `sim_time` vs `confirmed_arrival_time` each tick | If delta > 0.5s: send `ReservationCancel`, call `setSpeed(-1)` (return to SUMO model), reset to `IDLE` |
| **Vehicle leaves route** | `traci.vehicle.getRoadID()` changes unexpectedly | `ScenarioRunner` detects vehicle departure via `traci.simulation.getArrivedIDList()`; calls `manager.on_vehicle_cleared()` |
| **SUMO vehicle removed early** | `traci.vehicle.getIDList()` no longer contains vehicle ID | `WorldStateProvider.refresh()` returns empty state; `ScenarioRunner` removes agent from active list |
| **Double reservation race** | `ReservationTable.reserve()` re-checks conflicts inside the lock after policy `evaluate()` | Synthetic `DENY` with `reason=CONFLICT` returned; vehicle decelerates and retries |
| **Tile expiry** | `manager.tick(current_timestep)` called each tick | `release_expired()` purges all reservations with `timestep < current_timestep` |
| **Manager overload at high density** | `denial_rate` tracked per manager | Logged in `DataCollector`; `IntersectionManager` returns `MANAGER_FULL` deny after queue depth threshold |
| **Non-autonomous vehicles** | SUMO actors without a `VehicleAgent` | `IntersectionManager` reserves a 2-second buffer around their predicted position (based on speed + heading from `WorldStateProvider`) |

---

## 9. KPI Definitions

All KPIs are evaluated per traffic density level and compared against the fixed-signal baseline. Identical to CARLA design — platform-independent.

| KPI | Definition | Unit | Target |
|---|---|---|---|
| **Mean wait time** | Average time from first `ReservationRequest` to entering intersection | seconds | < baseline at all densities |
| **P95 wait time** | 95th percentile wait time | seconds | < 2× mean |
| **Throughput** | Vehicles clearing a managed intersection per minute | veh/min | > baseline at light and moderate density |
| **Denial rate** | Denials / (grants + denials) | % | < 15% at moderate, < 40% at heavy |
| **Cancellation rate** | Cancellations / total requests | % | < 5% |
| **Zero-collision rate** | Proportion of runs with 0 tile-overlap events in `ReservationTable` | % | 100% |

### Baseline Comparison Method

Same `ScenarioRunner`, same traffic density, same random seed, same `TrafficVolumeConfig`. Only the `ISchedulingPolicy` changes: `FIFOPolicy` for AIM runs, `WebsterBaseline` for baseline runs.

Webster's formula (unchanged):
```
C = (1.5L + 5) / (1 - Y)

where:
  L = total lost time per cycle (2s per phase × 4 phases = 8s)
  Y = sum of critical lane flow ratios (q/s for each phase)
  C = optimal cycle length in seconds
```

Results exported to `results/aim_results.csv` and `results/baseline_results.csv` with matplotlib comparison plots.

---

*Document version: 1.0 | Last updated: July 2026 | Platform: SUMO + TraCI*
