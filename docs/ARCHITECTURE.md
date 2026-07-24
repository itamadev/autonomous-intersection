# Architecture Document — Autonomous Intersection Manager
**Course 20973 — Workshop in Autonomous Systems Simulation**
**Author: Michal Brasal | Platform: CARLA**

---

## Table of Contents

1. [System Overview](#1-system-overview)
2. [Architecture Layers](#2-architecture-layers)
3. [Component Reference](#3-component-reference)
4. [Reservation Protocol Flow](#4-reservation-protocol-flow)
5. [Alternative Architectural Decisions](#5-alternative-architectural-decisions)
6. [SOLID Principles Mapping](#6-solid-principles-mapping)
7. [Edge Cases & Robustness](#7-edge-cases--robustness)
8. [KPI Definitions](#8-kpi-definitions)

---

## 1. System Overview

### Problem Statement

Conventional traffic signals operate on fixed or adaptive timing cycles, forcing vehicles to idle at red lights even when no conflicting traffic is present. In a world of connected autonomous vehicles, this is fundamentally unnecessary: a vehicle knows exactly when it will arrive at an intersection, how fast it is travelling, and what path it will take. This information can be used to negotiate passage without physical signals at all.

### Solution

The Autonomous Intersection Manager (AIM) replaces traffic lights entirely with a **reservation-based protocol**. Each vehicle agent approaching an intersection broadcasts its trajectory — the exact set of intersection tiles it will occupy at each simulation timestep — to a dedicated `IntersectionManager` agent. The manager checks for conflicts in a shared `ReservationTable` and either **grants** passage (reserving those tiles) or **denies** it (returning the earliest available retry time).

The result is a fully decentralised execution (each vehicle acts independently) under centralised coordination (each intersection manager holds authority over its tile space). Vehicles only stop when a genuine conflict exists, eliminating unnecessary idle time and improving throughput, particularly under moderate traffic conditions.

### Scope

- **Platform**: CARLA Simulator (Unreal Engine 4) with Town05 urban environment
- **Traffic calibration**: Real hourly vehicle counts from open city traffic data (`traffic_volume.csv`)
- **Baseline comparison**: Fixed-signal timing (Webster's formula) run through identical `ScenarioRunner` scenarios
- **Evaluation**: Four traffic density levels — Light (200 veh/hr), Moderate (500), Heavy (900), Saturated (1200+)

---

## 2. Architecture Layers

The system is organised into seven layers with strict unidirectional dependencies — each layer depends only on layers below it.

```
┌─────────────────────────────────────────────────────┐
│                  Analytics Layer                     │
│  DataCollector · MetricsAggregator · ScenarioRunner  │
├─────────────────────────────────────────────────────┤
│                  Network Layer                       │
│    IntersectionNetwork · NetworkTopologyLoader       │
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
│  ICarlaInterface · CarlaAdapter · CarlaSimMock        │
│  WorldStateProvider                                  │
├──────────────────────────────────────────────────────┤
│                  CARLA Simulation Layer              │
│  CARLA Server · VehicleSpawner · SensorManager       │
└──────────────────────────────────────────────────────┘
```

### Layer Responsibilities

| Layer | Responsibility | CARLA Dependency |
|---|---|---|
| CARLA Simulation | Physics, rendering, vehicle spawning | Yes — runtime only |
| Interface | Abstracts CARLA API; enables OS-agnostic testing | Adapter: Yes; Mock: No |
| State | Shared data structures — tile grid, reservation table | No |
| Protocol | Message definitions — the language agents speak | No |
| Agent (Vehicle) | Individual vehicle decision-making and speed control | Via Interface only |
| Agent (Intersection) | Scheduling, conflict detection, tile management | No |
| Network | Multi-intersection graph and vehicle routing | No |
| Analytics | Observation, metrics collection, KPI reporting | No |

---

## 3. Component Reference

### 3.1 CARLA Simulation Layer

#### `CARLA Server`
The Unreal Engine 4 runtime. Manages rigid-body physics, lighting, sensor simulation, and the authoritative world state. Operates in synchronous mode (`fixed_delta_seconds = 0.05s`, 20 ticks/second) to ensure deterministic, reproducible results.

#### `VehicleSpawner`
Reads hourly spawn rates from `TrafficVolumeConfig` and schedules vehicle creation events accordingly. Decoupled from CARLA at the logic level — the actual `spawn_actor()` call is injected via `ICarlaInterface`.

#### `SensorManager`
Attaches LIDAR and collision sensors to vehicle actors. Provides raw data to agents for proximity detection and collision verification during evaluation runs.

---

### 3.2 Interface Layer

#### `ICarlaInterface` *(Abstract)*
The single seam between agent code and the CARLA runtime. Defines: `connect()`, `disconnect()`, `spawn_vehicle()`, `destroy_vehicle()`, `set_speed()`, `set_waypoint()`, `get_vehicle_state()`, `get_all_vehicle_states()`, `get_simulation_time()`, `tick()`.

No agent class imports `carla` directly — all CARLA interaction flows through this interface.

#### `CarlaAdapter`
Concrete implementation for Ubuntu/Windows with a live CARLA server. Translates interface calls into CARLA Python API calls (`actor.get_transform()`, `world.spawn_actor()`, etc.).

#### `CarlaSimMock`
In-memory stub implementation for macOS and unit testing. All vehicle states are manually injectable via `set_mock_state()`. Records every `set_speed()` and `set_waypoint()` call for assertion in tests. Enables the entire agent layer to be tested without a simulator.

#### `WorldStateProvider`
Fetches and caches all vehicle states once per tick before any agent runs. Guarantees that all agents see a consistent world snapshot within a single tick, preventing race conditions caused by mid-tick state changes.

---

### 3.3 State Layer

#### `TileGrid`
Divides an intersection's physical area into an N×N grid of tiles. Each tile has a flat integer `tile_id` (row × cols + col). Provides `tile_id()`, `tile_coords()`, and `neighbours()` methods.

**Granularity trade-off**: A finer grid (e.g. 20×20) reduces false conflicts between vehicles on non-overlapping paths, improving throughput. A coarser grid (e.g. 5×5) reduces computation but may block vehicles that could physically co-exist. Default: 10×10, configurable in `simulation_config.yaml`.

#### `ReservationTable`
The ground truth of which vehicle occupies which tile at which timestep. Implemented as a `Dict[TileTimePair, vehicle_id]`. Thread-safe via `threading.RLock()` — a reentrant lock that allows a single thread to acquire it multiple times (used during grant + cleanup in one atomic operation). Provides `reserve()`, `release()`, `release_expired()`, `find_conflict()`, and `owner()`.

#### `VehicleState`
Dataclass snapshot of a vehicle's position, speed, heading, and reservation status at a given tick. Immutable within a tick — agents read from `WorldStateProvider`'s cache and never write back to it.

#### `TrafficVolumeConfig`
Loads real-world hourly vehicle count data from a CSV file. Provides `spawn_rate_at(hour)` → vehicles/second. Used by `VehicleSpawner` to calibrate simulation density to match observed real-world traffic distributions, making KPI results directly comparable to published city data.

---

### 3.4 Protocol Layer

All messages are Python `dataclass` instances — immutable, hashable, and trivially serialisable.

#### `ReservationRequest`
Sent by `VehicleAgent` to `IntersectionManager`.

| Field | Type | Description |
|---|---|---|
| `vehicle_id` | str | Unique vehicle identifier |
| `length`, `width` | float | Physical dimensions in metres |
| `arrival_time` | float | Projected simulation timestamp at intersection entry |
| `speed` | float | Speed at arrival in m/s |
| `trajectory` | List[TileTimePair] | Every (tile_id, timestep) the vehicle will occupy |
| `request_id` | str | UUID — links request to grant/deny response |

#### `ReservationGrant`
Sent by `IntersectionManager` to `VehicleAgent` on success.

| Field | Type | Description |
|---|---|---|
| `confirmed_arrival_time` | float | Exact timestep the vehicle must arrive |
| `speed_profile` | List[float] | Target speed (m/s) at each tick during traversal |
| `reserved_tiles` | List[TileTimePair] | Confirmed tile-time slots (now locked in table) |

#### `ReservationDeny`
Sent by `IntersectionManager` to `VehicleAgent` on conflict.

| Field | Type | Description |
|---|---|---|
| `reason` | DenyReason | CONFLICT / MANAGER_FULL / INVALID_REQUEST / TIMEOUT |
| `earliest_retry_time` | float | When the vehicle should re-request (used to compute deceleration) |

#### `ReservationCancel`
Sent by `VehicleAgent` when plans change mid-approach. Triggers immediate tile release in the manager.

---

### 3.5 Agent Layer — Intersection

#### `IntersectionManager`
One instance per managed intersection. Accepts `ReservationRequest` messages, delegates evaluation to the injected `ISchedulingPolicy`, and — if granted — atomically reserves tiles in the `ReservationTable`. Tracks grant/denial counts and exposes `denial_rate` for analytics.

The scheduling algorithm is **fully swappable** at construction time:
```python
manager = IntersectionManager("INT_01", policy=FIFOPolicy())       # default
manager = IntersectionManager("INT_01", policy=PriorityPolicy())   # future
```

#### `ISchedulingPolicy` *(Abstract)*
Single method: `evaluate(request, table, current_time) → Grant | Deny`.

Must **not** mutate the `ReservationTable` — mutation is the manager's responsibility. This separation ensures the policy is purely functional and trivially unit-testable.

#### `FIFOPolicy`
First-come, first-served. Grants if `find_conflict()` returns `None`; denies otherwise. Speed profile is flat at the requested arrival speed. Retry time is `arrival_time + 1.0s`. This is the primary baseline policy for AIM performance evaluation.

#### `PriorityPolicy` *(Planned)*
Emergency vehicles (ambulance, fire truck) pre-empt existing grants. **Will release the conflicting reservation and re-grant to the emergency vehicle.** Falls back to FIFO for standard vehicles.

#### `ConflictDetector`
Stateless utility. Given a trajectory and a `ReservationTable`, finds the first conflicting `TileTimePair` and its owner. Kept separate from `IntersectionManager` to enforce Single Responsibility: the manager orchestrates; the detector only answers boolean conflict queries.

---

### 3.6 Agent Layer — Vehicle

#### `VehicleAgent`
Finite state machine with five states: `IDLE → REQUESTING → GRANTED/DENIED → CLEARING → IDLE`.

Each tick:
1. Read state from `WorldStateProvider`
2. If `IDLE`: detect intersection within approach distance; compute trajectory; send request
3. If `REQUESTING`: check for late-arrival delta; cancel and re-request if threshold exceeded
4. If `GRANTED`: follow speed profile from grant
5. If `DENIED`: decelerate; retry at `earliest_retry_time`
6. If `CLEARING`: detect exit from intersection bounding box; notify manager; return to `IDLE`

#### `TrajectoryPlanner`
Converts a vehicle's current speed, position, and intersection geometry into a `List[TileTimePair]`. Uses CARLA's waypoint API to trace the exact path (with turning radius) through the tile grid. Applies a 0.3m safety buffer (inflated bounding box) to prevent near-miss conflicts.

#### `SpeedController`
Translates high-level speed intentions (`set_target_speed`, `decelerate`, `stop`) into CARLA `apply_control()` calls. Maintains a per-vehicle speed history. Decoupled from `VehicleAgent`: the agent decides what speed to target; the controller executes it.

---

### 3.7 Network Layer

#### `IntersectionNetwork`
Maintains a directed graph of `IntersectionManager` instances. When a vehicle clears one intersection, the network identifies the next manager on its path and registers it as the vehicle's new target.

#### `NetworkTopologyLoader`
Reads CARLA's Town05 waypoint graph and identifies all 4-way intersections (nodes with ≥4 distinct incoming lane directions). Initialises one `IntersectionManager` per intersection and builds the adjacency graph. Can also load from a static YAML config (used during macOS development with `CarlaSimMock`).

---

### 3.8 Analytics Layer

#### `DataCollector`
Observer that records all protocol events without coupling to agent logic. Managers and agents call `notify_*` methods; the collector stores structured event objects. Zero impact on system behaviour — can be disabled in production runs.

Tracks: `GrantEvent` (vehicle_id, wait_time, trajectory_length), `DenyEvent` (vehicle_id, reason), `ThroughputSnapshot` (vehicles/minute per intersection per tick), `ReservationCancel`.

#### `MetricsAggregator`
Post-run processor. Computes `ScenarioMetrics` from a `DataCollector` snapshot: mean and P95 wait time, mean throughput, denial rate, total cancellations. Exports to CSV and generates matplotlib comparison plots.

#### `ScenarioRunner`
Orchestrates the full experiment grid: for each `(TrafficDensity, Policy)` combination, configures the spawner, runs the simulation for `SCENARIO_DURATION_S` seconds, collects metrics, and stores `ScenarioMetrics` for cross-scenario comparison.

#### `BaselineComparator`
Runs the identical scenario set using a fixed-signal controller (Webster's formula) instead of AIM. Produces side-by-side `ScenarioMetrics` tables that form the primary evidence for the project's KPI evaluation.

---

## 4. Reservation Protocol Flow

The following sequence executes on every simulation tick (50ms). Multiple vehicles can be at different stages simultaneously.

```
VehicleAgent                IntersectionManager           ReservationTable
     │                              │                            │
     │── detect intersection ──────>│                            │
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
     │   follow speed_profile       │                            │
     │   traverse intersection      │                            │
     │                              │                            │
     │── ReservationCancel ─────────│── release(vehicle_id) ────>│
     │   (on clearance)             │   [tiles freed]            │
     │                              │                            │
     │                   [DENY path]                             │
     │<── ReservationDeny ──────────│                            │
     │   (earliest_retry_time)      │                            │
     │                              │                            │
     │   decelerate                 │                            │
     │   wait for retry_time        │                            │
     │── ReservationRequest ───────>│  [retry]                   │
     │   (adjusted trajectory)      │                            │
```

### Tick Execution Order (per simulation step)

```
1. world_state_provider.refresh()         — pull latest CARLA state into cache
2. for each vehicle_agent:
       agent.tick(state, sim_time)         — agents read cache, send protocol messages
3. for each intersection_manager:
       manager.tick(current_timestep)      — purge expired tile reservations
4. data_collector.notify_throughput(...)  — record vehicles cleared this tick
5. carla.tick()                           — advance physics engine one step
```

This order guarantees all agents see the same world state within a tick, and that expired reservations are cleaned up before the next agent cycle.

---

## 5. Alternative Architectural Decisions

Each of the following decisions was evaluated before committing to the current design. These trade-offs are documented here for the design review.

---

### 5.1 Centralised vs. Decentralised Management

**Option A (chosen): Centralised manager per intersection**

One `IntersectionManager` agent holds authority over each intersection's tile space. Vehicles send requests to the manager; the manager grants or denies.

| Pros | Cons |
|---|---|
| Single source of truth — no consensus required | Single point of failure per intersection |
| Straightforward conflict detection (one lock, one table) | Manager becomes a bottleneck at very high density |
| Clean separation: vehicles decide when to request; manager decides whether to grant | Communication latency if manager is on a separate thread |
| Easy to unit test — manager is a standalone class | |

**Option B (rejected): Fully decentralised — vehicle-to-vehicle negotiation**

Vehicles broadcast their trajectory to each other and resolve conflicts via a distributed consensus protocol (e.g., priority by arrival time or vehicle ID).

| Pros | Cons |
|---|---|
| No single point of failure | Consensus under concurrent requests is complex (requires distributed locking or leader election) |
| Scales horizontally | Much harder to test — emergent behaviour from N×N interactions |
| More realistic for long-term V2V communication research | Violates SOLID's Single Responsibility — each vehicle must both drive and coordinate |
| | Significantly higher implementation complexity for a solo 3-month project |

**Decision rationale**: Option A provides a cleaner architecture, a simpler conflict model (one lock, one table), and is directly testable without a simulator. The centralised-per-intersection model still allows the system to scale horizontally across multiple intersections — each intersection is independently managed.

---

### 5.2 Synchronous vs. Asynchronous Communication

**Option A (chosen): Synchronous request-response within a tick**

A vehicle sends a `ReservationRequest` and receives a `ReservationGrant` or `ReservationDeny` in the same simulation tick.

| Pros | Cons |
|---|---|
| Deterministic — same inputs always produce same outputs | All vehicles at approach distance request in the same tick, creating a burst |
| No message queues, no threading complexity | Does not model real-world V2I communication latency |
| Easier to debug — full request-response visible per tick | |
| Consistent with CARLA's synchronous simulation mode | |

**Option B (rejected): Asynchronous message queues**

Requests are placed in a queue; the manager processes them over multiple ticks; vehicles poll for responses.

| Pros | Cons |
|---|---|
| More realistic communication model | Introduces message ordering complexity |
| Manager can smooth out burst load | Vehicles must handle variable response latency — more complex state machine |
| | Much harder to reproduce bugs — timing-dependent behaviour |
| | Out of scope for a solo student project |

**Decision rationale**: Synchronous communication is the right choice for a deterministic simulation evaluated on reproducible KPIs. Real communication latency is a second-order concern that can be modelled as a parameter if needed.

---

### 5.3 Tile Grid Granularity

**Option A (chosen): Configurable N×N grid (default 10×10)**

The intersection area is divided into a fixed square grid. Granularity is set in `simulation_config.yaml`.

| Grid size | Tiles | Conflict sensitivity | Computation |
|---|---|---|---|
| 5×5 | 25 | High false-positive rate | Very fast |
| **10×10** | **100** | **Balanced** | **Fast** |
| 20×20 | 400 | Near-precise | Moderate |

**Option B (rejected): Continuous trajectory intersection testing**

Test whether the physical swept areas of two vehicles' paths geometrically intersect using polygon overlap detection.

| Pros | Cons |
|---|---|
| No false conflicts — precise to vehicle shape | Computationally expensive at 20 ticks/second with many vehicles |
| Handles curved paths naturally | Requires vehicle bounding box in world coordinates per tick |
| | Significantly harder to implement and test |
| | Overkill for a simulation study — tile approximation is sufficient at 10×10 |

**Decision rationale**: A 10×10 grid produces acceptably low false-conflict rates while keeping conflict detection O(trajectory_length) — a simple dict lookup per tile-time pair. The tile size at Town05's typical intersection (~15m × 15m) is 1.5m × 1.5m, smaller than a vehicle's width, so the approximation error is negligible.

---

### 5.4 Scheduling Policy Architecture

**Option A (chosen): Pluggable `ISchedulingPolicy` interface**

The grant algorithm is injected as a dependency at `IntersectionManager` construction time. Swapping policies requires no changes to any other class.

| Pros | Cons |
|---|---|
| Open/Closed — add new policies without modifying manager | Slight indirection overhead (one virtual method call per request) |
| Each policy is independently unit-testable | |
| Enables the comparative benchmarking extension (FIFO vs. Priority vs. GreedyLookAhead) | |

**Option B (rejected): Hardcoded FIFO in IntersectionManager**

The grant logic lives directly in `handle_request()` with no abstraction.

| Pros | Cons |
|---|---|
| Simpler initial implementation | Adding a second policy requires modifying IntersectionManager — violates Open/Closed |
| No interface overhead | Policies cannot be tested independently |

**Decision rationale**: Option A costs nothing at this scale and directly satisfies the Open/Closed principle, which is explicitly graded. The interface also sets up the optional comparative policy study with zero refactoring cost.

---

### 5.5 CARLA Interface Abstraction

**Option A (chosen): `ICarlaInterface` abstract base class with `CarlaAdapter` and `CarlaSimMock`**

All agent code depends on the interface. `CarlaAdapter` runs against a live CARLA server; `CarlaSimMock` runs in-memory on any OS.

| Pros | Cons |
|---|---|
| Entire agent layer testable without CARLA (macOS, CI) | One extra indirection layer |
| Satisfies Dependency Inversion principle | Requires discipline to never import `carla` directly in agent code |
| Mock can inject arbitrary world states for edge-case tests | |

**Option B (rejected): Direct CARLA API calls in agent classes**

`VehicleAgent` calls `carla.Actor.get_transform()` directly.

| Pros | Cons |
|---|---|
| Marginally less code | Untestable without a live CARLA server |
| | All development must happen on Ubuntu/Windows |
| | Violates Dependency Inversion — agents coupled to a concrete library |

**Decision rationale**: The ability to run 21 unit tests on macOS without a CARLA installation was immediately valuable during initial development. The interface abstraction is the single most impactful architectural decision for testability and development velocity.

---

### 5.6 State Management: Mutable Shared Table vs. Immutable Event Log

**Option A (chosen): Mutable `ReservationTable` (Dict with RLock)**

A single shared dictionary is the ground truth. Mutations are atomic under a reentrant lock.

| Pros | Cons |
|---|---|
| O(1) conflict lookup | Shared mutable state requires careful locking |
| Simple, direct mental model | |
| `release_expired()` is O(n) but called once per tick | |

**Option B (rejected): Immutable event log (append-only)**

Reservations are events appended to a log. Conflict detection replays the log to compute current state.

| Pros | Cons |
|---|---|
| Full audit trail — every reservation ever made | Conflict detection is O(log_length) — gets slower over time |
| Naturally thread-safe (append is atomic) | Requires compaction strategy |
| | Significant over-engineering for a 5-minute simulation run |

**Decision rationale**: The mutable table with a single lock is the correct choice for a bounded simulation. The event log pattern is appropriate for distributed databases — not a single-process simulation.

---

## 6. SOLID Principles Mapping

| Principle | Implementation |
|---|---|
| **Single Responsibility** | `ConflictDetector` only detects conflicts. `SpeedController` only controls speed. `DataCollector` only records events. `IntersectionManager` only orchestrates — it delegates detection to `ConflictDetector` and policy to `ISchedulingPolicy`. |
| **Open/Closed** | `IntersectionManager` is closed for modification but open for extension via `ISchedulingPolicy`. Adding `GreedyLookAheadPolicy` requires no changes to any existing class. |
| **Liskov Substitution** | `CarlaAdapter` and `CarlaSimMock` are fully substitutable implementations of `ICarlaInterface`. Any code that accepts `ICarlaInterface` works identically with both. `FIFOPolicy` and `PriorityPolicy` are substitutable implementations of `ISchedulingPolicy`. |
| **Interface Segregation** | `ICarlaInterface` covers only what agents need (vehicle state, speed, waypoints) — not the full CARLA API surface. `ISchedulingPolicy` has a single method. Agents depend only on interfaces they actually use. |
| **Dependency Inversion** | `VehicleAgent` depends on `ICarlaInterface`, not `CarlaAdapter`. `IntersectionManager` depends on `ISchedulingPolicy`, not `FIFOPolicy`. High-level agent logic is never coupled to low-level simulator or algorithm details. |

### Key Interfaces

```python
class ICarlaInterface(ABC):
    def connect(self, host, port) -> None: ...
    def spawn_vehicle(self, blueprint_id, spawn_point_index) -> str: ...
    def set_speed(self, vehicle_id, speed) -> None: ...
    def get_vehicle_state(self, vehicle_id) -> VehicleState: ...
    def tick(self) -> None: ...

class ISchedulingPolicy(ABC):
    def evaluate(self, request, table, current_time) -> Grant | Deny: ...
```

---

## 7. Edge Cases & Robustness

| Scenario | Detection | Response |
|---|---|---|
| **Late vehicle arrival** | Agent compares actual position to planned arrival each tick; delta tracked in `VehicleState.late_arrival_delta` | If delta > `LATE_ARRIVAL_THRESHOLD` (0.5s): send `ReservationCancel`, decelerate, re-request with updated trajectory |
| **Non-autonomous vehicles** | `SensorManager` detects them via LIDAR as obstacles; they cannot send requests | `IntersectionManager` reserves a conservative buffer zone around their last known position; AV agents yield |
| **Emergency vehicles** | Blueprint ID checked against `EMERGENCY_BLUEPRINTS` set | `PriorityPolicy` pre-empts existing grants — releases conflicting tiles and re-grants to emergency vehicle |
| **Manager timeout / crash** | Vehicle sets a request timeout (2 ticks); monitors for response | On timeout: treat as `DENY`, decelerate, fallback to stop-before-intersection behaviour |
| **Double reservation race** | `ReservationTable.reserve()` re-checks conflicts inside the lock after policy `evaluate()` | If race condition detected: returns synthetic `DENY` with `reason=CONFLICT` |
| **Tile expiry** | `manager.tick(current_timestep)` called each tick | `release_expired()` purges all reservations with `timestep < current_timestep`, freeing tiles for new requests |
| **Vehicle destroyed mid-reservation** | `VehicleSpawner` tracks active vehicle IDs | On destroy: `manager.on_vehicle_cleared(vehicle_id)` releases all held tiles |

---

## 8. KPI Definitions

All KPIs are evaluated per traffic density level and compared against the fixed-signal baseline.

| KPI | Definition | Unit | Target |
|---|---|---|---|
| **Mean wait time** | Average time from first `ReservationRequest` to entering intersection | seconds | < baseline at all densities |
| **P95 wait time** | 95th percentile wait time — measures worst-case tail behaviour | seconds | < 2× mean |
| **Throughput** | Vehicles clearing a managed intersection per minute | veh/min | > baseline at light and moderate density |
| **Denial rate** | Denials / (grants + denials) — indicates saturation level | % | < 15% at moderate, < 40% at heavy |
| **Cancellation rate** | Cancellations / total requests — indicates late-arrival frequency | % | < 5% |
| **Zero-collision rate** | Proportion of runs with 0 intersection collisions | % | 100% |

### Baseline Comparison Method

The same `ScenarioRunner` scenarios (identical traffic density, identical spawn points, identical seed) are run twice: once with AIM (`FIFOPolicy`) and once with a fixed-cycle traffic light controller using Webster's formula:

```
C = (1.5L + 5) / (1 - Y)

where:
  L = total lost time per cycle (assumed 2s per phase × number of phases)
  Y = sum of critical lane flow ratios (q/s for each phase)
  C = optimal cycle length in seconds
```

The delta between AIM and baseline KPIs at each density level is the primary evidence for the project's performance evaluation.

---

*Document version: 1.0 | Last updated: May 2026*
