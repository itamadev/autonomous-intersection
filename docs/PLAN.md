# Development Plan — Autonomous Intersection Manager
**Course 20973 | Michal Brasal**
**Platform: SUMO + TraCI**

---

## Why SUMO + TraCI

SUMO (Simulation of Urban MObility) is a purpose-built, open-source microscopic traffic simulator. TraCI (Traffic Control Interface) is its Python API for real-time control.

| Concern | SUMO + TraCI |
|---|---|
| macOS support | ✅ `brew install sumo` — done in 1 hour |
| Setup time | ~1 hour |
| Simulation speed | Up to 100× faster than real-time |
| Purpose-fit | Traffic flow research — exactly our use case |
| Python API | `traci` (pip-installable, cross-platform) |
| Baseline support | Native TraCI traffic light control API |
| Academic acceptance | Yes — SUMO is the standard tool in traffic research |
| Implementation complexity | Low (2D microscopic traffic only) |
| Reproducibility | Easy (runs on any laptop, no GPU) |

**Verdict:** For a traffic flow KPI study comparing AIM vs. fixed-signal timing, SUMO is the better-fit tool. It is purpose-built for this class of research, runs on macOS natively, and requires no dedicated Ubuntu/GPU machine.

---

## Phase 1 — Core Logic (macOS, no simulator required) ✅ COMPLETE
> Everything in this phase runs fully on macOS using `CarlaSimMock`. No simulator server needed.

---

### 1.1 Complete the Instructor Approval Loop
- [x] Send the project proposal email to Lior Kaster
- [x] Schedule and attend the topic approval meeting
- [ ] Set up Kanban board in Trello once approved (course requirement)
- [x] Register for a mid-semester design review slot
- [x] Initialize Git repository

---

### 1.2 Finish Core Logic (Simulator-Independent) ✅ COMPLETE

These components have no simulator dependency and are fully built and tested.

- [x] **IntersectionNetwork** — fully implemented with Dijkstra routing, handoff protocol, diagnostics
  - [x] `IntersectionNetwork` — graph of `IntersectionManager` instances, vehicle registration, handoff
  - [x] `NetworkTopologyLoader` — strategy pattern: `MockTopologyLoader` (4-intersection ring) + simulator-specific loader stub
  - [x] `Router` — Dijkstra pathfinding, nearest-intersection lookup, ETA estimation
  - [x] `Topology` — directed graph with dual adjacency lists
  - [x] `IntersectionNetworkFactory` — builds full network from config in 3 steps

#### VehicleSpawner (logic layer) ✅ COMPLETE
- [x] Poisson arrival process with Exponential inter-arrival times
- [x] Round-robin cycling through 8-direction spawn configs
- [x] `reset()` for clean scenario replay

#### ScenarioRunner (orchestration) ✅ COMPLETE
- [x] Full simulation loop: spawn → tick agents → tick managers → collect data → repeat
- [x] `run_scenario()` and `run_all()` with `TrafficDensity` enum
- [x] `DataCollector.notify_*` wired into `IntersectionManager.handle_request()`
- [x] `make_scenario_runner()` factory builds from YAML config
- [x] CSV export via `ResultsExporter`

#### MetricsAggregator — reporting ✅ COMPLETE
- [x] `aggregate()` → mean/P95 wait time, denial rate, mean throughput
- [x] `ResultsExporter` → CSV export with AIM + baseline combined results
- [ ] matplotlib KPI plots: wait time distribution, throughput vs density _(deferred to Phase 2.9)_

#### Baseline (Fixed-Signal Timing) ✅ COMPLETE
- [x] `WebsterBaseline` — 4-phase fixed-signal controller using Webster's formula `C = (1.5L + 5) / (1 - Y)`
- [x] Runs through the same `ScenarioRunner` for direct comparison

---

### 1.3 Test Coverage ⚠️ PARTIAL

Aim for ≥ 80% coverage on all non-simulator code before starting SUMO integration.
**Current: 111 tests, all passing.**

| Test file | Status | What it covers |
|---|---|---|
| `test_tile_grid.py` | ❌ MISSING | tile_id ↔ coords conversion, neighbours, bounds checking |
| `test_traffic_volume_config.py` | ❌ MISSING | CSV loading, spawn_rate_at(), peak_hour(), missing hour |
| `test_intersection_network.py` | ✅ DONE (45 tests) | topology ops, Dijkstra, registry, routing, dispatch, handoff, tick, factory |
| `test_metrics_aggregator.py` | ❌ MISSING | P95 calculation, empty collector edge case, CSV export |
| `test_scenario_runner.py` | ✅ DONE (28 tests) | mock full loop, DataCollector population, baseline handler, CSV export |
| `test_vehicle_agent.py` | ❌ MISSING | on_grant(), on_deny(), send_cancel() using CarlaSimMock |
| `test_baseline.py` | ✅ DONE (18 tests) | Webster cycle calc, signal phases, grant/deny, ScenarioRunner integration |
| `test_conflict_detector.py` | ✅ DONE | conflict detection logic |
| `test_fifo_policy.py` | ✅ DONE | FIFO grant/deny, retry window |
| `test_intersection_manager.py` | ✅ DONE | request handling, tile reservation, expiry, race conditions |
| `test_reservation_table.py` | ✅ DONE | reservation CRUD, conflict queries |
| `test_vehicle_spawner.py` | ✅ DONE (20 tests) | Poisson timing, round-robin, reset, reproducibility |

**Recommendation:** write the 4 missing test files before starting SUMO work (2.10 below). They exercise pure-Python logic and require no simulator.

Run coverage report:
```bash
pytest --cov=src --cov-report=term-missing
```

---

### 1.4 Prepare the Mid-Semester Design Review ✅ COMPLETE

The design review is a simulated professional design review meeting. Prepare:

- [x] **Project Requirements doc** — covered in `ARCHITECTURE.md`
- [x] **Architecture diagram** — `design_review.pptx` + `ARCHITECTURE.md`
- [x] **Sequence diagram** — covered in presentation (`design_review.pptx`)
- [x] **Design Alternatives** — Option A (centralised, current) vs Option B (decentralised P2P) with trade-off analysis in speaker notes
- [x] **KPI definitions** — mean/P95 wait time, throughput, denial rate, baseline delta
- [x] **Challenges & Risks** — documented in `SPEAKER_NOTES.md`
- [x] **Preliminary demo** — `python main.py --mock` runs full mock simulation loop
- [x] **Timeline** — Phase 2 milestones defined below

> Note: the design review (`design_review.pptx`, `SPEAKER_NOTES.md`) was presented while the project was still scoped around CARLA. That material is left as a historical record of the presentation; this plan and `ARCHITECTURE.md` reflect the subsequent, approved switch to SUMO.

---

## What Stays the Same (zero rework from the platform switch)

All of the macOS work done in Phase 1 is fully reusable — none of it has a CARLA or SUMO dependency:

- ✅ Protocol layer: `ReservationRequest`, `ReservationGrant`, `ReservationDeny`, `ReservationCancel`
- ✅ State layer: `TileGrid`, `ReservationTable`, `VehicleState`, `TrafficVolumeConfig`
- ✅ Agent (Intersection): `IntersectionManager`, `ConflictDetector`, `FIFOPolicy`, `ISchedulingPolicy`
- ✅ Analytics: `DataCollector`, `MetricsAggregator`, `ScenarioRunner`, `ResultsExporter`
- ✅ Baseline: `WebsterBaseline`
- ✅ Network layer: `IntersectionNetwork`, `Router`, `Topology`, `IntersectionNetworkFactory`
- ✅ All 111 unit tests

---

## Component Migration Summary

| Component | Current (CarlaSimMock-era naming) | Target (SUMO) | Effort |
|---|---|---|---|
| `ICarlaInterface` | Abstract interface | Rename → `ISimInterface` (same contract) | ~30 min |
| `CarlaAdapter` | Never implemented (stubs) | `SumoAdapter` — TraCI calls | 2–3 days |
| `CarlaSimMock` | In-memory stub | Keep as-is (still used for unit tests) | 0 |
| `CarlaTopologyLoader` | Stub, never implemented | `SumoNetworkLoader` — parse `.net.xml` | 1–2 days |
| `TrajectoryPlanner` | Geometric approximation | SUMO edge/lane mapping to tile IDs | 1–2 days |
| `VehicleAgent` FSM stubs | 5 `# TODO` stubs | TraCI vehicle queries | 2–3 days |
| `VehicleSpawner` (live) | Not implemented | `traci.vehicle.add()` with route | 1 day |
| Network definition | Not built | Custom `.net.xml` 4-intersection ring | 1–2 days |

**Total new implementation work: ~8–13 days.**

---

## Phase 2 — SUMO Integration (macOS, starts now)

> Everything below runs on macOS. No Ubuntu machine or GPU needed.

---

### 2.0 Install SUMO (Day 1 — ~1 hour) ❌ NOT STARTED

```bash
brew install sumo
pip install traci sumolib
```

Smoke test:
```bash
sumo --version
python -c "import traci; print('TraCI OK')"
```

SUMO provides:
- `sumo` / `sumo-gui` — simulation executables
- `netedit` — GUI network editor
- `traci` — Python control interface (same process or socket)
- `sumolib` — Python library for reading `.net.xml` and `.rou.xml` files

---

### 2.1 Build the Intersection Network Definition (Days 1–2) ❌ NOT STARTED

Create a 4-intersection ring network in SUMO's `.net.xml` format using `netedit` or `netgenerate`.

**Network spec:**

```
      INT_NORTH
         |
INT_WEST — + — INT_EAST
         |
      INT_SOUTH
```

Each intersection: 4-way, 2-lane roads, speed limit 50 km/h.
Each inter-intersection road segment: 200m.

Files to create:
```
sumo/
  network.net.xml      — road geometry, junctions, lanes
  routes.rou.xml       — vehicle type definitions
  simulation.sumocfg   — SUMO config file pointing to above
```

**Using netgenerate** (fastest, no GUI needed):
```bash
netgenerate --grid --grid.number 2 --grid.length 200 \
            --output-file sumo/network.net.xml
```

Then edit junction IDs in `netedit` to match `INT_NORTH`, `INT_SOUTH`, etc.

---

### 2.2 Implement `SumoAdapter` (Days 2–4) ❌ NOT STARTED

`SumoAdapter` is the concrete implementation of `ISimInterface` (renamed from `ICarlaInterface`) using TraCI.

```python
# src/carla_interface/sumo_adapter.py
import traci

class SumoAdapter(ISimInterface):

    def connect(self, config_path: str) -> None:
        traci.start(["sumo", "-c", config_path])

    def disconnect(self) -> None:
        traci.close()

    def spawn_vehicle(self, vehicle_id: str, route_id: str, depart: float) -> str:
        traci.vehicle.add(vehicle_id, route_id, depart=depart, typeID="DEFAULT_VEHTYPE")
        return vehicle_id

    def destroy_vehicle(self, vehicle_id: str) -> None:
        traci.vehicle.remove(vehicle_id)

    def set_speed(self, vehicle_id: str, speed: float) -> None:
        traci.vehicle.setSpeed(vehicle_id, speed)

    def get_vehicle_state(self, vehicle_id: str) -> VehicleState:
        pos = traci.vehicle.getPosition(vehicle_id)
        speed = traci.vehicle.getSpeed(vehicle_id)
        angle = traci.vehicle.getAngle(vehicle_id)
        road_id = traci.vehicle.getRoadID(vehicle_id)
        return VehicleState(vehicle_id, x=pos[0], y=pos[1],
                            speed=speed, heading=angle, road_id=road_id)

    def get_all_vehicle_states(self) -> dict[str, VehicleState]:
        return {vid: self.get_vehicle_state(vid)
                for vid in traci.vehicle.getIDList()}

    def get_simulation_time(self) -> float:
        return traci.simulation.getTime()

    def tick(self) -> None:
        traci.simulationStep()
```

**Key TraCI calls used:**

| What | TraCI call |
|---|---|
| Add vehicle | `traci.vehicle.add(id, route, depart)` |
| Remove vehicle | `traci.vehicle.remove(id)` |
| Set speed | `traci.vehicle.setSpeed(id, speed)` |
| Get position | `traci.vehicle.getPosition(id)` → (x, y) metres |
| Get speed | `traci.vehicle.getSpeed(id)` → m/s |
| Get road | `traci.vehicle.getRoadID(id)` → edge ID string |
| Approaching junction | `traci.vehicle.getNextTLS(id)` → list of (tls_id, ..., dist) |
| Advance simulation | `traci.simulationStep()` |
| Get sim time | `traci.simulation.getTime()` → float seconds |

**Rename `ICarlaInterface` → `ISimInterface`.** Update `CarlaSimMock` to implement `ISimInterface` — no logic changes needed.

---

### 2.3 Implement `SumoNetworkLoader` (Days 3–4) ❌ NOT STARTED

Reads SUMO's `.net.xml` to build the intersection topology.

```python
import sumolib

class SumoNetworkLoader:
    def load(self, net_file: str) -> Topology:
        net = sumolib.net.readNet(net_file)
        topology = Topology()

        junctions = [n for n in net.getNodes()
                     if n.getType() == "priority"
                     and len(n.getIncoming()) >= 3]

        for j in junctions:
            x, y = j.getCoord()
            topology.add_node(j.getID(), x=x, y=y)

        for j in junctions:
            for edge in j.getOutgoing():
                dest = edge.getToNode()
                if dest in junctions:
                    length = edge.getLength()
                    topology.add_edge(j.getID(), dest.getID(),
                                      weight=length / 13.9)  # seconds at 50 km/h

        return topology
```

**Update `make_topology_loader()`** in `network/topology_loader.py` to accept `"sumo"` as a source type.

---

### 2.4 Implement `TrajectoryPlanner` with SUMO Lanes (Days 4–5) ❌ NOT STARTED

Replace the geometric approximation `_estimate_tiles()` with SUMO lane/edge data.

```python
def plan(self, vehicle_id: str, adapter: ISimInterface,
         tile_grid: TileGrid, arrival_time: float) -> list[TileTimePair]:

    # Current state
    state = adapter.get_vehicle_state(vehicle_id)
    speed = state.speed or self._config.default_speed

    # Get SUMO internal route through intersection junction
    # The junction internal edges are named ":junction_id_0_0" etc.
    route = traci.vehicle.getRoute(vehicle_id)
    junction_edges = [e for e in route if e.startswith(":")]

    pairs = []
    t = arrival_time
    dt = self._config.timestep

    for edge_id in junction_edges:
        shape = traci.lane.getShape(edge_id + "_0")  # lane 0 coordinates
        for x, y in shape:
            # Inflate vehicle bounding box by 0.3m safety buffer
            for dx in (-0.3, 0, 0.3):
                for dy in (-0.3, 0, 0.3):
                    tid = tile_grid.tile_id_from_xy(x + dx, y + dy)
                    if tid is not None:
                        pairs.append(TileTimePair(tile_id=tid, timestep=round(t, 3)))
        t += dt

    return sorted(set(pairs), key=lambda p: p.timestep)
```

---

### 2.5 Implement `VehicleAgent` FSM Stubs (Days 5–7) ❌ NOT STARTED

Five TODO stubs in `vehicle_agent.py`, all implementable via TraCI through `ISimInterface`.

#### `_handle_idle()` — detect approaching intersection
```python
def _handle_idle(self, state: VehicleState, sim_time: float) -> None:
    tls_list = traci.vehicle.getNextTLS(self._vehicle_id)
    if not tls_list:
        return
    tls_id, _, dist, _ = tls_list[0]
    if dist < self._config.approach_distance_m:
        self._target_manager_id = self._resolve_manager(tls_id)
        trajectory = self._planner.plan(...)
        self._send_request(trajectory, sim_time)
        self._state = AgentState.REQUESTING
```

#### `_follow_grant()` — execute speed profile
```python
def _follow_grant(self, sim_time: float) -> None:
    elapsed_ticks = int((sim_time - self._grant.confirmed_arrival_time)
                        / self._config.timestep)
    if 0 <= elapsed_ticks < len(self._grant.speed_profile):
        target = self._grant.speed_profile[elapsed_ticks]
        self._adapter.set_speed(self._vehicle_id, target)
```

#### `_handle_denial()` — decelerate and retry
```python
def _handle_denial(self, sim_time: float) -> None:
    if sim_time >= self._deny.earliest_retry_time:
        self._state = AgentState.IDLE  # triggers re-request next tick
    else:
        # Decelerate proportionally to time remaining
        self._adapter.set_speed(self._vehicle_id,
                                max(0.0, self._current_speed - 1.0))
```

#### `_check_late_arrival()` — cancel if trajectory drifted
```python
def _check_late_arrival(self, state: VehicleState, sim_time: float) -> None:
    projected = self._grant.confirmed_arrival_time
    delta = abs(sim_time - projected)
    if delta > self._config.late_arrival_threshold_s:
        self._send_cancel()
        self._state = AgentState.IDLE
```

#### `_check_cleared()` — detect when vehicle exits junction
```python
def _check_cleared(self, state: VehicleState) -> None:
    # SUMO internal edges start with ":"
    # Once the vehicle is on a non-internal edge, it has cleared
    if not state.road_id.startswith(":"):
        self._manager.on_vehicle_cleared(self._vehicle_id)
        self._state = AgentState.IDLE
```

---

### 2.6 Wire `VehicleSpawner` to TraCI (Days 7–8) ❌ NOT STARTED

```python
def _do_spawn(self, adapter: ISimInterface, config: SpawnConfig,
              sim_time: float) -> str:
    vehicle_id = f"veh_{self._counter}"
    self._counter += 1
    route_id = config.route_id       # defined in routes.rou.xml
    adapter.spawn_vehicle(vehicle_id, route_id, depart=sim_time)
    return vehicle_id
```

Define 8 routes in `sumo/routes.rou.xml` (N→S, N→E, N→W, S→N, etc.) matching the ring topology.

---

### 2.7 Single-Intersection Integration Test (Days 8–9) ❌ NOT STARTED

Before scaling to the full network:

1. Spawn one `IntersectionManager` at junction `INT_NORTH`
2. Spawn 5 vehicles approaching from different directions
3. Run `traci.simulationStep()` loop for 120 simulated seconds
4. Verify no vehicle occupies the same tile at the same timestep
5. Verify `DataCollector` records grants, wait times, and throughput

```bash
python main.py --sumo --density light --single-intersection
```

---

### 2.8 Full Scenario Runs & KPI Collection (Days 10–12) ❌ NOT STARTED

Run the complete experiment grid:

| Density | Policy | Duration |
|---|---|---|
| Light (200 veh/hr) | AIM (FIFO) | 5 min |
| Moderate (500 veh/hr) | AIM (FIFO) | 5 min |
| Heavy (900 veh/hr) | AIM (FIFO) | 5 min |
| Saturated (1200 veh/hr) | AIM (FIFO) | 5 min |
| Light → Saturated | Baseline (WebsterBaseline) | 5 min each |

SUMO advantage: each 5-minute scenario runs in **under 10 seconds** wall-clock time (100× speed factor). The entire experiment grid completes in ~2 minutes.

```bash
python main.py --all          # AIM across all densities + baseline
```

Collect per run:
- Mean and P95 wait time
- Vehicles/minute throughput
- Denial rate
- Zero-collision verification (via `ReservationTable` — no tile overlap)

---

### 2.9 Analysis & Insights (Days 12–14) ❌ NOT STARTED

Add matplotlib plots to `MetricsAggregator` (currently deferred):

```python
def plot_wait_times(self, aim: ScenarioMetrics, baseline: ScenarioMetrics) -> None: ...
def plot_throughput(self, aim: ScenarioMetrics, baseline: ScenarioMetrics) -> None: ...
def plot_denial_rate(self, aim: ScenarioMetrics) -> None: ...
```

Output to `results/`:
```
results/
  aim_results.csv
  baseline_results.csv
  wait_time_comparison.png
  throughput_comparison.png
  denial_rate_by_density.png
```

Key analysis questions:
- At what traffic density does AIM outperform fixed-signal timing most significantly?
- At what density does the denial rate spike? (indicates saturation point of the protocol)
- What is the throughput improvement at peak hour (17:00 → 1050 veh/hr from the CSV)?
- Does the mean wait time scale linearly or sub-linearly with traffic density under AIM?

---

### 2.10 Write the 4 Missing Unit Tests (can be done any time) ❌ NOT STARTED

These are pure-Python and require no simulator:

```
tests/test_tile_grid.py
tests/test_traffic_volume_config.py
tests/test_metrics_aggregator.py
tests/test_vehicle_agent.py
```

Target: bring total test count to ~150 and coverage to ≥ 85%.

---

### 2.11 Final Submission — August 31

- [ ] **Design document** — update `ARCHITECTURE.md` with final component map
- [ ] **README** — install, configure, run (`python main.py --all`)
- [ ] **Code** — clean, SOLID-compliant, all tests passing
- [ ] **Results folder** — all KPI plots and CSVs
- [ ] **Schedule 15–30 min presentation** with Lior Kaster

---

## Summary Timeline

```
May               ✅  Email sent, approval meeting, Git repo initialized
May - June        ✅  Phase 1.2 core logic complete, 111 tests passing
Mid-semester      ✅  Design review done (design_review.pptx + SPEAKER_NOTES.md)
July 6            ✅  Approval received to switch platform to SUMO + TraCI
July (now)        →  Install SUMO, build network definition (2.0–2.1)
July              →  SumoAdapter + SumoNetworkLoader (2.2–2.3)
July              →  TrajectoryPlanner + VehicleAgent FSM (2.4–2.5)
July              →  VehicleSpawner + single-intersection test (2.6–2.7)
July - August     →  Full scenario runs + analysis + plots (2.8–2.9)
August            →  Missing unit tests + cleanup (2.10)
August            →  Buffer, documentation, final write-up
August 31         →  Final submission deadline
```

---

## What Can Be Done on macOS

| Task | macOS + SUMO |
|---|---|
| Protocol layer (all 4 message types) | ✅ |
| ReservationTable + ConflictDetector | ✅ |
| FIFOPolicy + IntersectionManager | ✅ |
| All 111 unit tests | ✅ |
| IntersectionNetwork logic | ✅ |
| ScenarioRunner skeleton | ✅ |
| MetricsAggregator + plots | ✅ |
| Design review preparation | ✅ |
| SumoAdapter (live TraCI API) | ✅ |
| TrajectoryPlanner (SUMO lanes) | ✅ |
| VehicleAgent tick loop (full) | ✅ |
| VehicleSpawner (live) | ✅ |
| Full scenario runs + KPI collection | ✅ |

No Ubuntu/Windows machine or GPU is required at any stage of this plan.
