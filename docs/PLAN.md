# Development Plan — Autonomous Intersection Manager
**Course 20973 | Michal Brasal**

---

## Phase 1 — Before Moving to Ubuntu/Windows (macOS)
> Everything in this phase runs fully on macOS using CarlaSimMock. No CARLA server needed.

---

### 1.1 Complete the Instructor Approval Loop
- [X] Send the project proposal email to Lior Kaster
- [x] Schedule and attend the topic approval meeting
- [ ] Set up Kanban board in Trello once approved (course requirement)
- [x] Register for a mid-semester design review slot
- [x] Initialize Git repository
---

### 1.2 Finish Core Logic (No CARLA Required) ✅ COMPLETE

These components have no CARLA dependency and can be fully built and tested now.

- [x] **IntersectionNetwork** — fully implemented with Dijkstra routing, handoff protocol, diagnostics
  - [x] `IntersectionNetwork` — graph of `IntersectionManager` instances, vehicle registration, handoff
  - [x] `NetworkTopologyLoader` — strategy pattern: `MockTopologyLoader` (4-intersection ring) + `CarlaTopologyLoader` stub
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

### 1.3 Expand Test Coverage

Aim for ≥ 80% coverage on all non-CARLA code before touching the simulator.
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

---

### 1.5 Set Up the Ubuntu/Windows Machine

Do this in parallel with 1.2-1.4 so you're not blocked when you switch.

- [ ] Install Ubuntu 20.04 / 22.04 (or Windows 10/11)
- [ ] Download CARLA 0.9.15 from [carla.org/get-started](https://carla.org/get-started)
- [ ] Install CARLA Python package: `pip install carla==0.9.15`
- [ ] Smoke test: run `./CarlaUE4.sh` and connect with the official `manual_control.py` example
- [ ] Clone your project repo onto the Ubuntu/Windows machine
- [ ] Run `pytest` — all 21 tests should pass immediately (no CARLA needed)
- [ ] Run `python main.py --mock` — should print ready message without errors

---

## Phase 2 — After Moving to Ubuntu/Windows
> CARLA server available. Fill in the TODOs and wire up the live simulation.

---

### 2.1 Implement CarlaAdapter (Week 1 on Ubuntu/Windows) ❌ NOT STARTED

Fill in every `raise NotImplementedError` in `carla_adapter.py` (5 stubs remaining):

```
spawn_vehicle()       → blueprint lookup + world.spawn_actor()
destroy_vehicle()     → actor.destroy()
set_speed()           → apply_control() with throttle/brake PID or target velocity
set_waypoint()        → CARLA navigation target
get_vehicle_state()   → actor.get_transform() + actor.get_velocity()
tick()                → world.tick() (already stubbed)
```

Test strategy: after each method, verify it works with a simple standalone script
before integrating with agents. Keep the existing unit tests passing throughout.

---

### 2.2 Implement TrajectoryPlanner with CARLA Waypoints (Week 1-2) ❌ NOT STARTED

Replace `_estimate_tiles()` geometric approximation with real CARLA waypoint tracing:

```python
# Get the path through the intersection
waypoints = world.get_map().get_waypoint(vehicle_location)
path = waypoints.next_until_lane_end(step_distance=0.5)

# Map each waypoint to a tile_id in TileGrid
for wp in path:
    row = int((wp.transform.location.y - intersection_origin.y) / tile_size)
    col = int((wp.transform.location.x - intersection_origin.x) / tile_size)
    tile_id = tile_grid.tile_id(row, col)
```

Also implement `arrival_timestep()` using actual distance from CARLA's map.
Add a safety buffer: inflate the vehicle bounding box by 0.3m on each side.

---

### 2.3 Wire Up VehicleAgent Tick Loop (Week 2) ❌ NOT STARTED

Implement the five `# TODO` stubs in `vehicle_agent.py`:

- `_handle_idle()` — detect intersection within `APPROACH_DISTANCE_M` using CARLA waypoints
- `_follow_grant()` — index into `speed_profile` by ticks elapsed since grant timestamp
- `_handle_denial()` — retry request when `earliest_retry_time` is reached
- `_check_late_arrival()` — compare actual position to planned arrival; cancel + re-request if delta > threshold
- `_check_cleared()` — detect when vehicle's waypoint exits the intersection bounding box; call `manager.on_vehicle_cleared()`

**Test approach:** Run a single vehicle in CARLA Town05 toward a single managed intersection. Verify the full request → grant → traverse → clear cycle completes without errors before scaling up.

---

### 2.4 Single-Intersection Integration Test (Week 2-3) ❌ NOT STARTED

Before wiring up the network:

1. Spawn one `IntersectionManager` at Town05's central 4-way intersection
2. Spawn 5 vehicles approaching from different lanes
3. Verify no collisions occur inside the intersection
4. Verify `DataCollector` records grants, wait times, and throughput correctly
5. Print a `MetricsAggregator` summary to confirm the data pipeline works end-to-end

This is your first real validation that the protocol works in a live environment.

---

### 2.5 Multi-Intersection Network (Week 3) ❌ NOT STARTED

- Implement `NetworkTopologyLoader` using CARLA's waypoint graph to identify all 4-way intersections in Town05
- Initialise one `IntersectionManager` per intersection
- Wire vehicles to query the correct manager based on their upcoming waypoint
- Test with 20+ vehicles and verify the network handles handoffs correctly (vehicle exits one intersection and is tracked by the next)

---

### 2.6 Baseline Implementation (Week 3-4) ⚠️ PARTIAL (mock-mode only)

Implement the fixed-signal timing baseline:

- [x] Fixed cycle controller using Webster's formula — `WebsterBaseline` is done
- [x] Runs through the same `ScenarioRunner`, results exported to CSV
- [ ] Run in live CARLA environment (Town05) with real traffic density levels
- [ ] Store and compare results against live AIM runs

---

### 2.7 VehicleSpawner — CARLA Integration (Week 4) ❌ NOT STARTED

- Connect `VehicleSpawner` to `CarlaAdapter.spawn_vehicle()`
- Use `TrafficVolumeConfig` to set spawn rates per scenario density
- Randomise spawn points around the map boundary
- Assign each spawned vehicle a `VehicleAgent` and register it with the simulation loop

---

### 2.8 Full Scenario Runs & KPI Collection (Week 5-6) ❌ NOT STARTED

Run the complete experiment grid:

| Density | Policy | Duration |
|---|---|---|
| Light (200 veh/hr) | AIM (FIFO) | 5 min |
| Moderate (500 veh/hr) | AIM (FIFO) | 5 min |
| Heavy (900 veh/hr) | AIM (FIFO) | 5 min |
| Saturated (1200 veh/hr) | AIM (FIFO) | 5 min |
| Light → Saturated | Baseline (fixed-signal) | 5 min each |

Collect for each run:
- Mean and P95 wait time
- Vehicles/minute throughput
- Denial rate
- Zero-collision verification

Export all results to CSV and generate comparison plots with matplotlib.

---

### 2.9 Analysis & Insights (Week 6-7) ❌ NOT STARTED

This is the part you'll enjoy — you love data analysis. Key questions to answer:

- At what traffic density does AIM outperform fixed-signal timing most significantly?
- At what density does the denial rate spike? (indicates saturation point of the protocol)
- What is the throughput improvement at peak hour (17:00 → 1050 veh/hr from the CSV)?
- Does the mean wait time scale linearly or sub-linearly with traffic density under AIM?

Produce a final `results/` folder with:
- `aim_results.csv`, `baseline_results.csv`
- `wait_time_comparison.png`
- `throughput_comparison.png`
- `denial_rate_by_density.png`

---

### 2.10 Final Submission — August 31

- [ ] **Design document** — architecture, components, scenarios, KPIs, alternatives analysis
- [ ] **README** — how to install, configure, and run (both mock and live CARLA modes)
- [ ] **Code** — clean, documented, SOLID-compliant
- [ ] **Results folder** — all KPI plots and CSVs
- [ ] **Schedule 15-30 min presentation** with Lior Kaster

---

## Summary Timeline

```
May               ✅  Email sent, approval meeting, Git repo initialized
May - June        ✅  Phase 1.2 core logic complete, 111 tests passing
Mid-semester      ✅  Design review done (design_review.pptx + SPEAKER_NOTES.md)
Now (July 2026)   ⚠️  Phase 1.5 (Ubuntu/CARLA setup) still pending — BLOCKER for Phase 2
July - August     →   Phase 2.1 - 2.6 (CarlaAdapter → baseline in CARLA) — START ASAP
August            →   Phase 2.7 - 2.9 (full runs, analysis, plots)
August 31         →   Final submission deadline
```

**⚠️ Current blocker:** Ubuntu/Windows machine with CARLA not yet set up (Phase 1.5).
All Phase 2 work is blocked until CARLA is running. Set this up immediately to stay on track.

---

## What Can Be Done on macOS vs. What Needs Ubuntu/Windows

| Task | macOS | Ubuntu/Windows |
|---|---|---|
| Protocol layer (all 4 message types) | ✅ | ✅ |
| ReservationTable + ConflictDetector | ✅ | ✅ |
| FIFOPolicy + IntersectionManager | ✅ | ✅ |
| All 21 unit tests | ✅ | ✅ |
| IntersectionNetwork logic | ✅ | ✅ |
| ScenarioRunner skeleton | ✅ | ✅ |
| MetricsAggregator + plots | ✅ | ✅ |
| Design review preparation | ✅ | ✅ |
| CarlaAdapter (live API) | ❌ | ✅ |
| TrajectoryPlanner (CARLA waypoints) | ❌ | ✅ |
| VehicleAgent tick loop (full) | ❌ | ✅ |
| VehicleSpawner (live) | ❌ | ✅ |
| Full scenario runs + KPI collection | ❌ | ✅ |
