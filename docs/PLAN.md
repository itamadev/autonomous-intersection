# Development Plan — Autonomous Intersection Manager
**Course 20973 | Michal Brasal**
**Platform: SUMO + TraCI**

---

## Why SUMO + TraCI

SUMO (Simulation of Urban MObility) is a purpose-built, open-source microscopic traffic simulator. TraCI (Traffic Control Interface) is its Python API for real-time control.

| Concern | SUMO + TraCI |
|---|---|
| macOS support | ✅ `pip install eclipse-sumo` — binaries ship in the wheel |
| Setup time | minutes (measured) |
| Simulation speed | ~75× faster than real-time (measured) |
| Purpose-fit | Traffic flow research — exactly our use case |
| Python API | `traci` (pip-installable, cross-platform) |
| Baseline support | Native TraCI traffic light control API |
| Academic acceptance | Yes — SUMO is the standard tool in traffic research |
| Implementation complexity | Low (2D microscopic traffic only) |
| Reproducibility | Easy (runs on any laptop, no GPU) |

**Verdict:** For a traffic flow KPI study comparing AIM vs. fixed-signal timing, SUMO is the better-fit tool. It is purpose-built for this class of research, runs on macOS natively, and requires no dedicated Ubuntu/GPU machine.

---

## Phase 1 — Core Logic (macOS, no simulator required) ✅ COMPLETE
> Everything in this phase runs fully on macOS using `SimMock`. No simulator process needed.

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
  - [x] `NetworkTopologyLoader` — strategy pattern: `MockTopologyLoader` (4-intersection ring) + `SumoNetworkLoader`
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
- [x] `summarise()` → mean ± SD across repeated runs
- [x] `ResultsExporter` → CSV export with AIM + baseline combined results
- [x] `total_collisions` — safety KPI read from the simulator
- [x] matplotlib KPI plots — `src/analytics/kpi_plots.py`

#### Baseline (Fixed-Signal Timing) ✅ COMPLETE
- [x] `WebsterBaseline` — 4-phase fixed-signal controller using Webster's formula `C = (1.5L + 5) / (1 - Y)`
- [x] Runs through the same `ScenarioRunner` for direct comparison

---

### 1.3 Test Coverage ✅ COMPLETE

Target was ≥ 80% on all non-simulator code.
**Current: 316 tests passing, 95% statement coverage.**

| Test file | Status | What it covers |
|---|---|---|
| `test_tile_grid.py` | ✅ DONE (21 tests) | index arithmetic, neighbours, bounds, world-coordinate mapping |
| `test_traffic_volume_config.py` | ✅ DONE (12 tests) | CSV loading, spawn_rate_at(), peak_hour, missing hour |
| `test_intersection_network.py` | ✅ DONE (45 tests) | topology ops, Dijkstra, registry, routing, dispatch, handoff, tick, factory |
| `test_metrics_aggregator.py` | ✅ DONE (18 tests) | wait-time measurement, P95, collisions, aggregation, reset |
| `test_scenario_runner.py` | ✅ DONE (28 tests) | mock full loop, DataCollector population, baseline handler, CSV export |
| `test_vehicle_agent.py` | ✅ DONE (26 tests) | full FSM: stop-line enforcement, grant following, denial, clearance, late arrival |
| `test_trajectory_planner.py` | ✅ DONE (24 tests) | path sweeping, arrival tolerance, kinematic arrival prediction |
| `test_simulation_driver.py` | ✅ DONE (26 tests) | SumoDriver and MockDriver strategies, braking law |
| `test_world_state_provider.py` | ✅ DONE (15 tests) | caching, protocol-state carry-over across refresh |
| `test_sumo_integration.py` | ✅ DONE (32 tests) | SumoNetworkLoader + SumoAdapter against a live SUMO process |
| `test_calibrated_and_repeats.py` | ✅ DONE (31 tests) | calibrated-hour runs, repeat statistics, summary export, KPI figures |
| `test_baseline.py` | ✅ DONE (10 tests) | Webster cycle calc, signal phases, grant/deny, ScenarioRunner integration |
| `test_conflict_detector.py` | ✅ DONE | conflict detection logic |
| `test_fifo_policy.py` | ✅ DONE | FIFO grant/deny, retry window |
| `test_intersection_manager.py` | ✅ DONE | request handling, tile reservation, expiry, race conditions |
| `test_reservation_table.py` | ✅ DONE | reservation CRUD, conflict queries |
| `test_vehicle_spawner.py` | ✅ DONE (20 tests) | Poisson timing, round-robin, reset, reproducibility |

Only `test_sumo_integration.py` needs SUMO installed; it skips cleanly without it, so
the rest of the suite runs anywhere.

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
- ✅ The entire unit-test suite — it depends on `ISimInterface`, not on any simulator

---

## Component Migration — Delivered

| Component | Before | Now | Status |
|---|---|---|---|
| `ICarlaInterface` | Abstract CARLA interface | `ISimInterface` — simulator-agnostic contract | ✅ |
| `CarlaAdapter` | Stubs, never implemented | Deleted; replaced by `SumoAdapter` over TraCI | ✅ |
| `CarlaSimMock` | In-memory stub | `SimMock` — same role, injectable junction geometry | ✅ |
| `CarlaTopologyLoader` | Stub, never implemented | `SumoNetworkLoader` — parses `.net.xml` via sumolib | ✅ |
| `TrajectoryPlanner` | Straight-line tile guess | Sweeps the real junction path with a safety envelope | ✅ |
| `VehicleAgent` FSM | 5 `# TODO` stubs | Fully implemented against `ISimInterface` | ✅ |
| `VehicleSpawner` (live) | Not implemented | Spawns through the interface into SUMO | ✅ |
| Network definition | Not built | `sumo/` — nodes, edges, routes, config, build script | ✅ |
| — | — | `ISimulationDriver` — new seam for world-model differences | ✅ |
| — | — | Collision KPI read from the simulator | ✅ |

The package was renamed `src/carla_interface/` → `src/sim_interface/` throughout.

---

## Phase 2 — SUMO Integration ✅ COMPLETE

> Everything runs on macOS. No Ubuntu machine or GPU needed.

### 2.0 Install SUMO ✅

Installed via pip rather than Homebrew — the `eclipse-sumo` wheel ships the
`sumo`, `sumo-gui`, `netconvert` and `netedit` binaries, so the whole toolchain
lives in the project venv and needs no system-level install:

```bash
pip install -r requirements.txt      # eclipse-sumo, traci, sumolib
```

### 2.1 Intersection Network Definition ✅

`sumo/network.nod.xml` and `sumo/network.edg.xml` define the 4-intersection ring;
`sumo/build_network.sh` runs `netconvert` over them to produce `network.net.xml`.
Hand-written node/edge files were used instead of `netgenerate --grid` so junction
ids and coordinates match `MockTopologyLoader` exactly — a generated grid would have
renamed and re-positioned every junction.

### 2.2 `SumoAdapter` ✅

Implements `ISimInterface` over TraCI. Every vehicle is *subscribed* on insertion and
the whole world is read back in one call per tick, rather than one round-trip per
vehicle per variable — this is what keeps a 5-minute scenario at seconds of wall-clock.

### 2.3 `SumoNetworkLoader` ✅

Reads junctions and roads from `.net.xml` with `sumolib`. Identifies managed
intersections by incoming-edge count rather than hard-coded ids, so it still works if
the network is regenerated with more intersections.

### 2.4 `TrajectoryPlanner` with SUMO Lanes ✅

Sweeps the internal junction lane shape SUMO reports, so turns follow their real arc.
Inflates laterally by half the vehicle width plus a margin, holds each tile for as long
as the body covers it, and pads the window by the late-arrival tolerance.

### 2.5 `VehicleAgent` FSM ✅

All five stubs implemented against `ISimInterface` — the agent never imports `traci`,
so the same FSM runs unchanged against `SimMock` and live SUMO. Includes stop-line
enforcement, which is what makes the protocol a safety mechanism rather than advice.

### 2.6 `VehicleSpawner` on TraCI ✅

Spawns through the interface; spawn index N maps to route `approach_N` in SUMO and to
the matching entry coordinate in the mock.

### 2.7 Integration Verification ✅

Full protocol cycle confirmed on live SUMO: IDLE → GRANTED → CLEARING → IDLE across
both intersections of a route, with late-arrival deltas of 0.01–0.04s (vehicles hitting
their reserved slots almost exactly).

**Zero-collision verification.** A control run — same network, same speed mode, no
reservation protocol — produces junction collisions at saturated density. The same run
under AIM produces none. That is what makes the zero-collision result meaningful rather
than an artefact of the simulator's own safety rules.

### 2.8 Full Scenario Runs & KPI Collection ✅

```bash
python main.py --all          # AIM + Webster across all 4 densities
```

The complete grid — 8 scenarios of 5 simulated minutes — runs in about 60 seconds of
wall-clock time (~75× real-time). Results:

| Density | AIM mean wait | Baseline mean wait | AIM veh/min | Baseline veh/min | AIM denials |
|---|---|---|---|---|---|
| Light | 0.00s | 4.64s | 2.2 | 1.9 | 0.0% |
| Moderate | 0.25s | 4.80s | 4.9 | 2.3 | 7.2% |
| Heavy | 0.39s | 5.02s | 8.1 | 4.2 | 9.8% |
| Saturated | 0.53s | 5.57s | 10.1 | 5.4 | 12.3% |

Zero collisions in every run. Output written to `results/aim_results.csv`,
`results/baseline_results.csv` and `results/comparison.csv`.

### 2.9 Analysis, Calibrated Run & Plots ✅ COMPLETE

Written up in [RESULTS.md](RESULTS.md).

#### 2.9a Calibrated peak-hour run ✅
- [x] `ScenarioRunner.run_calibrated_scenario(hour, ...)` sources the spawn rate
      from `TrafficVolumeConfig.spawn_rate_at(hour)` instead of `DENSITY_SPAWN_RATES`
- [x] `--hour N` and `--peak-hour` on `main.py`
- [x] AIM and baseline at 17:00 (1050 veh/hr) → `results/peak_hour_results.csv`

Result: **8.9 vs 6.1 veh/min (1.46×) at 0.57s vs 4.86s mean wait.** The
real-traffic claim is now exercised rather than asserted.

#### 2.9b Repeat runs ✅
- [x] `run_repeated()` runs each scenario with seeds 42..42+n and returns a
      `ScenarioSummary` carrying mean and SD; `--repeats N` on `main.py`
- [x] All reported figures are now mean ± 1 SD over 3 runs

#### 2.9c Plots ✅
- [x] `src/analytics/kpi_plots.py` — four figures into `results/`:
      wait time, throughput, P95 wait, denial rate
- [x] Palette validated for colour-vision deficiency and contrast before use;
      error bars clipped at zero, since none of these KPIs can be negative

#### 2.9d Write-up ✅
[RESULTS.md](RESULTS.md) covers the headline table, the analysis, the
peak-hour replay, and a threats-to-validity section. Findings:

- AIM cuts mean wait **8–32×** and its *worst case* beats the baseline's *average*.
  Most of the delay a signal imposes is not caused by traffic.
- The throughput advantage **widens with demand**, 1.43× → 2.15×.
- Denial rate rises monotonically to 13.1% but does not approach a ceiling — at
  high demand the binding constraint is road capacity, not the scheduler.
- **Zero collisions in 26 runs**, with the simulator's right-of-way disabled; a
  control run without the protocol does collide.
- The saturated baseline never reaches steady state (occupancy grows 16 → 49
  vehicles), so its measured throughput overstates what it can sustain.

### 2.10 Missing Unit Tests ✅

All four written, plus five further files covering the new SUMO components.
316 tests, 95% coverage.

---

### 2.11 Final Submission — August 31

- [x] **Design document** — `ARCHITECTURE.md` (design) + `RESULTS.md` (evaluation)
- [x] **README** — install, configure, run
- [x] **Code** — clean, SOLID-compliant, 316 tests passing at 95% coverage
- [x] **Results folder** — all CSVs and the four KPI figures
- [x] **Real-traffic claim** — exercised by the calibrated peak-hour run (2.9a)
- [ ] **Presentation deck** — `design_review.pptx` is CARLA-era. The final presentation
      needs SUMO material: architecture, the platform-switch rationale, and the results
- [ ] **Schedule 15–30 min presentation** with Lior Kaster
- [ ] **Kanban board** — still outstanding from 1.1

---

## Summary Timeline

```
May               ✅  Email sent, approval meeting, Git repo initialized
May - June        ✅  Phase 1.2 core logic complete
Mid-semester      ✅  Design review done (design_review.pptx + SPEAKER_NOTES.md)
July 6            ✅  Approval received to switch platform to SUMO + TraCI
July 31           ✅  Phase 2 complete — SUMO integration running end to end,
                      full KPI grid collected
August 11         ✅  Phase 2.9 complete — calibrated peak-hour run, 3x repeats
                      with variance, four KPI figures, RESULTS.md write-up
August            →   SUMO presentation deck, Kanban board
August 31         →   Final submission deadline
```

**Current state:** the study is complete. The system runs the full experiment on live
SUMO, reports every figure as a mean over repeated runs with its spread, replays real
observed peak-hour demand, and the findings are written up in
[RESULTS.md](RESULTS.md). No implementation work remains — what is left is the
presentation deck and the course's Kanban-board requirement.

---

## Everything Runs on macOS

| Task | Status |
|---|---|
| Protocol layer (all 4 message types) | ✅ |
| ReservationTable + ConflictDetector | ✅ |
| FIFOPolicy + IntersectionManager | ✅ |
| Full test suite (316 tests, 95% coverage) | ✅ |
| IntersectionNetwork logic | ✅ |
| ScenarioRunner | ✅ |
| MetricsAggregator | ✅ |
| SumoAdapter (live TraCI) | ✅ |
| SumoNetworkLoader (`.net.xml`) | ✅ |
| TrajectoryPlanner (SUMO lane geometry) | ✅ |
| VehicleAgent FSM (full) | ✅ |
| VehicleSpawner (live) | ✅ |
| Full scenario runs + KPI collection | ✅ |
| KPI plots | ⬜ remaining (2.9) |

No Ubuntu/Windows machine or GPU is required at any stage, and SUMO installs into the
project venv through pip — nothing is installed system-wide.
