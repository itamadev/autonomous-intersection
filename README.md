# Autonomous Intersection Manager
**Course 20973 — Workshop in Autonomous Systems Simulation**

A reservation-based multi-agent intersection management system built on SUMO + TraCI.
Vehicles negotiate passage through intersections via a tile-grid scheduling protocol,
replacing conventional traffic signals entirely.

> The project was originally scoped around CARLA; see [docs/PLAN.md](docs/PLAN.md) for the
> rationale behind switching to SUMO. `docs/SPEAKER_NOTES.md` is left as a historical record
> of the CARLA-era design review.

---

## Quick Start

SUMO installs through pip — the `eclipse-sumo` wheel ships the `sumo`, `sumo-gui` and
`netconvert` binaries, so nothing is installed system-wide.

```bash
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt

python main.py --all --repeats 3 --plots   # the full study (~3 min)
pytest                                     # 316 tests
```

Other ways to run it:

```bash
python main.py --peak-hour              # replay the busiest observed hour
python main.py --hour 8                 # replay any hour in the dataset
python main.py --gui --density light    # watch a run in the SUMO GUI
python main.py --density heavy          # one density level
python main.py --mock --all             # no simulator process (CI)
python main.py --all --duration 60      # shorter scenarios
```

Results are written to `results/` as CSV, plus PNG figures with `--plots`.

To rebuild the road network after editing the node or edge definitions:

```bash
./sumo/build_network.sh
```

---

## Results

Four traffic densities, AIM against a Webster fixed-signal baseline, 5 simulated
minutes each, 3 repetitions per point. Mean ± 1 SD; full analysis in
**[docs/RESULTS.md](docs/RESULTS.md)**.

| Density | AIM wait | Baseline wait | AIM veh/min | Baseline veh/min | AIM denials |
|---|---|---|---|---|---|
| Light (200/hr) | 0.14 ± 0.25s | 4.50 ± 0.90s | 2.0 ± 0.2 | 1.4 ± 0.6 | 3.4% |
| Moderate (500/hr) | 0.21 ± 0.07s | 4.69 ± 0.19s | 4.6 ± 0.3 | 3.0 ± 0.7 | 5.2% |
| Heavy (900/hr) | 0.38 ± 0.06s | 4.73 ± 0.11s | 8.1 ± 0.5 | 4.0 ± 1.5 | 8.6% |
| Saturated (1200/hr) | 0.57 ± 0.05s | 5.23 ± 0.16s | 9.9 ± 1.0 | 4.6 ± 1.6 | 13.1% |

At the junction's real observed peak (17:00, 1050 veh/hr) AIM moved **1.47× the
vehicles at 8.6× less delay**.

Three findings stand out:

- **AIM removes waiting rather than reducing it** — 9–31× lower mean wait, and its
  *worst case* is shorter than the baseline's *average*. A fixed signal stops
  vehicles whether or not anything conflicting is present.
- **The advantage widens with demand** — 1.42× throughput at light traffic, 2.18× at
  saturation, where the signal has hit its discharge capacity and AIM has not.
- **Zero collisions in 26 runs.** This is meaningful because AIM runs with SUMO's
  own right-of-way rules switched off; a control run with the same setup and no
  reservation protocol does collide.

---

## Project Structure

```
autonomous-intersection-manager/
├── config/
│   ├── simulation_config.yaml   # all tunable parameters
│   └── traffic_volume.csv       # observed hourly counts (for the calibrated run, plan 2.9a)
├── sumo/
│   ├── network.nod.xml          # junction definitions
│   ├── network.edg.xml          # road definitions
│   ├── network.net.xml          # built by build_network.sh
│   ├── routes.rou.xml           # vehicle type + 8 approach routes
│   ├── simulation.sumocfg       # SUMO configuration
│   └── build_network.sh         # regenerates network.net.xml
├── src/
│   ├── sim_interface/           # ISimInterface + SumoAdapter + SimMock
│   ├── agents/
│   │   ├── vehicle/             # VehicleAgent, TrajectoryPlanner, SpeedController
│   │   └── intersection/        # IntersectionManager, ConflictDetector, policies/
│   ├── protocol/                # ReservationRequest/Grant/Deny/Cancel
│   ├── state/                   # TileGrid, ReservationTable, VehicleState
│   ├── network/                 # IntersectionNetwork, SumoNetworkLoader, Router
│   └── analytics/               # DataCollector, MetricsAggregator, ScenarioRunner,
│                                # ISimulationDriver (SumoDriver / MockDriver),
│                                # kpi_plots
├── docs/                        # ARCHITECTURE.md, PLAN.md, RESULTS.md
├── tests/                       # 316 tests, 95% coverage
├── main.py
└── requirements.txt
```

---

## Architecture Principles

| Principle | Application |
|---|---|
| **Single Responsibility** | Each class has exactly one job — manager schedules, detector checks, controller drives, adapter translates |
| **Open / Closed** | Swap scheduling policies or world models without touching VehicleAgent or the runner |
| **Liskov Substitution** | SumoAdapter and SimMock are fully interchangeable; mock and live runs produce matching grant counts |
| **Interface Segregation** | ISimInterface, ISchedulingPolicy, ISimulationDriver — agents depend only on what they use |
| **Dependency Inversion** | No agent imports `traci`; all simulator access goes through ISimInterface |

The `ISimInterface` seam is what lets the entire agent layer — including the full
vehicle FSM — be tested with no simulator running. Only `test_sumo_integration.py`
needs SUMO, and it skips cleanly without it.

---

## Scheduling Policies

| Policy | Status | Description |
|---|---|---|
| `FIFOPolicy` | ✅ Implemented | First-come, first-served |
| `WebsterBaseline` | ✅ Implemented | Fixed-signal comparison baseline |
| `PriorityPolicy` | 🔧 Stub | Emergency vehicle pre-emption |
| `GreedyLookAhead` | 🔧 Planned | Throughput-optimised grant decisions |

---

## KPIs

- Mean and P95 vehicle wait time (seconds)
- Intersection throughput (vehicles/minute)
- Denial rate per traffic density
- Collisions, read from the simulator rather than inferred from the reservation table
- Comparison baseline: fixed-signal timing (Webster's method)

Every figure is reported as a mean over repeated runs with its standard deviation —
arrivals are a Poisson process, so a single run is one sample, not the answer.
