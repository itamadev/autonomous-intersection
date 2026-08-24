# Autonomous Intersection Manager
**Course 20973 — Workshop in Autonomous Systems Simulation**

A reservation-based multi-agent intersection management system built on SUMO + TraCI.
Vehicles negotiate passage through intersections via a tile-grid scheduling protocol,
replacing conventional traffic signals entirely.

> The project was originally scoped around CARLA; [docs/PROJECT_REPORT.md](docs/PROJECT_REPORT.md)
> §2.4 gives the rationale for switching to SUMO. `docs/SPEAKER_NOTES.md` is left as a
> historical record of the CARLA-era design review.

---

## Quick Start

**Requires Python 3.11 or newer** (the floor matplotlib sets; tested on 3.12 and 3.14).
`requirements.txt` is the complete dependency list — SUMO included. The `eclipse-sumo`
wheel ships the `sumo`, `sumo-gui` and `netconvert` binaries, so nothing is installed
system-wide and no `SUMO_HOME` is needed.

```bash
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt

python main.py --all --repeats 3 --plots   # the full study (~3 min)
pytest                                     # 565 tests
```

Run commands from the repository root: paths in `config/simulation_config.yaml` are
relative to it. A path that is wrong or a network that was never built is reported by
name, with the fix, before anything starts.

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

To watch the protocol work, at one junction, with no simulator process:

```bash
python scripts/visualize.py                        # INT_01, moderate demand
python scripts/visualize.py --intersection INT_03  # any junction in the ring
python scripts/visualize.py --density heavy --speed 0.5
```

`TAB` and `[` `]` move between junctions while it runs, and `1`–`4` jump straight
to one; `SPACE` pauses and the arrow keys change speed.

The window shows the junction being managed and, in the panel, where it sits in
the network — read from the `network:` section of `config/simulation_config.yaml`,
so editing it changes what you see, and without assuming the junctions sit on a
square. `sumo/network.net.xml` drives live SUMO runs and is a separate copy of
the same layout; if the two disagree the visualiser says so on startup and names
the junctions, since `./sumo/build_network.sh` is what puts them back in step. Every grant on screen comes from the same `IntersectionManager` the study
uses; demand is scaled up so the junction stays busy to watch, so nothing
measured comes from here.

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
| Light (200/hr) | 0.14 ± 0.25s | 4.06 ± 0.13s | 2.1 ± 0.2 | 1.1 ± 0.2 | 3.4% |
| Moderate (500/hr) | 0.23 ± 0.07s | 6.16 ± 1.20s | 4.5 ± 0.3 | 2.7 ± 1.1 | 5.3% |
| Heavy (900/hr) | 0.38 ± 0.00s | 5.55 ± 0.11s | 8.0 ± 0.4 | 4.4 ± 1.1 | 8.8% |
| Saturated (1200/hr) | 0.59 ± 0.08s | 5.55 ± 0.39s | 9.8 ± 1.0 | 3.0 ± 1.0 | 13.5% |

At the junction's real observed peak (17:00, 1050 veh/hr) AIM moved **1.89× the
vehicles at 9.9× less delay**.

Three findings stand out:

- **AIM removes waiting rather than reducing it** — 10–28× lower mean wait, and at
  every demand level its *worst case* is shorter than the baseline's *average*. A
  fixed signal stops vehicles whether or not anything conflicting is present, so a
  sixfold rise in demand raises its mean wait by only about half.
- **The gap is widest at saturation** — 3.3× throughput. Past its capacity the
  signal does not plateau but degrades, as queues block the junction.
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
│   ├── config/                  # SimulationConfig — validated YAML access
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
├── docs/                        # PROJECT_REPORT.md, ARCHITECTURE.md, RESULTS.md
├── tests/                       # 565 tests, 96% coverage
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
| `FIFOPolicy` | ✅ Implemented | First-come, first-served — the policy the study measures |
| `PriorityPolicy` | ✅ Implemented | Emergency traffic pre-empts reservations held by ordinary vehicles that have not yet entered the junction |
| `WebsterBaseline` | ✅ Implemented | Fixed-signal comparison baseline |

Select one with `scheduling.policy` in `config/simulation_config.yaml`. Emergency
traffic appears only when `vehicle.emergency_share` is above zero, so the headline
comparison is unaffected by the feature existing.

---

## KPIs

- Mean and P95 vehicle wait time (seconds)
- Intersection throughput (vehicles/minute)
- Denial rate per traffic density
- Collisions, read from the simulator rather than inferred from the reservation table
- Comparison baseline: fixed-signal timing (Webster's method)

Every figure is reported as a mean over repeated runs with its standard deviation —
arrivals are a Poisson process, so a single run is one sample, not the answer.
