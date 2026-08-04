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

python main.py --all          # full experiment grid on live SUMO (~60s)
pytest                        # 285 tests
```

Other ways to run it:

```bash
python main.py --gui --density light    # watch a run in the SUMO GUI
python main.py --density heavy          # one density level
python main.py --mock --all             # no simulator process (CI)
python main.py --all --duration 60      # shorter scenarios
```

Results are written to `results/` as CSV.

To rebuild the road network after editing the node or edge definitions:

```bash
./sumo/build_network.sh
```

---

## Results

Four traffic densities, AIM against a Webster fixed-signal baseline, 5 simulated
minutes each. The whole grid runs in about a minute of wall-clock time (~75× real-time).

| Density | AIM wait | Baseline wait | AIM veh/min | Baseline veh/min | AIM denials |
|---|---|---|---|---|---|
| Light (200/hr) | 0.00s | 4.64s | 2.2 | 1.9 | 0.0% |
| Moderate (500/hr) | 0.25s | 4.80s | 4.9 | 2.3 | 7.2% |
| Heavy (900/hr) | 0.39s | 5.02s | 8.1 | 4.2 | 9.8% |
| Saturated (1200/hr) | 0.53s | 5.57s | 10.1 | 5.4 | 12.3% |

Zero collisions in every run. That result is meaningful because AIM runs with SUMO's
own right-of-way rules switched off — a control run with the same setup and no
reservation protocol does produce junction collisions.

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
│                                # ISimulationDriver (SumoDriver / MockDriver)
├── tests/                       # 285 tests, 94% coverage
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
