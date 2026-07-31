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

### Current: mock mode (no simulator required)
```bash
pip install -r requirements.txt
python main.py --mock        # runs with CarlaSimMock (in-memory stub)
pytest                       # run all tests
```

### Target: with SUMO (Phase 2, in progress — see docs/PLAN.md)
```bash
# 1. Install SUMO
brew install sumo            # macOS
pip install traci sumolib

# 2. Install dependencies
pip install -r requirements.txt

# 3. Run
python main.py --all
```

---

## Project Structure

```
autonomous-intersection-manager/
├── config/
│   ├── simulation_config.yaml   # all tunable parameters
│   └── traffic_volume.csv       # hourly vehicle counts (real-world calibration)
├── src/
│   ├── carla_interface/         # ISimInterface + SumoAdapter + CarlaSimMock (rename in progress)
│   ├── agents/
│   │   ├── vehicle/             # VehicleAgent, TrajectoryPlanner, SpeedController
│   │   └── intersection/        # IntersectionManager, ConflictDetector, policies/
│   ├── protocol/                # ReservationRequest/Grant/Deny/Cancel
│   ├── state/                   # TileGrid, ReservationTable, VehicleState
│   ├── network/                 # IntersectionNetwork (multi-intersection chaining)
│   └── analytics/               # DataCollector, MetricsAggregator, ScenarioRunner
├── tests/
│   ├── mocks/carla_mock.py
│   ├── test_reservation_table.py
│   ├── test_conflict_detector.py
│   ├── test_fifo_policy.py
│   └── test_intersection_manager.py
├── main.py
└── requirements.txt
```

---

## Architecture Principles

| Principle | Application |
|---|---|
| **Single Responsibility** | Each class has exactly one job — manager schedules, detector checks, controller drives |
| **Open / Closed** | Swap scheduling policies without touching VehicleAgent or simulator code |
| **Liskov Substitution** | SumoAdapter and CarlaSimMock are fully interchangeable |
| **Interface Segregation** | ISimInterface, ISchedulingPolicy — agents depend only on what they use |
| **Dependency Inversion** | All agent code depends on abstractions, never on concrete simulator types |

---

## Scheduling Policies

| Policy | Status | Description |
|---|---|---|
| `FIFOPolicy` | ✅ Implemented | First-come, first-served |
| `PriorityPolicy` | 🔧 Stub | Emergency vehicle pre-emption |
| `GreedyLookAhead` | 🔧 Planned | Throughput-optimised grant decisions |

---

## KPIs

- Mean and P95 vehicle wait time (seconds)
- Intersection throughput (vehicles/minute)
- Denial rate per traffic density
- Comparison baseline: fixed-signal timing (Webster's method)
