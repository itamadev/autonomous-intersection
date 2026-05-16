# Autonomous Intersection Manager
**Course 20973 — Workshop in Autonomous Systems Simulation**

A reservation-based multi-agent intersection management system built on CARLA.
Vehicles negotiate passage through intersections via a tile-grid scheduling protocol,
replacing conventional traffic signals entirely.

---

## Quick Start

### On macOS (no CARLA required)
```bash
pip install -r requirements.txt
python main.py --mock        # runs with CarlaSimMock
pytest                       # run all tests
```

### On Ubuntu / Windows (with CARLA)
```bash
# 1. Start CARLA server
./CarlaUE4.sh -quality-level=Low   # Linux
CarlaUE4.exe -quality-level=Low    # Windows

# 2. Install dependencies
pip install -r requirements.txt

# 3. Run
python main.py --host localhost --port 2000
```

---

## Project Structure

```
autonomous-intersection-manager/
├── config/
│   ├── simulation_config.yaml   # all tunable parameters
│   └── traffic_volume.csv       # hourly vehicle counts (real-world calibration)
├── src/
│   ├── carla_interface/         # ICarlaInterface + CarlaAdapter + CarlaSimMock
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
| **Open / Closed** | Swap scheduling policies without touching VehicleAgent or CARLA code |
| **Liskov Substitution** | CarlaAdapter and CarlaSimMock are fully interchangeable |
| **Interface Segregation** | ICarlaInterface, ISchedulingPolicy — agents depend only on what they use |
| **Dependency Inversion** | All agent code depends on abstractions, never on concrete CARLA types |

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
