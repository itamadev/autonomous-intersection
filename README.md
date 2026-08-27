# Autonomous Intersection Manager
**Course 20973 — Workshop in Autonomous Systems Simulation**

A reservation-based multi-agent intersection management system built on SUMO + TraCI.
Vehicles negotiate passage through intersections via a tile-grid scheduling protocol,
replacing conventional traffic signals entirely.

> The project was originally scoped around CARLA; [docs/PROJECT_REPORT.md](docs/PROJECT_REPORT.md)
> §2.4 gives the rationale for switching to SUMO.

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
pytest                                     # 633 tests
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

There are two windows you can watch it in — see
[Watching it run](#watching-it-run) below.

To rebuild the road network after editing the node or edge definitions:

```bash
./sumo/build_network.sh
```

---

## Watching it run

Two different windows, showing two different things. The distinction matters:
only one of them is the experiment.

| | `python main.py --gui --density light` | `python scripts/visualize.py` |
|---|---|---|
| **What it is** | The real run, in SUMO's own viewer | A schematic of the protocol |
| **Vehicles** | SUMO's car-following model | Simplified constant-speed motion |
| **Network** | The full 4-junction ring | One junction, filling the window |
| **Demand** | Exactly what the config says | Scaled up 3x so it stays busy |
| **Reservations** | Not drawn — SUMO has no idea they exist | Every tile, coloured by owner |
| **Feeds the results?** | **Yes** — this is what is measured | **No** — nothing reported comes from it |

Both drive the same `IntersectionManager` and the same scheduling policy. What
differs is everything around it.

**Use the SUMO GUI to check the system is really working.** Vehicles crossing an
unsignalled junction, in traffic, without colliding — the claim the study makes.

```bash
python main.py --gui --density light                # start light; heavy is hard to follow
python main.py --gui --density light --duration 60  # a shorter run
```

`--gui` and `--duration` modify a run; they do not select one, so a run mode
(`--density`, `--all`, `--hour` or `--peak-hour`) is always needed alongside them.

Press **Play** in the toolbar to begin stepping, and drag the **delay** slider up
if vehicles move too fast to watch. The junctions have no traffic lights and
SUMO's own right-of-way checks are switched off, so nothing but the reservation
protocol is keeping vehicles apart. That is deliberate, and it is why a collision
here would be a real finding rather than a rendering glitch.

**Use the visualiser to see *why* it works.** The reservation grid is invisible
in SUMO; here it is the whole point. Each tile is coloured by the vehicle holding
it, and every request is answered on screen as it happens.

```bash
python scripts/visualize.py                        # INT_01, moderate demand
python scripts/visualize.py --intersection INT_03  # any junction in the ring
python scripts/visualize.py --density heavy --speed 0.5   # slow motion
```

| Key | Does |
|---|---|
| `TAB`, `]`, `.` | Next junction |
| `[`, `,` | Previous junction |
| `1`–`4` | Jump straight to a junction (number row or keypad; as many keys as there are junctions) |
| `SPACE` | Pause / resume |
| `UP` / `DOWN` (or `+` / `-`) | Faster / slower, clamped to 0.5x–8x |
| `R` | Restart this junction |
| `Q` / `ESC` | Quit |

The panel shows which junction you are watching and where it sits in the
network. That layout comes from the `network:` section of
`config/simulation_config.yaml`, so editing the section changes what you see, and
the junctions need not sit on a square.

**One caveat worth knowing.** `sumo/network.net.xml` is a second copy of that
same layout — it is what live SUMO runs use, and what the SUMO GUI draws. Nothing
keeps the two in step automatically. If they disagree the visualiser says so on
startup and names the junctions:

```
[visualize] The config and the SUMO network disagree about the layout.
[visualize]   INT_04: config (0.0, 300.0), network.net.xml (0.0, 100.0)
```

Run `./sumo/build_network.sh` after editing junction coordinates to bring the
SUMO network back in line. A test (`test_the_shipped_config_and_sumo_network_agree`)
fails while they differ, so this cannot go unnoticed.

---

## Results

Four traffic densities, AIM against a Webster fixed-signal baseline, 5 simulated
minutes each, 3 repetitions per point. Mean ± 1 SD; full analysis in
**[docs/RESULTS.md](docs/RESULTS.md)**.

| Density | AIM wait | Baseline wait | AIM veh/min | Baseline veh/min | AIM denials |
|---|---|---|---|---|---|
| Light (200/hr) | 0.14 ± 0.25s | 8.96 ± 0.61s | 2.1 ± 0.2 | 1.8 ± 0.1 | 3.4% |
| Moderate (500/hr) | 0.18 ± 0.11s | 13.85 ± 1.14s | 4.5 ± 0.3 | 4.2 ± 0.2 | 4.3% |
| Heavy (900/hr) | 0.42 ± 0.08s | 20.48 ± 3.22s | 8.0 ± 0.5 | 6.5 ± 0.9 | 10.0% |
| Saturated (1200/hr) | 0.53 ± 0.06s | 22.07 ± 12.34s | 9.8 ± 1.0 | 7.4 ± 1.4 | 12.0% |

At the junction's real observed peak (17:00, 1050 veh/hr) AIM moved **1.44× the
vehicles at 32× less delay**.

Three findings stand out:

- **AIM removes waiting rather than reducing it** — 42–76× lower mean wait, and at
  every demand level its *worst case* is shorter than the baseline's *average*. A
  fixed signal stops vehicles whether or not anything conflicting is present, so
  even at 200 veh/hr — an all but empty junction — it imposes 8.96 s against
  AIM's 0.14 s.
- **Throughput is the smaller story** — AIM leads by only 1.1–1.3×. A correctly
  timed signal moves nearly as much traffic; what it cannot do is give the green
  to the right vehicle at the right moment.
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
├── tests/                       # 633 tests, 96% coverage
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
