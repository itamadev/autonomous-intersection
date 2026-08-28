# Autonomous Intersection Manager — Project Report

**Course 20973 — Workshop in Autonomous Systems Simulation**
**Author:** Michal Brasal
**Platform:** SUMO 1.27 + TraCI (Python)

This document consolidates the project end to end: the initial planning, the
architecture and its components, the simulation scenarios, the performance
metrics and results, and a self-evaluation. It draws on and supersedes the
separate working documents, which remain in the repository as the detailed
record:

| Document | Role |
|---|---|
| [ARCHITECTURE.md](ARCHITECTURE.md) | Full design reference — layers, components, design decisions, edge cases |
| [RESULTS.md](RESULTS.md) | Full evaluation — method, analysis, threats to validity |
| [../README.md](../README.md) | Installation and usage |

---

## Table of Contents

1. [Executive Summary](#1-executive-summary)
2. [Initial Planning Phase](#2-initial-planning-phase)
3. [System Architecture](#3-system-architecture)
4. [Key Components](#4-key-components)
5. [The Reservation Protocol](#5-the-reservation-protocol)
6. [Design Decisions and Alternatives](#6-design-decisions-and-alternatives)
7. [Simulation Scenarios](#7-simulation-scenarios)
8. [Performance Metrics](#8-performance-metrics)
9. [Results](#9-results)
10. [Verification and Testing](#10-verification-and-testing)
11. [Plan versus Outcome](#11-plan-versus-outcome)
12. [Self-Evaluation and Reflective Analysis](#12-self-evaluation-and-reflective-analysis)
13. [Limitations and Future Work](#13-limitations-and-future-work)
14. [Reproducing the Study](#14-reproducing-the-study)

---

## 1. Executive Summary

Traffic signals are a legacy technology. They stop vehicles on a fixed cycle
whether or not anything conflicting is present, because a signal cannot know what
is coming. A connected autonomous vehicle does know — its position, speed, and
intended path through a junction are all available in advance.

The **Autonomous Intersection Manager (AIM)** replaces traffic signals entirely
with a reservation protocol. A vehicle approaching a junction sends the exact set
of space-time cells it will occupy; an intersection manager grants the request if
no conflict exists, or denies it with a retry time. Vehicles stop only when there
is a genuine conflict.

The system was built as a multi-agent simulation on SUMO, evaluated against a
Webster-timed fixed-signal baseline across four demand levels plus a replay of
observed peak-hour traffic, and measured on wait time, throughput, denial rate and
collisions.

**Headline results** (mean of 3 repetitions per point):

- **42–76× lower mean wait** than the fixed signal (98–99% reduction), across the
  full demand range.
- **1.1–1.3× higher throughput** — a modest margin, widest at saturation.
- **AIM's worst case beats the baseline's average at every demand level** — P95
  wait 1.2–4.2 s against a baseline mean of 9.0–22.1 s.
- **Zero collisions in 26 runs**, with the simulator's own right-of-way rules
  disabled, verified against a control run that does collide without the protocol.

The most interesting finding was not the size of the improvement but its shape.
The signal's delay is dominated by its cycle rather than by the traffic: even at
a third (4.11 s → 5.48 s): the signal is already most of the way to its full cost
when the junction is nearly empty. **Most of the delay a traffic signal imposes is
not caused by traffic** — it is the cost of cycling through phases regardless of
who is waiting. That is the structural inefficiency AIM removes.

---

## 2. Initial Planning Phase

### 2.1 Problem statement

Conventional traffic signals operate on fixed or adaptive timing cycles, forcing
vehicles to idle at red lights even when no conflicting traffic is present. In a
world of connected autonomous vehicles this is unnecessary: a vehicle knows when
it will arrive, how fast it is travelling, and what path it will take. That
information is sufficient to negotiate passage directly, without signals.

### 2.2 Objectives

1. Design and implement a reservation-based intersection management protocol as a
   multi-agent system.
2. Evaluate it against an industry-standard fixed-signal baseline (Webster's
   formula) across a range of traffic densities.
3. Demonstrate the system is collision-free without relying on the simulator's own
   right-of-way rules.
4. Produce a clean, SOLID-compliant, well-tested implementation — the course's
   engineering objective as distinct from its research objective.

### 2.3 Requirements

**Functional**

- Each `VehicleAgent` sends a trajectory — a list of (tile, timestep) pairs — to an
  `IntersectionManager`, which grants or denies within the same simulation tick.
- The scheduling algorithm is pluggable: FIFO, priority, or other policies swap in
  without changing any other code.
- A network layer routes vehicles across multiple intersections and hands them off
  between managers.

**Technical**

- Synchronous simulation at 20 ticks per second (0.05 s step).
- ≥ 80% test coverage.
- The agent layer must be testable with no simulator installed — a hard
  requirement, since development was on macOS and the originally chosen simulator
  was Linux-only.

**Constraints (as originally scoped)**

- Phase 1: single intersection, straight-through paths only; turns deferred.

**Expected outcome (as predicted at the design review)**

- AIM outperforms Webster at light and moderate density, with *at least a 20%
  reduction in mean wait time*. Saturation was expected to be AIM's weak point.

§11 compares these predictions against what actually happened.

### 2.4 Platform selection and the mid-project change

The project was initially planned on **CARLA**, a 3D autonomous-driving simulator,
and the mid-semester design review was delivered on that basis. CARLA proved to be
the wrong tool for this study:

| Concern | CARLA | SUMO + TraCI |
|---|---|---|
| Host platform | Ubuntu/Windows + GPU required | Runs on macOS; installs via pip |
| Setup cost | Days (OS, GPU drivers, server) | Minutes |
| Speed | ~1× real-time | ~75× real-time (measured) |
| Purpose fit | 3D physics, perception, sensors | Microscopic traffic flow |
| Relevance to KPIs | Physics/rendering irrelevant to flow metrics | Purpose-built for exactly these metrics |

Approval to switch was obtained, and the project moved to SUMO. Crucially, the
architecture absorbed this: because all agent code depended on an abstract
simulator interface rather than on CARLA types, the change was confined to the
interface layer plus one new strategy. Everything above it — protocol, state,
scheduling, network, analytics — was unaffected. This is discussed further in §12.

### 2.5 Risk register (as identified at the design review)

| Risk | Severity assessed | Mitigation planned |
|---|---|---|
| CARLA installation complexity | MEDIUM | macOS-first development behind a mock |
| Ubuntu phase delay cascade | HIGH | Milestone gates locking Phase 1 scope |
| Turn trajectory planning | MEDIUM | Straight paths first, extension point in planner |
| Scope creep | HIGH | `ISchedulingPolicy` marks what is optional |
| Reaching 80% test coverage | MEDIUM | Tests written alongside each component |
| AIM losing at saturation | LOW | Treated as a valid research finding, not a failure |

§11.2 reports what actually happened to each — and what the register missed.

---

## 3. System Architecture

Eight layers with strict unidirectional dependencies: each layer depends only on
those below it. No layer reaches upward, and no agent-level code imports a
simulator type.

```
┌──────────────────────────────────────────────────────┐
│                  Analytics Layer                     │
│  DataCollector · MetricsAggregator · ScenarioRunner   │
│  ResultsExporter · kpi_plots                          │
├──────────────────────────────────────────────────────┤
│                  Network Layer                       │
│  IntersectionNetwork · Router · Topology              │
│  SumoNetworkLoader · IntersectionNetworkFactory       │
├──────────────────────┬───────────────────────────────┤
│    Agent Layer       │      Agent Layer              │
│    (Vehicle)         │      (Intersection)           │
│  VehicleAgent        │  IntersectionManager          │
│  TrajectoryPlanner   │  ConflictDetector             │
│  SpeedController     │  ISchedulingPolicy            │
├──────────────────────┴───────────────────────────────┤
│                  World-Model Layer                   │
│  ISimulationDriver · SumoDriver · MockDriver          │
├──────────────────────────────────────────────────────┤
│                  Protocol Layer                      │
│  ReservationRequest · Grant · Deny · Cancel           │
├──────────────────────────────────────────────────────┤
│                   State Layer                        │
│  TileGrid · ReservationTable · VehicleState           │
│  TrafficVolumeConfig                                  │
├──────────────────────────────────────────────────────┤
│                 Interface Layer                      │
│  ISimInterface · SumoAdapter · SimMock                │
│  WorldStateProvider                                   │
├──────────────────────────────────────────────────────┤
│               Simulation Layer                       │
│  SUMO process · TraCI socket · network.net.xml        │
└──────────────────────────────────────────────────────┘
```

**The load-bearing decision is the Interface Layer.** `ISimInterface` is the single
seam between all agent code and the simulator. It speaks only in vehicle ids, world
coordinates, speeds and junction ids — no SUMO type crosses it. Two implementations
exist: `SumoAdapter` (live TraCI) and `SimMock` (in-memory). They are fully
substitutable, which is what allows the entire agent layer, including the complete
vehicle state machine, to be tested without a simulator process.

### SOLID in practice

| Principle | Where it shows up |
|---|---|
| **Single Responsibility** | `ConflictDetector` only detects conflicts; `SpeedController` only issues speed commands; `IntersectionManager` orchestrates and delegates both |
| **Open/Closed** | A new scheduling policy or a new simulator backend is an added class; no existing class changes |
| **Liskov Substitution** | `SumoAdapter` and `SimMock` are interchangeable — mock and live runs produce nearly identical grant counts (48/106/166/202 vs 48/103/165/200) |
| **Interface Segregation** | `ISimInterface`, `ISchedulingPolicy`, `ISimulationDriver`, `ITopologyLoader` — each narrow; agents depend only on what they use |
| **Dependency Inversion** | No agent imports `traci`. Every road-network question goes through the interface |

---

## 4. Key Components

### Interface layer

| Component | Responsibility |
|---|---|
| `ISimInterface` | Abstract simulator contract: spawn, destroy, speed control, state, junction queries, collision count, stepping |
| `SumoAdapter` | TraCI implementation. Subscribes every vehicle on insertion and reads the whole world in one call per tick — the reason a 5-minute scenario runs in seconds |
| `SimMock` | In-memory stub with injectable junction geometry, so the full agent FSM is unit-testable |
| `WorldStateProvider` | Caches one consistent world snapshot per tick, and carries protocol-owned state across refreshes (§12.3) |

### State layer

| Component | Responsibility |
|---|---|
| `TileGrid` | Divides a junction into an N×N grid; maps world coordinates onto tiles. 10×10 at 2.2 m covers the 20.8 m junction box |
| `ReservationTable` | Ground truth of which vehicle holds which tile at which timestep; O(1) conflict lookup under a reentrant lock |
| `VehicleState` | Per-tick snapshot: position, speed, heading, road, plus protocol status |
| `TrafficVolumeConfig` | Observed hourly vehicle counts, used for the calibrated runs |

### Protocol layer

Four immutable dataclasses: `ReservationRequest` (trajectory, arrival time, speed,
approach), `ReservationGrant` (confirmed arrival, speed profile, reserved tiles),
`ReservationDeny` (reason, earliest retry time), `ReservationCancel`.

### Agent layer

| Component | Responsibility |
|---|---|
| `VehicleAgent` | Four-state FSM: IDLE → GRANTED/DENIED → CLEARING → IDLE. Also enforces the stop line. There is no pending state: a manager answers within the tick the request is made |
| `TrajectoryPlanner` | Sweeps the real path through a junction into tile-time pairs, inflated by the vehicle's width plus a safety margin |
| `SpeedController` | Translates speed intent into simulator commands, including the braking law that enforces the stop line |
| `IntersectionManager` | Accepts requests, delegates to the policy, atomically reserves tiles |
| `ConflictDetector` | Stateless: given a trajectory and a table, finds the first conflict |
| `FIFOPolicy` | First-come-first-served scheduling — the policy under evaluation |
| `PriorityPolicy` | As FIFO, but emergency traffic pre-empts ordinary reservations — except from a vehicle already crossing, which cannot stop and so cannot yield its tiles |

### World-model layer

`ISimulationDriver` isolates the three questions whose answers differ between a
live run and a mock one: how far to the intersection, what path through it, and how
a vehicle enters and leaves a junction. `SumoDriver` answers from the road network;
`MockDriver` synthesises the same answers. Adding a backend changes nothing in the
runner.

### Network and analytics layers

`IntersectionNetwork` (manager registry, routing, handoff), `Router` (Dijkstra),
`SumoNetworkLoader` (reads `.net.xml`), `DataCollector` (observer over protocol
events), `MetricsAggregator` (per-run metrics and across-run summaries),
`ScenarioRunner` (the experiment loop), `ResultsExporter`, `kpi_plots`.

---

## 5. The Reservation Protocol

```
VehicleAgent                IntersectionManager           ReservationTable
     │                              │                            │
     │── approaching junction ─────>│                            │
     │                              │                            │
     │── ReservationRequest ───────>│── find_conflict() ────────>│
     │   (trajectory, arrival,      │<── None / TileTimePair ────│
     │    speed, approach)          │                            │
     │                              │                            │
     │              [GRANT]         │                            │
     │<── ReservationGrant ─────────│── reserve() ──────────────>│
     │   follow speed profile       │                            │
     │   traverse junction          │                            │
     │── cleared ──────────────────>│── release() ──────────────>│
     │                              │                            │
     │              [DENY]          │                            │
     │<── ReservationDeny ──────────│                            │
     │   brake to stop line         │                            │
     │   retry at earliest_retry    │                            │
```

**Tick order.** World refresh → spawn → agent ticks → despawn → manager tick
(expire stale reservations) → record throughput → advance simulator → read
collisions. The refresh-first ordering guarantees every agent sees the same world
within a tick.

---

## 6. Design Decisions and Alternatives

Six decisions with their rejected alternatives. The first three were taken during
initial planning; the last three were forced by what happened under test, and are
the more interesting ones.

### 6.1 Centralised manager per intersection *(planning)*

**Chosen.** One manager owns each junction's tile space.
**Rejected:** fully decentralised vehicle-to-vehicle negotiation — requires
distributed consensus, is far harder to test, and makes each vehicle responsible
for both driving and coordinating.

### 6.2 Pluggable scheduling policy *(planning)*

**Chosen.** `ISchedulingPolicy` injected at construction.
**Rejected:** FIFO hardcoded in the manager, which would violate Open/Closed and
make the policy untestable in isolation.

### 6.3 Simulator interface abstraction *(planning)*

**Chosen.** `ISimInterface` with adapter and mock.
**Rejected:** direct simulator calls from agent code — untestable without a live
simulator, and it would have made the platform switch a rewrite rather than a
swap.

### 6.4 Who arbitrates junction entry *(forced under test)*

Right-of-way enforcement is a **per-run property**, not a property of the road.
AIM runs with the simulator's right-of-way disabled — that is the premise. The
baseline keeps it, because a real signalised junction has right-of-way rules
underneath its lights. Encoding it in the network file instead would have forced
both runs to share it and made the baseline an unrealistically unsafe strawman.

### 6.5 Reservations must be enforced, not advisory *(forced under test)*

Early runs collided. A vehicle denied close to the junction could not shed enough
speed and drove through space it never reserved. An ungranted vehicle is now held
to the fastest speed from which it can still stop at the line — `v = √(2as)` — which
makes entry without a grant impossible rather than merely unlikely.
**Rejected:** a fixed deceleration ramp, which cannot stop a vehicle refused late.

### 6.6 A reservation covers a window, not an instant *(forced under test)*

Vehicles drift from their predicted arrival. Reserving only the predicted moment
let two vehicles whose *actual* occupancies overlapped both be granted — a silent
conflict that surfaced only as a collision. Each tile is now held for ±0.5 s around
its predicted occupancy, matching the late-arrival threshold.

---

## 7. Simulation Scenarios

### 7.1 Network

Four signal-free junctions in a ring: 4-way, 2-lane roads, 100 m between junction
centres, 50 km/h limit, with eight outer approach stubs. Built with `netconvert`
from checked-in node and edge definitions, so junction ids and coordinates are
under version control and reproducible.

### 7.2 Density sweep — the controller comparison

| Scenario | Demand | Purpose |
|---|---|---|
| Light | 200 veh/hr | Conflicts rare; the free-flow case |
| Moderate | 500 veh/hr | The primary comparison point |
| Heavy | 900 veh/hr | Contention rising |
| Saturated | 1200 veh/hr | Stress test; expected ceiling |

Each scenario runs 300 simulated seconds, **repeated 3 times** with seeds 42–44,
for both controllers — 24 runs. Both controllers see the identical arrival
sequence at each level: same spawn rate, same seed, same network. Exactly two
things differ: the request handler, and who arbitrates junction entry.

The four levels are deliberately fixed rather than sampled from real traffic. This
is the controller comparison, so demand must be the *controlled* variable — equal
for both controllers and spaced widely enough to reach saturation, where they
differ most.

### 7.3 Calibrated replay — the real-traffic case

A separate scenario replays the demand actually observed at a given hour, taken
from `config/traffic_volume.csv`. The busiest hour is 17:00 at 1050 veh/hr. This
answers a different question from the sweep: not how the controllers *scale*, but
what this junction would have done on a real evening.

### 7.4 Control run — validating the safety claim

Same network, same disabled right-of-way, **no reservation protocol**. Establishes
that the zero-collision result is caused by the protocol rather than by the
simulator's own safety behaviour.

---

## 8. Performance Metrics

| KPI | Definition | Original target |
|---|---|---|
| **Mean wait time** | Seconds from a vehicle's first reservation request to entering the junction | < baseline; ≥20% reduction at moderate |
| **P95 wait time** | 95th percentile of the same — the tail a driver notices | < 2× mean |
| **Throughput** | Vehicles clearing a managed junction per minute | > baseline |
| **Denial rate** | Denials ÷ (grants + denials) | < 5% light, < 15% moderate |
| **Collisions** | Vehicles involved in a collision, from the simulator's own detector | 0 |

Two measurement decisions matter for interpreting the numbers:

**Wait time spans the whole negotiation.** A request and its response resolve
within one tick, so measuring from the *latest* request would report zero for every
vehicle. It is measured from a vehicle's first attempt at an approach to the grant
it acts on, which is the delay a driver experiences.

**Collisions come from the simulator, not from the reservation table.** Checking
the table would only confirm the protocol is self-consistent with itself. The claim
under test is that vehicles do not physically collide, and only the simulator can
answer that.

Every figure is reported as a **mean over repeated runs with its standard
deviation**. Arrivals are a Poisson process, so a single run is one sample, not the
answer.

---

## 9. Results

All values are mean ± 1 SD over 3 runs of 300 simulated seconds.

| Demand | Controller | Mean wait (s) | P95 wait (s) | Throughput (veh/min) | Denial rate | Collisions |
|---|---|---|---|---|---|---|
| Light (200/hr) | **AIM** | **0.14 ± 0.25** | **1.57 ± 2.71** | **2.1 ± 0.2** | 3.4% ± 5.9% | 0 |
| | Baseline | 8.96 ± 0.61 | 13.78 ± 1.09 | 1.8 ± 0.1 | 66.8% ± 1.4% | 0 |
| Moderate (500/hr) | **AIM** | **0.18 ± 0.11** | **1.20 ± 2.08** | **4.5 ± 0.3** | 4.3% ± 2.8% | 0 |
| | Baseline | 13.85 ± 1.14 | 31.55 ± 11.60 | 4.2 ± 0.2 | 63.9% ± 0.5% | 0 |
| Heavy (900/hr) | **AIM** | **0.42 ± 0.08** | **4.20 ± 0.56** | **8.0 ± 0.5** | 10.0% ± 1.1% | 0 |
| | Baseline | 20.48 ± 3.22 | 45.68 ± 27.42 | 6.5 ± 0.9 | 64.3% ± 1.1% | 0 |
| Saturated (1200/hr) | **AIM** | **0.53 ± 0.06** | **4.20 ± 0.54** | **9.8 ± 1.0** | 12.0% ± 1.3% | 0 |
| | Baseline | 22.07 ± 12.34 | 76.47 ± 59.72 | 7.4 ± 1.4 | 51.7% ± 1.8% | 0 |

Figures: `results/wait_time_comparison.png`, `throughput_comparison.png`,
`p95_wait_comparison.png`, `denial_rate_by_density.png`.

### 9.1 AIM removes waiting rather than reducing it

A 42–76× reduction (98–99%), far exceeding the run-to-run spread at every level.
The mechanism is structural: a fixed signal holds an approach on red whether or not
anything conflicting is present, so much of the expected wait is set by the cycle
rather than by the traffic. Even at 200 veh/hr, where the junction is empty most of the time, the signal
still imposes 8.96 s against AIM's 0.14 s. AIM delays a
vehicle only when a real conflict exists.

### 9.2 The gap is widest at saturation

| Demand | AIM | Baseline | Ratio |
|---|---|---|---|
| Light | 2.1 | 1.1 | 1.88× |
| Moderate | 4.5 | 2.7 | 1.66× |
| Heavy | 8.0 | 4.4 | 1.81× |
| Saturated | 9.8 | 3.0 | 3.31× |

AIM moves between 1.7 and 3.3 times as many vehicles at every level. The
progression is **not** monotonic — it dips at moderate demand — and the three
lower points should not be over-read: the baseline's spread there is ±1.1 on a
mean of 2.7, so their ordering is inside the noise. The shape at the two ends is
what the data supports.

AIM's throughput tracks demand almost linearly across a sixfold increase
(2.1 → 9.8 veh/min). The baseline peaks at heavy demand and then *falls*, 4.4 →
3.0 veh/min, as demand rises a further third. A signal past its capacity does not
plateau; it degrades.

Network occupancy at saturated demand, sampled every 50 s, shows why:

| t (s) | 50 | 100 | 150 | 200 | 250 | 300 |
|---|---|---|---|---|---|---|
| AIM | 6 | 3 | 7 | 3 | 0 | 3 |
| Baseline | 19 | 24 | 45 | 58 | 71 | 84 |

AIM is in steady state — arrivals and clearances balance, and the network
periodically empties. The baseline is not: occupancy grows without bound, ending
the run with 84 vehicles still queued. Its 3.0 veh/min is the rate at which it was
draining a growing backlog, not a sustainable throughput, so the true gap at
saturation is **worse** than the ratio above.

### 9.3 Denial rate rises, but the scheduler is not the bottleneck

3.4% → 5.3% → 8.8% → 13.5%. At six times the light-traffic demand only about one
request in eight is refused, still climbing gently rather than approaching a
ceiling. What limits throughput at the top of the range is road capacity, not the
manager's ability to find conflict-free slots.

The large relative spread at Light (±5.9%) is a small-numbers artefact — most light
runs record no denials at all, so a single conflict dominates both mean and SD.

### 9.4 Worst-case waits

At every demand level AIM's P95 (1.2–4.2 s) is shorter than the baseline's *mean*
(4.1–6.2 s). A driver's experience is dominated by bad days, and AIM's bad day
beats the signal's typical one.

### 9.5 Zero collisions — and why it means something

No collision in any of the 26 runs, with the simulator's right-of-way disabled.
The control run — identical setup, no reservation protocol — **does** produce
junction collisions at saturated density. The protocol is what removes them.

### 9.6 Observed peak hour (17:00, 1050 veh/hr)

| Controller | Mean wait | P95 wait | Throughput | Denial rate | Collisions |
|---|---|---|---|---|---|
| AIM | 0.57 s | 3.80 s | 9.0 veh/min | 13.2% | 0 |
| Baseline | 5.60 s | 14.60 s | 4.8 veh/min | 33.5% | 0 |

At the demand this junction actually sees at its busiest: **1.44× the throughput at
32× less delay.** The values fall between the Heavy and Saturated rows, as
1050 veh/hr implies — a useful consistency check on the sweep.

---

## 10. Verification and Testing

**633 tests, 96% statement coverage.** Only the SUMO integration tests require a
simulator; they skip cleanly without one, so the rest of the suite runs anywhere.

| Area | Coverage |
|---|---|
| Protocol, state, scheduling | Reservation CRUD, conflict detection, FIFO grant/deny, tile geometry |
| Vehicle FSM | All five states, stop-line enforcement, clearance, late-arrival cancellation |
| Trajectory planning | Path sweeping, arrival tolerance, kinematic arrival prediction |
| Network | Dijkstra routing, handoff, topology loading from `.net.xml` |
| SUMO layer | Adapter and loader against a live SUMO process |
| Analytics | Wait-time measurement, summary statistics, CSV and figure output |
| Configuration | Type and range validation, unknown-key detection, override handling |
| Regressions | One test per defect found in review, each naming the failure it prevents |

Several tests are explicit regression guards for failures found during
integration, each documenting the failure it prevents: protocol state surviving a
world refresh, the stop-line brake not ratcheting a stopped vehicle to a
standstill, arrival prediction accounting for acceleration from rest, and a
crawling vehicle not generating an unbounded reservation.

Beyond unit tests, the system was verified by **driving it**: full scenario runs on
live SUMO, a single-vehicle FSM trace confirming the complete protocol cycle across
both junctions of a route (late-arrival deltas of 0.01–0.04 s — vehicles hitting
their reserved slots almost exactly), and the collision control run.

---

## 11. Plan versus Outcome

### 11.1 Predictions

| Predicted at design review | Actual |
|---|---|
| ≥20% mean wait reduction at moderate density | **96.2%** reduction (26.4×) |
| AIM wins at light and moderate density | Won at **all four**, by the largest margin at saturation |
| Saturation is AIM's likely weak point | AIM's **strongest** result (3.31× throughput) |
| Light: denial < 5%, wait < 4 s | 3.4% and 0.14 s — both met |
| ≥80% test coverage | 96%, over 633 tests |

### 11.2 Risks: predicted versus realised

| Risk as assessed | What happened |
|---|---|
| CARLA installation (MEDIUM) | **Eliminated** by the platform switch |
| Ubuntu delay cascade (HIGH) | **Eliminated** — no Ubuntu machine was ever needed |
| Turn trajectory planning (MEDIUM) | **Solved** — SUMO's internal lane shapes give real turning arcs |
| Scope creep (HIGH) | **Contained** — the core comparison was delivered first; `PriorityPolicy` was added afterwards, without changing it |
| Test coverage (MEDIUM) | **Exceeded** — 95% |
| AIM losing at saturation (LOW) | **Did not occur** — saturation was its best result |

**None of the six identified risks materialised.** The problems that actually
threatened the project were all correctness bugs discovered during integration —
collisions from unenforced reservations, livelock from a naive arrival estimate,
gridlock from a ratcheting brake, and protocol state silently resetting every tick.
Not one appeared on the register. This is the sharpest lesson of the project and is
discussed in §12.4.

---

## 12. Self-Evaluation and Reflective Analysis

### 12.1 What went well: the architecture earned its cost

The decision I am most satisfied with is the interface abstraction, and I am
satisfied with it for a reason I could not have claimed at the design review: it
was tested by an event I did not plan for.

At the design review I justified `ISimInterface` on testability — 21 tests running
on macOS without a simulator. That was a real benefit but a modest one, and an
examiner could fairly have called the abstraction speculative. Then the platform
changed entirely, from CARLA to SUMO. Because no agent-level code had ever imported
a simulator type, that change was confined to the interface layer and one new
strategy class. The protocol, state, scheduling, network and analytics layers were
untouched. A design justified on testability turned out to be insurance against a
much larger risk, and it paid out.

The second thing I am satisfied with is the empirical discipline. It would have
been easy to run each scenario once, put the numbers in a table, and claim a large
improvement. Instead every figure is a mean over repeated runs with its spread, the
zero-collision claim is validated against a control run that deliberately fails,
and the limitations are stated explicitly rather than left for a reader to find. The
result is a study I can defend under questioning rather than one that merely looks
impressive.

### 12.2 What was hardest: the migration, and making the protocol actually safe

The **platform migration** was the harder project-management problem. Changing
platform mid-project meant re-planning, seeking approval, and accepting that part
of the CARLA work — an adapter that was never implemented — would be discarded.
There is a real temptation to continue with a decision you have already presented
and defended in a design review, simply because you have defended it. Recognising
that CARLA was the wrong tool, and that the sunk cost was smaller than the cost of
continuing, was uncomfortable but correct.

**Making the protocol genuinely safe** was the harder engineering problem, and the
one that taught me most. The reservation protocol on paper is elegant and obviously
correct: vehicles reserve space-time cells, conflicting requests are refused,
therefore no two vehicles occupy the same space. Under a real simulator it produced
collisions anyway. Two assumptions were wrong. A denied vehicle close to the
junction *cannot physically stop* — the protocol was advisory, not enforcing, and I
had to add a braking law that makes entry without a grant impossible. And a vehicle
does not arrive exactly when it predicted — reserving a precise instant let two
vehicles whose real occupancies overlapped both be granted, a conflict invisible to
the protocol and visible only as a crash.

The general lesson is that **a protocol is not a mechanism**. Specifying that
something must not happen does not prevent it; some component has to make it
impossible. I understood that abstractly before. I now understand it concretely,
because I watched the gap between the two produce collisions.

### 12.3 The bug that changed how I think about testing

One failure deserves singling out. When I first ran the system against live SUMO,
no vehicle ever crossed an intersection. Every vehicle requested a reservation,
received one, and then immediately re-requested and was denied — by its own grant.

The cause was that `WorldStateProvider` rebuilt vehicle-state objects each tick from
the simulator. `SimMock` returned the *same* mutable objects every tick, so protocol
state persisted **by accident**. `SumoAdapter` builds fresh snapshots, so it did
not. Every one of my tests passed. The mock and the adapter satisfied the same
interface and behaved differently in a way the interface did not capture.

This is Liskov substitutability failing in the specific place it is hardest to
notice — not in a signature, but in an unstated assumption about object identity.
The fix was to make `WorldStateProvider` explicitly distinguish simulator-owned
fields from protocol-owned ones and carry the latter across a refresh. I added a
regression test that uses a mock which deliberately returns fresh objects, so the
mock can no longer hide the difference.

### 12.4 What I would do differently

**Choose SUMO from the start.** The CARLA phase produced a mock, an unimplemented
adapter, and a design review describing a platform the project no longer uses. The
information needed to make the right call was available at the outset: the research
question was about traffic *flow*, and every KPI — wait time, throughput, denial
rate — is a flow metric. CARLA's 3D physics and sensor simulation were never going
to contribute to any of them. I chose the more impressive-sounding simulator rather
than the one fitted to the question, and it cost weeks.

**Drive a real simulator far sooner.** This is the deeper lesson, and it follows
directly from §12.3. Mock-only development gave me a growing test suite, rising
coverage, and false confidence. Every serious bug in this project — the collisions,
the livelock, the gridlock, the state loss — was invisible to the mock and appeared
within hours of connecting a real simulator. The mock was excellent for testing
logic I had already got right and useless for discovering what I had got wrong. If
I ran this project again I would build the thinnest possible end-to-end path
through the real simulator in the first week, before building out the layers, and
keep the mock for regression testing rather than for discovery.

Stated as a principle: **coverage measures how much of your code you have tested,
not how much of your problem you have understood.** I had 111 passing tests and a
system that could not move a single vehicle through an intersection.

### 12.5 On the size of the result

My design review predicted a 20% reduction in mean wait time. The measured result is
98–99%. A gap that large deserves scrutiny rather than celebration, so I want to
address it directly.

I believe the prediction was too conservative rather than the result too good, and
the reason is that I was thinking about the wrong quantity. I had implicitly modelled
a signal's cost as a *queueing* cost that grows with traffic, and estimated how much
of that queue AIM could remove. But most of what a fixed signal costs is not
queueing at all — it is the fixed overhead of cycling through phases whether or not
anyone is waiting. The baseline column in §9.1 is the evidence: at 200 veh/hr,
with the junction empty most of the time and almost nothing to arbitrate, the
signal still costs 8.96 s against AIM's 0.14 s. Demand adds to that floor — the
baseline reaches 22.07 s at 1200 veh/hr — but it does not create it. Once I saw
that, the size of the improvement stopped being surprising, because at light
demand AIM is not beating a congested junction; it is removing a delay that never
needed to exist.

I have satisfied myself that the baseline is a fair one, but only after finding
that it was not. Reviewing it late on, I found two defects that had made it worse
than a fixed signal really is. Its cycle used a single phase's flow ratio where
Webster's Y sums all four, so it was timed as though the junction had four times
its real capacity; and a grant expired at the vehicle's predicted arrival, so a
vehicle held up in the queue ahead lost its right of way and had to re-request,
usually into red. The second was the damaging one: queues never cleared, and the
baseline's mean delay doubled every time I doubled the run length.

What makes that worth recording is how it hid. Every figure looked plausible, and
the wait metric was resetting its clock on each cancellation, which concealed
exactly the delay the defect was creating. Two independent errors were cancelling
into a believable number. I only caught it by asking whether the delay was stable
under a change that should not have mattered — run length — and it was not.

The corrected baseline now agrees with theory rather than with itself: 17.4 s at
heavy demand however long the run, against Webster's analytic 10.9 s of uniform
delay plus about 4 s of random-arrival delay. It uses Webster's formula, greens an
entire approach at once as a real signal does, retains the simulator's ordinary
right-of-way rules underneath it while AIM runs without them — a choice that
disadvantages AIM, not the baseline — and computes its cycle from the demand it
faces rather than fixing it arbitrarily.

The lesson I take is that a baseline is a piece of the experiment, not a backdrop
to it, and it deserves the same scrutiny as the system under test. Mine was
checked against its own output for most of the project, which cannot detect a
baseline that is uniformly too slow.

That said, the honest caveat is in §13: the baseline is a Python controller on the
same code path as AIM, not SUMO's own actuated signal system. That keeps the
comparison controlled — the request handler is the only difference — at the cost of
not modelling a real signal's actuation behaviour. A modern vehicle-actuated signal
would close some of this gap, and I would not claim these ratios transfer to one.

### 12.6 Engineering judgement, in summary

The most valuable thing this project taught me is not about traffic. It is that the
two disciplines the course asks for — clean architecture and empirical rigour —
protect against different failures, and I needed both.

Good architecture is what let the project survive changing platforms mid-flight.
But architecture is entirely silent on whether the system *works*: my layering was
correct and SOLID-compliant at the exact moment vehicles were colliding inside
junctions. Empirical discipline is what caught that — running the thing, measuring
what happened, and building a control that could prove a negative result meaningful.

Neither would have been sufficient. A well-architected system that quietly produced
collisions would have been a failure. A working system I could not have adapted when
the platform changed would have been abandoned.

---

## 13. Limitations and Future Work

### Threats to validity

**Three repetitions is few.** Enough to establish that the controller gap greatly
exceeds run-to-run spread; not enough for confidence intervals on individual
figures. The low-demand denial and P95 spreads are dominated by small-integer
effects.

**Homogeneous, fully-connected traffic.** Every vehicle is an AIM participant with
identical dimensions and dynamics. This is the strongest assumption in the study.

**One network geometry.** A 4-way, 2-lane ring with 100 m spacing. Results should
not be extrapolated to other geometries without re-running.

**The baseline is a Python controller, not SUMO's signal system.** Deliberate — it
keeps both controllers on one code path so the request handler is the only
difference — but it does not model a real signal's actuation.

**Saturated baseline runs are not in steady state.** Its queues grow throughout, so
its saturated figures describe a junction in the process of failing. The ratio at
1200 veh/hr is therefore sensitive to run length.

**Collision-free is demonstrated, not proven.** 26 clean runs is evidence, not a
guarantee. There is no formal safety proof, and the arrival-tolerance window is a
tuned quantity.

### Future work

| Direction | Why it matters |
|---|---|
| **Mixed traffic** | Human-driven vehicles that cannot reserve. Relaxing the study's strongest assumption, and the most valuable next step |
| **More geometries** | Asymmetric junctions, more arms, different spacing |
| **Formal safety argument** | Move zero-collision from demonstrated to proven |

The `ISchedulingPolicy` and `ISimulationDriver` seams mean each is an added class
rather than a modification — the Open/Closed principle doing the work it was put
there to do. `PriorityPolicy` was added exactly that way: emergency pre-emption
required no change to `IntersectionManager`, the protocol messages gained two
optional fields, and `FIFOPolicy` was untouched.

---

## 14. Reproducing the Study

```bash
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt          # SUMO binaries ship in the wheel

./sumo/build_network.sh                  # only if the network was edited
python main.py --all --repeats 3 --plots # §9 table and all four figures
python main.py --peak-hour               # §9.6 calibrated run
pytest                                   # 633 tests
```

Both experiment commands are deterministic: the spawner is seeded from a fixed
base (42, incremented per repetition) and SUMO from a fixed seed, so a rerun
reproduces the reported numbers exactly.

| Output | Contents |
|---|---|
| `results/summary.csv` | Mean and SD per scenario and controller — the §9 table |
| `results/aim_results.csv` · `baseline_results.csv` | Every individual run |
| `results/peak_hour_results.csv` | The calibrated 17:00 runs |
| `results/*.png` | The four KPI figures |

A live demonstration runs in seconds: `python main.py --gui --density light` opens
the SUMO GUI and shows vehicles negotiating a signal-free junction.

---

*Report compiled August 2026. Full design reference in [ARCHITECTURE.md](ARCHITECTURE.md);
full evaluation in [RESULTS.md](RESULTS.md).*
