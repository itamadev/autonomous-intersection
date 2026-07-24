# Design Review — Speaker Notes
**Autonomous Intersection Manager · Course 20973 · Michal Brasal**

---

## Slide 1 — Title

"Hello everyone. My name is Michal Brasal and today I'm presenting the Design Review for my Course 20973 project — the Autonomous Intersection Manager, or AIM, running in CARLA Town05.

The core idea is this: traffic lights are a legacy technology. In a world of connected autonomous vehicles, every car knows exactly where it's going, how fast it's traveling, and when it will arrive at an intersection. AIM exploits this to replace traffic signals entirely with a **reservation-based protocol** — where vehicles negotiate passage directly with an intersection manager agent.

Let me walk you through the full design."

---

## Slide 2 — Project Requirements

"Let me start with what the system needs to do.

**Functional requirements:** The system replaces traffic signals by having each VehicleAgent send a trajectory — a list of tile-time pairs — to an IntersectionManager, which either grants or denies passage within the same 50-millisecond simulation tick. The scheduling algorithm is pluggable, so we can swap between FIFO, priority, and other policies without changing any other code. And the Network Layer handles routing across multiple intersections.

**Technical requirements:** Everything runs on CARLA 0.9.15, Town05, in synchronous mode at 20 ticks per second. Development is on macOS; CARLA runs on Ubuntu. We need at least 80% branch test coverage — and critically, all 21 tests we have right now run with **zero CARLA installations** needed.

**Constraints for Phase 1:** single intersection, straight-through paths only. Turn trajectories are deferred to Phase 2 — I'll address why when I get to risks.

**Expected outcomes:** AIM should outperform Webster's formula at light and moderate density, with at least a 20% reduction in mean wait time."

---

## Slide 3 — The Problem with Traffic Signals

"Why does this project exist? Traditional traffic signals have three fundamental problems.

First, they operate on **fixed or adaptive cycles** that completely ignore real-time vehicle presence. Second — and this is the key insight — **vehicles stop even when there's zero crossing traffic**. In an autonomous vehicle world, that enforced latency is completely unnecessary. A vehicle knows its arrival time to the millisecond. Third, fixed cycles **waste 30 to 40 percent** of intersection capacity at light and moderate traffic densities.

The critical enabler is that connected autonomous vehicles share their trajectory data. Every car knows its speed, its path, its arrival time. We can use that information to eliminate unnecessary stops entirely — which is exactly what AIM does."

---

## Slide 4 — The AIM Solution

"So here's the solution. AIM replaces the traffic light with a four-step protocol.

**Step one:** a vehicle detects the intersection within 50 meters and computes its tile-by-tile trajectory through the intersection. **Step two:** it sends a ReservationRequest to the IntersectionManager — this contains the exact tiles it will occupy at each timestep. **Step three:** the manager checks its ReservationTable for conflicts. If it's clear, it reserves those tiles and sends back a Grant with a speed profile. If there's a conflict, it sends a Deny with the earliest retry time. **Step four:** once the vehicle clears the intersection, it sends a Cancel — those tiles are freed immediately for the next vehicle.

Two key properties: execution is **decentralized** — each vehicle acts independently — but coordination is **centralized per intersection**. Each IntersectionManager has sole authority over its tile space. This gives us the scalability of decentralization without the consensus complexity of vehicle-to-vehicle negotiation."

---

## Slide 5 — 7-Layer Architecture

"The system is organized into **seven layers with strict unidirectional dependencies** — each layer depends only on layers below it. Let me walk through bottom to top.

**CARLA Simulation Layer** — the Unreal Engine 4 runtime. Physics, sensors, vehicle spawning.

**Interface Layer** — this is the most important seam in the design. `ICarlaInterface` is an abstract base class between all agent code and CARLA. `CarlaAdapter` implements it for live CARLA on Ubuntu; `CarlaSimMock` implements it for macOS and CI. No agent class imports 'carla' directly. Notice the badges on the right — everything above the Interface Layer is 'Mock OK', meaning it runs without CARLA. Only the Interface and CARLA layers require the simulator.

**State Layer** — shared data structures: TileGrid, ReservationTable with its RLock, VehicleState snapshots, and TrafficVolumeConfig loaded from real hourly traffic CSV data.

**Protocol Layer** — just four Python dataclasses: the message types agents exchange.

**Agent Layer** — split into two groups: on the left, VehicleAgent with its finite state machine, TrajectoryPlanner, and SpeedController. On the right, IntersectionManager, ConflictDetector, and the pluggable ISchedulingPolicy.

**Network Layer** — manages the graph of intersections and vehicle routing across them.

**Analytics Layer** — observes everything, computes KPIs, and generates comparison reports, completely decoupled from agent logic."

---

## Slide 6 — Reservation Protocol Flow

"This sequence diagram shows exactly what happens every 50-millisecond simulation tick.

The VehicleAgent sends a ReservationRequest — containing the trajectory, speed, and arrival time — to the IntersectionManager.

**Grant path:** the manager calls `find_conflict()` on the ReservationTable. If it returns None — no conflict — the manager atomically reserves those tiles under the RLock and sends back a ReservationGrant with a speed profile and confirmed arrival time. The vehicle follows the speed profile and, on clearance, sends a Cancel that immediately releases those tiles.

**Deny path:** `find_conflict()` returns a conflicting TileTimePair. The manager sends a ReservationDeny with the earliest retry time. The vehicle decelerates, waits, then re-requests with an adjusted trajectory.

The **tick execution order** is important: WorldStateProvider refreshes first so all agents see a consistent snapshot of the world. Then vehicles tick, then managers purge expired reservations, then DataCollector logs throughput, and finally CARLA advances its physics engine one step."

---

## Slide 7 — Simulation Scenarios

"We'll run **four traffic density scenarios**, all in CARLA Town05, in synchronous mode at 20 ticks per second. Each run is 5 minutes, repeated 3 times for statistical validity. Every scenario runs twice — once with AIM, once with Webster's fixed-signal baseline using the same spawn patterns.

**Light — 200 vehicles per hour.** This is where AIM should clearly win. Conflicts are rare, almost every request is granted immediately, and the gap versus Webster's fixed cycles should be stark. Target: denial rate under 5%, mean wait time under 4 seconds.

**Moderate — 500 vehicles per hour.** This is the primary comparison point. Conflicts start emerging, and this is where the AIM versus Webster gap is most informative. We're targeting at least a 20% reduction in mean wait time here.

**Heavy — 900 vehicles per hour.** AIM is under pressure. Denial rate rises, the manager processes back-to-back requests. Webster's fixed cycle starts looking more competitive.

**Saturated — 1,200 or more vehicles per hour.** Pure stress test. We expect both systems to operate near their throughput ceiling. If AIM doesn't win here, that's a valid research finding — it reveals the single-manager bottleneck — not a failure."

---

## Slide 8 — Design Decision 1: Management Architecture

"Our first and most fundamental decision: how should the intersection be managed?

We chose **centralized management per intersection** — one IntersectionManager per intersection holds sole authority over its tile space. The key benefits: single source of truth with no consensus required, a clean conflict model with one lock and one table, and it's directly testable without a simulator.

The rejected alternative was **fully decentralized vehicle-to-vehicle negotiation** — vehicles broadcast trajectories to each other and resolve conflicts via distributed consensus. While that sounds more realistic for long-term V2V research, the implementation complexity is prohibitive. Consensus under concurrent requests requires distributed locking or leader election. Emergent behavior from N-times-N vehicle interactions is extremely hard to test and reproduce. It also violates Single Responsibility — each vehicle would need to both drive and coordinate.

The trade-off we're accepting: a single point of failure per intersection, in exchange for a dramatically simpler, fully testable design. The system still scales horizontally — each intersection is independently managed."

---

## Slide 9 — Design Decision 2: CARLA Interface Abstraction

"This is arguably the **most impactful single architectural decision** in the project.

We defined an abstract base class — `ICarlaInterface` — that sits between all agent code and CARLA. `CarlaAdapter` is the live implementation for Ubuntu. `CarlaSimMock` is a complete in-memory stub for macOS and CI.

The result: 21 unit tests run on macOS with zero CARLA installations. The full agent layer — VehicleAgent FSM, ConflictDetector, FIFOPolicy — is testable without a simulator. This satisfies the Dependency Inversion principle. And the mock lets us inject arbitrary vehicle states, which means we can test edge cases that would be nearly impossible to reproduce in a live simulation.

The rejected alternative was direct CARLA API calls from agent code. That makes it impossible to test without a live CARLA server, forces all development onto Ubuntu or Windows, and tightly couples agent logic to a concrete third-party library. None of that is acceptable for a solo project with macOS as the primary development environment."

---

## Slide 10 — Design Decision 3: Pluggable Scheduling Policy

"Third decision: how should the grant algorithm work?

We defined `ISchedulingPolicy` — an abstract interface with a single method: `evaluate(request, table, current_time)` returning either a Grant or a Deny. The algorithm is injected at construction time. Swapping from FIFO to Priority requires **zero changes** to IntersectionManager, ConflictDetector, or any other class.

**FIFOPolicy** is implemented: first-come, first-served. If find_conflict returns None, grant. Otherwise deny with a 1-second retry offset. This is our primary evaluation baseline.

**PriorityPolicy** is planned for Phase 2: emergency vehicles pre-empt existing grants. **GreedyLookAhead** is optional — it looks ahead to optimize throughput. These are bonus work, clearly marked as such.

The rejected alternative was hardcoding the grant algorithm inside IntersectionManager. That violates Open/Closed — adding any new policy requires modifying tested code. More critically, it makes **comparative benchmarking impossible**, which is central to our evaluation plan."

---

## Slide 11 — Additional Design Decisions

"Three more decisions worth discussing.

**Sync vs async communication:** we chose synchronous — request and response in the same tick. This gives us determinism: same inputs always produce the same outputs. Async message queues would introduce timing-dependent bugs that are hard to reproduce, and they're inconsistent with CARLA's synchronous simulation mode.

**Tile grid granularity:** we chose a configurable N×N grid, defaulting to 10×10. At Town05's roughly 15-meter intersections, that gives 1.5-meter tiles — smaller than vehicle width. Conflict detection is O(1) per tile via dictionary lookup. Continuous polygon overlap testing is more precise but computationally expensive at 20 ticks per second with many vehicles.

**State management:** mutable ReservationTable with RLock versus an immutable append-only event log. The mutable dictionary gives O(1) conflict lookup. The reentrant lock handles the grant-plus-cleanup atomic operation correctly. An event log pattern suits distributed databases — it's overkill for a bounded 5-minute simulation run."

---

## Slide 12 — SOLID Principles in Practice

"The architecture maps cleanly onto all five SOLID principles. This is worth 15% of the implementation grade, so I want to make sure it's concrete.

**Single Responsibility:** ConflictDetector only detects conflicts. SpeedController only controls speed. DataCollector only records events. IntersectionManager only orchestrates — it delegates the actual conflict check to ConflictDetector and the grant decision to ISchedulingPolicy.

**Open/Closed:** IntersectionManager is closed for modification, open for extension via ISchedulingPolicy. Adding GreedyLookAheadPolicy requires zero changes to any existing class.

**Liskov Substitution:** CarlaAdapter and CarlaSimMock are fully substitutable implementations of ICarlaInterface — anywhere you pass one, you can pass the other. FIFOPolicy and PriorityPolicy are substitutable via ISchedulingPolicy.

**Interface Segregation:** ICarlaInterface covers only what agents need — not the full CARLA API surface. ISchedulingPolicy has a single method. No agent depends on an interface it doesn't use.

**Dependency Inversion:** VehicleAgent depends on ICarlaInterface, not CarlaAdapter. IntersectionManager depends on ISchedulingPolicy, not FIFOPolicy. High-level logic is never coupled to low-level details."

---

## Slide 13 — Preliminary Prototype

"Phase 1 core logic is fully implemented and tested on macOS — no CARLA required.

21 unit tests are passing. The VehicleAgent FSM works end-to-end through all five states. ConflictDetector has 8 edge-case tests including simultaneous requests from multiple vehicles. FIFOPolicy is deterministic. CarlaSimMock records every API call so we can assert on exactly what the agent did. ReservationTable's RLock thread safety is verified under concurrent access. And we have a real-time pygame visualiser that renders the tile grid and reservation status live.

On the right you can see a schematic of what the visualiser shows. Blue tiles are reserved by a granted vehicle approaching from the left. Amber tiles are contested — where a second vehicle approaching from the top has been denied, because those tile-time pairs are already locked. This is exactly the grant-versus-deny logic playing out spatially.

**Bottom line: 21 tests, 100% pass, zero CARLA installations. The full FSM is covered via CarlaSimMock on macOS.**"

---

## Slide 14 — Evaluation Plan & KPIs

"How will we measure success?

Our primary KPIs: **mean wait time** — from vehicle approach to clearance, in seconds. **P95 wait time** — the 95th percentile, which captures tail latency and matters in real traffic. **Throughput** in vehicles per minute. And **denial rate** as a percentage of total requests.

The baseline is **Webster's formula**: C = (1.5L + 5) divided by (1 minus Y), where L is total lost time per cycle and Y is the total flow ratio. This is the industry-standard fixed-signal timing formula. We run the identical ScenarioRunner scenarios with Webster timing to get a direct comparison.

Success thresholds per scenario: light density — denial rate under 5%, wait time under 4 seconds. Moderate — our 20% wait time improvement target. Heavy — we expect AIM's advantage to narrow but hold. Saturated — this is a research observation, not a pass/fail metric. Knowing where AIM breaks down is itself a valuable finding."

---

## Slide 15 — Current Status & Timeline

"Week 1 is complete. All Phase 1 components are built and tested on macOS: the full 7-layer architecture, all four protocol message types, the VehicleAgent FSM, IntersectionManager, ConflictDetector, FIFOPolicy, CarlaSimMock, WorldStateProvider, and the pygame visualiser. 21 tests passing.

Looking ahead:

- **Weeks 2–3:** CarlaAdapter integration — wiring the live CARLA connection, smoke tests on Ubuntu.
- **Week 3:** Complete TrajectoryPlanner for straight-through paths.
- **Weeks 4–5:** Scenario execution — running all four density scenarios on Ubuntu with CARLA.
- **Weeks 5–6:** Network layer expansion, multi-intersection routing.
- **Weeks 6–7:** Analytics and baseline comparison — generating the Webster vs AIM comparison tables and plots.
- **Week 7:** Phase 2 scope if time allows — turn trajectories, PriorityPolicy.
- **Week 8:** Final evaluation, report writing, and submission."

---

## Slide 16 — Risks & Mitigations

"Let me be upfront about the risks.

**CARLA installation complexity — MEDIUM.** CARLA 0.9.15 requires a specific Python version and Ubuntu build environment. Setup failures could delay Phase 2 by 1 to 2 weeks. Mitigation: macOS-first development means CarlaSimMock covers all core logic, so the CarlaAdapter is just concrete API calls — we know exactly what it needs to implement.

**Ubuntu phase delay cascade — HIGH.** If CARLA setup slips, it cascades directly into the scenario run and analysis timeline. Mitigation: milestone gates lock Phase 1 scope. There's no discovery work waiting on Ubuntu readiness.

**Turn trajectory planning — MEDIUM.** CARLA's waypoint API for curved paths is complex. Mitigation: Phase 1 proves straight-through paths with a clear extension point in TrajectoryPlanner. Turns are explicitly deferred to Phase 2.

**Scope creep — HIGH.** Optional extensions could consume the core timeline if not strictly bounded. Mitigation: ISchedulingPolicy explicitly marks what's optional. The core deliverable is FIFO versus Webster — everything else is bonus.

**Test coverage at 80% — MEDIUM.** Requires systematic effort across all components. Mitigation: tests are written alongside each component. 21 passing already; CarlaSimMock enables full FSM coverage without CARLA.

**AIM performance at saturation — LOW risk.** Because it's expected. If AIM doesn't outperform Webster at very high density, that's a valid research finding — it reveals the single-manager throughput ceiling. AIM winning at light and moderate density is the core thesis."

---

## Slide 17 — Questions

"That's the full design review for the Autonomous Intersection Manager.

To summarize: a 7-layer architecture with strict unidirectional dependencies, all five SOLID principles mapped to concrete classes, four design decisions documented with trade-offs and rationale, a complete Phase 1 prototype with 21 tests running on macOS, and a clear 8-week roadmap to full CARLA evaluation.

I'm happy to take any questions."

---

## Quick Reference — Key Numbers to Remember

| Fact | Value |
|------|-------|
| Simulation tick | 50ms (20 ticks/sec) |
| Tile grid | 10×10 (default) · 1.5m tiles at Town05 |
| Unit tests passing | 21 (macOS, 0 CARLA) |
| Traffic densities | 200 / 500 / 900 / 1,200+ veh/hr |
| Run duration | 5 min × 3 repetitions per scenario |
| Target improvement | ≥20% wait time reduction at moderate density |
| Test coverage target | ≥80% branch coverage |
| Architecture layers | 7 |
| Design decisions documented | 6 (3 main + 3 additional) |
| SOLID principles | All 5 mapped to concrete classes |
| Webster's formula | C = (1.5L + 5) / (1 − Y) |
| VehicleAgent FSM states | 5: IDLE → REQUESTING → GRANTED/DENIED → CLEARING → IDLE |
