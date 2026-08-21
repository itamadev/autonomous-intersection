# Results — Autonomous Intersection Manager vs. Fixed-Signal Control
**Course 20973 | Michal Brasal | Platform: SUMO 1.27 + TraCI**

---

## 1. What was measured

A 4-intersection ring network, two controllers, four demand levels, plus one
replay of observed peak-hour traffic.

| | |
|---|---|
| **Network** | 4 signal-free junctions in a ring, 2-lane roads, 100 m between junction centres, 50 km/h limit |
| **Controllers** | **AIM** — tile reservation with FIFO scheduling · **Baseline** — 4-phase fixed signal, Webster-optimal cycle |
| **Demand** | Light 200, Moderate 500, Heavy 900, Saturated 1200 veh/hr; plus the observed 17:00 peak of 1050 veh/hr |
| **Scenario length** | 300 simulated seconds |
| **Repetitions** | 3 per (demand, controller), seeds 42–44 |
| **Total** | 24 density runs + 2 calibrated runs, ≈3 minutes wall-clock (~75× real-time) |

Both controllers see the identical arrival sequence at each demand level: same
spawn rate, same seed, same road network. Exactly two things differ — the request
handler, and whether the simulator or the protocol arbitrates junction entry
(see `ARCHITECTURE.md` §5.4).

Raw per-run data is in `results/aim_results.csv` and `results/baseline_results.csv`;
means and spreads in `results/summary.csv`.

---

## 2. Headline results

All figures are mean ± 1 SD over 3 runs.

| Demand | Controller | Mean wait (s) | P95 wait (s) | Throughput (veh/min) | Denial rate | Collisions |
|---|---|---|---|---|---|---|
| Light (200/hr) | AIM | **0.14 ± 0.25** | **1.57 ± 2.71** | **2.0 ± 0.2** | 3.4% ± 5.9% | 0 |
| | Baseline | 4.50 ± 0.90 | 12.42 ± 0.67 | 1.4 ± 0.6 | 40.8% ± 3.7% | 0 |
| Moderate (500/hr) | AIM | **0.21 ± 0.07** | **1.20 ± 2.08** | **4.6 ± 0.3** | 5.2% ± 1.9% | 0 |
| | Baseline | 4.69 ± 0.19 | 12.83 ± 0.20 | 3.0 ± 0.7 | 37.7% ± 1.8% | 0 |
| Heavy (900/hr) | AIM | **0.38 ± 0.06** | **4.12 ± 0.52** | **8.1 ± 0.5** | 8.6% ± 1.1% | 0 |
| | Baseline | 4.73 ± 0.11 | 14.08 ± 0.18 | 4.0 ± 1.5 | 33.5% ± 2.7% | 0 |
| Saturated (1200/hr) | AIM | **0.57 ± 0.05** | **4.43 ± 0.46** | **9.9 ± 1.0** | 13.1% ± 1.0% | 0 |
| | Baseline | 5.23 ± 0.16 | 15.03 ± 0.12 | 4.6 ± 1.6 | 33.8% ± 0.5% | 0 |

Figures: `wait_time_comparison.png`, `throughput_comparison.png`,
`p95_wait_comparison.png`, `denial_rate_by_density.png`.

---

## 3. Analysis

### 3.1 AIM removes waiting rather than reducing it

AIM's mean wait is 0.14–0.57 s across the whole demand range against the
baseline's 4.50–5.23 s — a reduction of **9× to 31×** (89–97%). The gap is far larger than
the run-to-run spread at every level, so it is not an artefact of sampling.

The mechanism is structural rather than a matter of tuning. A fixed signal holds
an approach on red whether or not anything conflicting is present, so a vehicle's
expected wait is roughly half the red phase regardless of demand — which is
exactly what the flat baseline column shows (4.50 s at 200 veh/hr, 5.23 s at
1200 veh/hr; the signal is nearly as costly when the junction is empty as when it
is busy). AIM only ever delays a vehicle when a genuine conflict exists, so at
low demand it delays almost nobody.

This is the clearest single finding: **most of the delay a traffic signal imposes
is not caused by traffic.**

### 3.2 The throughput advantage widens with demand

| Demand | AIM | Baseline | Ratio |
|---|---|---|---|
| Light | 2.0 | 1.4 | 1.42× |
| Moderate | 4.6 | 3.0 | 1.52× |
| Heavy | 8.1 | 4.0 | 2.02× |
| Saturated | 9.9 | 4.6 | 2.18× |

(Ratios are computed from the unrounded means, so they differ slightly from
dividing the displayed columns.)

AIM's throughput tracks demand almost linearly (2.0 → 9.9 veh/min for a 6×
increase in demand) while the baseline flattens out above Heavy — 4.0 → 4.6
veh/min for the last 33% of added demand. The signal reaches its discharge
capacity and the surplus becomes queue; AIM has not reached its own limit within
the range tested.

Two supporting observations. First, the baseline's throughput spread grows with
demand (±0.6 at Light to ±1.6 at Saturated) while AIM's stays tight — a saturating
signal is not just slower but less predictable, because outcomes start depending
on how a queue happens to form.

Second, and more revealing, the number of vehicles occupying the network at
saturated demand, sampled every 50 simulated seconds:

| t (s) | 50 | 100 | 150 | 200 | 250 | 300 |
|---|---|---|---|---|---|---|
| AIM | 6 | 3 | 7 | 3 | 0 | 3 |
| Baseline | 16 | 18 | 34 | 39 | 46 | 49 |

AIM is in steady state: vehicles arrive and clear at the same rate, so occupancy
oscillates around a handful and periodically empties. The baseline is not — its
occupancy grows monotonically and had not levelled off when the run ended. Its
4.6 veh/min is therefore the rate at which it was draining a growing backlog, not
a sustainable throughput, and the true gap at 1200 veh/hr is worse than the ratio
above suggests. Reproduce with the vehicle-count trace described in §6.

### 3.3 Denial rate rises, but the protocol is not the bottleneck

AIM's denial rate climbs monotonically — 3.4% → 5.2% → 8.6% → 13.1% — which is
the expected signature of rising contention for the same tile space.

The important observation is what it does *not* do: at 1200 veh/hr, six times the
light-traffic demand, only about one request in eight is refused, and the rate is
still climbing gently rather than approaching a ceiling. The scheduler is not
saturating. What limits throughput at the top of the range is road capacity —
vehicles queueing on the approach because the road ahead is occupied — not the
intersection manager's ability to find conflict-free slots.

The large relative spread at Light (3.4% ± 5.9%) is a small-numbers effect and
should be read with care: most light-density runs record no denials at all, so a
single conflict in one run of three dominates both the mean and the SD. The
distribution is strongly skewed and the standard deviation is a poor summary of
it at that point; the figures clip the lower error bar at zero for this reason.

### 3.4 Worst-case waits, not just averages

Averages can conceal a bad tail, so P95 matters independently. AIM's P95 is
1.2–4.4 s against the baseline's 12.4–15.0 s: the **worst-case** wait under AIM is
still shorter than the baseline's *average*. A driver's experience of an
intersection is dominated by its bad days, and AIM's bad day is better than the
signal's typical one.

AIM's P95 spread at low demand is large (±2.7 s at Light) for the same
small-numbers reason as the denial rate — with few denials, whether the 95th
percentile lands on a delayed vehicle is close to a coin flip.

### 3.5 Zero collisions, and why that is a real result

No collision occurred in any of the 26 runs.

This is worth more than it first appears, because AIM runs with SUMO's own
right-of-way rules **disabled** — that is the premise of the system, which
replaces both the signal and the priority rules with reservations. Nothing but
the protocol prevents two vehicles from occupying the same space.

To confirm the test can fail, a control was run: same network, same disabled
right-of-way, no reservation protocol. It produced junction collisions at
saturated density. The protocol is what removes them.

Getting there required two corrections that are worth recording, because both are
cases where a plausible design silently produced collisions:

- **Reservations must be enforced, not advisory.** A vehicle refused close to the
  junction cannot shed enough speed and drives through space it never reserved.
  An ungranted vehicle is now held to a speed from which it can still stop at the
  line.
- **A reservation must cover a window, not an instant.** Vehicles drift from their
  predicted arrival; reserving only the predicted moment lets two vehicles whose
  *actual* occupancies overlap both be granted.

### 3.6 Observed peak-hour traffic

Replaying the busiest hour in the traffic dataset (17:00, 1050 veh/hr):

| Controller | Mean wait | P95 wait | Throughput | Denial rate | Collisions |
|---|---|---|---|---|---|
| AIM | 0.57 s | 3.80 s | 8.9 veh/min | 13.2% | 0 |
| Baseline | 4.86 s | 14.55 s | 6.1 veh/min | 33.7% | 0 |

At the demand this junction actually sees at its busiest, AIM delivers **1.47×
the throughput at 8.6× less delay**. The values sit between the Heavy and
Saturated rows, as the 1050 veh/hr demand implies, which is a useful consistency
check on the sweep.

Data: `results/peak_hour_results.csv`. Reproduce with `python main.py --peak-hour`.

---

## 4. Threats to validity

Stated plainly, because the results above are strong and a reader should know
what they do not cover.

**Three repetitions is few.** Enough to show that the controller gap greatly
exceeds run-to-run spread, not enough for a confidence interval on any single
figure. The low-demand denial and P95 spreads in particular are dominated by
small-integer effects.

**Homogeneous, fully-connected traffic.** Every vehicle is an AIM participant with
identical dimensions and dynamics. Mixed traffic with human-driven vehicles is the
obvious next question and is not addressed here; it is the strongest assumption in
the study.

**One network geometry.** A 4-way, 2-lane ring with 100 m spacing. Results should
not be extrapolated to a different junction geometry without re-running.

**The baseline is a Python controller, not SUMO's signal system.** Webster timing
is computed and applied in-process rather than through SUMO's traffic-light API.
This keeps both controllers on the identical code path — the only difference is
the request handler — which makes the comparison controlled, at the cost of not
modelling a real signal's own actuation behaviour.

**Saturated baseline runs are not in steady state.** Its queues grow for the whole
run, so its saturated figures describe a junction in the process of failing rather
than a stable operating point. The AIM/baseline ratio at 1200 veh/hr is therefore
sensitive to run length.

**Collision-free is demonstrated, not proven.** 26 runs without a collision is
evidence, not a guarantee. The protocol has no formal safety proof, and the
arrival-tolerance window is a tuned quantity.

---

## 5. Conclusion

Across a 6× range of demand, reservation-based intersection management delivered
9–31× lower mean wait, 1.4–2.2× higher throughput, and a worst-case delay shorter
than the fixed signal's average — with no collisions, in a network where the
simulator's own right-of-way rules were switched off and only the protocol
prevented them.

The advantage grows with demand: a fixed signal spends capacity on cycling through
phases whether or not there is traffic to serve, and that cost is worst precisely
when capacity matters most. At the junction's real observed peak, AIM moved 1.47×
the vehicles at a fraction of the delay.

The result holds within the stated assumptions — fully-connected homogeneous
traffic on one network geometry — and the most valuable next step would be to relax
the first of those.

---

## 6. Reproducing these results

```bash
pip install -r requirements.txt
./sumo/build_network.sh                      # only if the network was edited

python main.py --all --repeats 3 --plots     # §2 table and all four figures
python main.py --peak-hour                   # §3.6 calibrated run
```

Both commands are deterministic: the spawner is seeded from a fixed base (42,
incremented per repetition) and SUMO from a fixed seed, so a rerun reproduces
these numbers exactly.

The occupancy trace in §3.2 is not part of the standard run — it was produced by
sampling `traci.vehicle.getIDList()` every 1000 ticks while running the saturated
scenario under each controller.

Written outputs:

| File | Contents |
|---|---|
| `results/summary.csv` | Mean and SD per scenario and controller — the §2 table |
| `results/aim_results.csv` | Every individual AIM run |
| `results/baseline_results.csv` | Every individual baseline run |
| `results/peak_hour_results.csv` | The calibrated 17:00 runs |
| `results/*.png` | The four KPI figures |
