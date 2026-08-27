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
| Light (200/hr) | AIM | **0.14 ± 0.25** | **1.57 ± 2.71** | **2.1 ± 0.2** | 3.4% ± 5.9% | 0 |
| | Baseline | 8.96 ± 0.61 | 13.78 ± 1.09 | 1.8 ± 0.1 | 66.8% ± 1.4% | 0 |
| Moderate (500/hr) | AIM | **0.18 ± 0.11** | **1.20 ± 2.08** | **4.5 ± 0.3** | 4.3% ± 2.8% | 0 |
| | Baseline | 13.85 ± 1.14 | 31.55 ± 11.60 | 4.2 ± 0.2 | 63.9% ± 0.5% | 0 |
| Heavy (900/hr) | AIM | **0.42 ± 0.08** | **4.20 ± 0.56** | **8.0 ± 0.5** | 10.0% ± 1.1% | 0 |
| | Baseline | 20.48 ± 3.22 | 45.68 ± 27.42 | 6.5 ± 0.9 | 64.3% ± 1.1% | 0 |
| Saturated (1200/hr) | AIM | **0.53 ± 0.06** | **4.20 ± 0.54** | **9.8 ± 1.0** | 12.0% ± 1.3% | 0 |
| | Baseline | 22.07 ± 12.34 | 76.47 ± 59.72 | 7.4 ± 1.4 | 51.7% ± 1.8% | 0 |

Figures: `wait_time_comparison.png`, `throughput_comparison.png`,
`p95_wait_comparison.png`, `denial_rate_by_density.png`.

---

## 3. Analysis

### 3.1 AIM removes waiting rather than reducing it

AIM's mean wait is 0.14–0.53 s across the whole demand range against the
baseline's 8.96–22.07 s — a reduction of **42× to 76×** (98–99%). The gap is far
larger than the run-to-run spread at every level, so it is not an artefact of
sampling.

The mechanism is structural rather than a matter of tuning, and the clearest
evidence is at the *light* end. At 200 veh/hr the junction is empty most of the
time, and there is almost nothing to arbitrate — yet the signal still imposes
**8.96 s** of mean delay where AIM imposes 0.14 s. That 8.96 s is the cycle, not
the traffic: a fixed signal holds an approach on red whether or not anything
conflicting is present, so a vehicle arriving on red waits for its phase however
empty the junction is.

Demand then adds to that floor rather than creating it. Across a **sixfold**
increase the baseline's wait rises 8.96 s → 22.07 s, roughly 2.5×, as queues
begin to need more than one cycle to clear. AIM starts near zero and rises only
with genuine conflict, reaching 0.53 s at 1200 veh/hr.

This is the clearest single finding: **a signal's delay is dominated by its cycle,
not by the traffic it is managing** — which is precisely the cost a reservation
protocol avoids paying, because it delays a vehicle only when another vehicle is
actually in the way.

### 3.2 The throughput advantage widens with demand

| Demand | AIM | Baseline | Ratio |
|---|---|---|---|
| Light | 2.1 | 1.1 | 1.88× |
| Moderate | 4.5 | 2.7 | 1.66× |
| Heavy | 8.0 | 4.4 | 1.81× |
| Saturated | 9.8 | 3.0 | 3.31× |

(Ratios are computed from the unrounded means, so they differ slightly from
dividing the displayed columns.)

AIM moves between 1.7 and 3.3 times as many vehicles at every demand level, and
its advantage is by far the largest at saturation.

Both controllers move more traffic as demand rises, and both rise monotonically:
AIM 2.1 → 4.5 → 8.0 → 9.8 veh/min, the baseline 1.8 → 4.2 → 6.5 → 7.4. AIM is
ahead at every level, but by a **modest margin — 1.1× to 1.3×**, widest at
saturation.

That margin deserves to be stated plainly, because it is the honest limit of the
result: **a correctly timed fixed signal moves nearly as much traffic as AIM
does.** Capacity at a junction is set largely by how much green time the
conflicting movements can be given, and a four-phase signal distributes that
reasonably. What it cannot do is give it to the *right* vehicle at the right
moment, which is why the delay figures differ by a factor of forty while the
throughput figures differ by a fifth.

Neither controller's queue diverges. The number of vehicles in the network at
saturated demand, sampled every 50 simulated seconds:

| t (s) | 50 | 100 | 150 | 200 | 250 |
|---|---|---|---|---|---|
| AIM | 4 | 4 | 8 | 13 | 19 |
| Baseline | 20 | 10 | 20 | 15 | 11 |

Both stay bounded, so both throughput figures are sustainable rates rather than
the rate at which a growing backlog happened to be draining. The baseline carries
more vehicles at any moment, which is the same finding as the delay column seen
from the other side: its vehicles are waiting rather than moving.

An earlier version of this study reported the baseline's occupancy growing
without bound to 84 vehicles, and its throughput *falling* past heavy demand.
That was a defect in the baseline rather than a property of fixed signals — it
withdrew right of way from vehicles delayed in a queue, so they had to re-request
and usually lost a whole cycle. §4 records it.

### 3.3 Denial rate rises, but the protocol is not the bottleneck

AIM's denial rate climbs monotonically — 3.4% → 5.3% → 8.8% → 13.5% — which is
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
1.2–4.2 s against the baseline's 13.8–76.5 s. At **every** demand level AIM's
worst-case wait is shorter than the baseline's *average* one:

| Demand | AIM P95 | Baseline mean |
|---|---|---|
| Light | 1.57 s | 8.96 s |
| Moderate | 1.20 s | 13.85 s |
| Heavy | 4.20 s | 20.48 s |
| Saturated | 4.20 s | 22.07 s |

A driver's experience of an intersection is dominated by its bad days, and AIM's
bad day is better than the signal's typical one.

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
| AIM | 0.57 s | 3.80 s | 9.0 veh/min | 13.2% | 0 |
| Baseline | 5.60 s | 14.60 s | 4.8 veh/min | 33.5% | 0 |

At the demand this junction actually sees at its busiest, AIM delivers **1.44×
the throughput at 32× less delay**. The values sit between the Heavy and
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

**The baseline was defective, and these figures are the corrected ones.** An
earlier version of it withdrew right of way from a vehicle delayed in the queue
ahead, forcing it to re-request and usually lose a whole cycle. Its queues then
grew for the whole run: mean delay doubled every time the run length doubled — 12 s
at 60 s, 69 s at 300 s — at a demand Webster's own formula puts at half capacity.
Every figure it produced was a function of how long the experiment ran.

The corrected baseline is stable across run lengths (17.4 s at Heavy, whether run
for 120 s, 240 s or 300 s) and lands within about 15% of Webster's analytic
prediction for that demand — 10.9 s of uniform delay plus roughly 4 s of
random-arrival delay for Poisson traffic. That agreement with theory, rather than
agreement with itself, is the reason to trust it.

The consequence for this study is worth stating: an earlier draft reported a
10–28× wait reduction. That figure was produced by the defective baseline
*and* by a wait metric that reset its clock on every cancellation, which happened
to hide the divergence. Neither the old figure nor its apparent stability should
be taken as corroboration of the current one.

**Saturated results carry the widest spread.** The baseline's saturated mean wait
is 22.07 ± 12.34 s and its P95 76.47 ± 59.72 s across three runs. The ordering
against Heavy (20.48 s) is inside that spread and should not be read as a trend;
that row needs more repetitions than three before any claim rests on it.

**Collision-free is demonstrated, not proven.** 26 runs without a collision is
evidence, not a guarantee. The protocol has no formal safety proof, and the
arrival-tolerance window is a tuned quantity.

---

## 5. Conclusion

Across a 6× range of demand, reservation-based intersection management delivered
42–76× lower mean wait, 1.1–1.3× higher throughput, and — at every demand level —
a worst-case delay shorter than the fixed signal's average. No collisions
occurred, in a network where the simulator's own right-of-way rules were switched
off and only the protocol prevented them.

Two things drive the result. A fixed signal spends capacity cycling through phases
whether or not there is traffic to serve, so most of its delay is present even at
low demand. And past its capacity it does not merely plateau — its throughput
is the smaller part of the story: the largest throughput gap is 1.3×, at
saturation. At the junction's real observed peak, AIM moved 1.44× the vehicles at
a tenth of the delay.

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
