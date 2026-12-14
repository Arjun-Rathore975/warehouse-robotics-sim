# Warehouse Robotics Simulation
[![Tests](https://github.com/Arjun-Rathore975/warehouse-robotics-sim/actions/workflows/ci.yml/badge.svg)](https://github.com/Arjun-Rathore975/warehouse-robotics-sim/actions/workflows/ci.yml)
Multi-robot warehouse simulation in MATLAB/Simulink: conflict-free path planning, task allocation, and an AI operations analyst.

**Status:** work in progress (MathWorks Global Student Challenge 2026, Robotics track). Solo entry by Arjun Rathore, first-year Mechatronic Engineering, University of Sydney.

## Headline result so far

![Naive vs conflict-free planning](results/step4_naive_vs_reservation.png)

When every robot plans its shortest route on its own, collisions grow faster than the fleet does. A space-time reservation table (Cooperative A*, Silver 2005) removes them all for under 1% extra travel time.

| Robots | Collisions, independent A* | Collisions, reservation table | Extra travel time | Runs with a planning failure |
|---:|---:|---:|---:|---:|
| 2  | 0.1  | 0 | 0.0% | 0% |
| 4  | 2.6  | 0 | 0.1% | 0% |
| 6  | 3.7  | 0 | 0.1% | 0% |
| 8  | 8.9  | 0 | 0.3% | 0% |
| 10 | 15.5 | 0 | 0.5% | 0% |
| 12 | 24.6 | 0 | 0.6% | 0% |
| 14 | 31.1 | 0 | 0.7% | 1% |

*100 random job sets per fleet size; the same jobs are given to both planners.*

## How it works

| Step | Script | What it does |
|---|---|---|
| 1 | `step1_layout.m` | 25 m x 40 m warehouse grid: shelves, 160 pick cells, 4 packing stations, 6 chargers |
| 2 | `step2_astar.m` | Own A* implementation vs Dijkstra: same 42 m path, 93% fewer cells expanded |
| 3 | `step3_naive_multirobot.m` | Every robot runs A* alone: collisions counted and measured with Monte Carlo |
| 4 | `step4_reservation_table.m` | Space-time A* plus a shared reservation table: zero collisions | 
| 5 | `step5_lifelong.m` | Lifelong operation: non-stop orders, Windowed Cooperative A*, throughput vs fleet size |
| 6 | `step6_allocation.m` | Task allocation: random vs greedy vs optimal (Hungarian) matching, 3 seeds each |

![A* vs Dijkstra](results/step2_astar_vs_dijkstra.png)

### Key ideas
- **Occupancy grid:** the warehouse is a logical matrix (true = shelf or wall), with 1 cell = 1 m.
- **A\*:** expands the open cell with the lowest f = g + h. h is the Manhattan distance, which never overestimates, so the path is optimal. Dijkstra is the same code with h = 0.
- **Conflicts** (MAPF terms, Stern et al. 2019): *vertex* (two robots in the same cell at the same time) and *swap* (two robots pass through each other head-on).
- **Space-time A\*:** the search state is (cell, time) and robots may wait. The heuristic is the true BFS distance around shelves.
- **Prioritised planning:** robots plan in order, and each one books its cells in a reservation table `occ(cell, t)`. Later robots plan around the bookings.
- **Assumption:** robots leave the floor when they reach their packing station ("disappear at target").

## Step 5: lifelong operation (how many robots does this warehouse need?)

Robots now work non-stop for 8 simulated minutes: pick → pack → next order.
Every 3 s they replan the next 16 s with Windowed Cooperative A* (rolling
horizon) and a shared reservation table. Priority goes to robots that are
picking/packing, then to whoever has waited longest. If a robot gets boxed in,
the round is replanned with it first; a last-resort mode where every robot holds
its cell until it plans guarantees zero collisions.

Assumptions: 1 m/s robots, 3 s pick, 10 s packing per order, 4 packing stations
(at most 1,440 orders/hour).

![Lifelong operation](results/step5_lifelong.gif)

| Robots | Orders/h | Per robot | % of ideal | Time waiting | Collisions |
|---:|---:|---:|---:|---:|---:|
| 4  | 214  | 53.6 | 102% | 0.0%  | 0 |
| 8  | 411  | 51.4 | 98%  | 3.4%  | 0 |
| 16 | 754  | 47.1 | 90%  | 7.6%  | 0 |
| 24 | 994  | 41.4 | 79%  | 14.5% | 0 |
| 32 | 1157 | 36.2 | 80%  | 24.7% | 0 |
| 40 | 1269 | 31.7 | 88%  | 24.1% | 0 |

![Throughput vs fleet size](results/step5_throughput.png)

**Finding:** up to ~16 robots the fleet scales almost perfectly. Beyond ~24, each
extra robot adds less than half its ideal output as traffic grows, and at 40
robots throughput approaches the packing stations' limit. For this layout,
~24 robots is the sweet spot; past that, adding a packing station helps more
than adding robots.

*Single-seed results: e.g. 28 robots scored below 24 due to run-to-run variation.
Step 8 repeats each fleet size over many seeds.*

## Step 6: task allocation (which robot takes which order?)

A pool of 30 open orders, handed out three ways (3 random seeds each):
- **Random:** any open order, any packing station (baseline)
- **Greedy:** nearest order, nearest station
- **Optimal:** every 3 s, robots heading to a pick are re-matched to open orders
  to minimise *total* distance (Hungarian algorithm, `matchpairs`); stations are
  chosen by distance **plus** the queue already heading there

| Robots | Random | Greedy | Optimal | Optimal vs random |
|---:|---:|---:|---:|---:|
| 8  | 411  | 514 | 500  | +22% |
| 16 | 757  | 789 | 949  | +25% |
| 24 | 1043 | 989 | 1183 | +13% |
| 32 | 1186 | 1157 | 1275 | +8% |

*Orders per hour, mean of 3 seeds.*

![Task allocation](results/step6_allocation.png)

**Findings**
- Greedy helps small fleets but **backfires as the fleet grows**: sending every
  robot to its nearest station creates queues (30% of robot time spent waiting at
  32 robots), and it falls below random at 24+ robots.
- Optimal matching with queue-aware stations is best from 16 robots up, and cuts
  order lead time at 24 robots from 139 s to **97 s (30% faster deliveries)**.
- At 8 robots greedy and optimal are within run-to-run variation.

## Step 7 – One robot in Simulink + Stateflow
Steps 1–6 treat robots as dots hopping one cell per second. Step 7 builds a
full model of one robot to check that assumption. The model is generated by a
script (`build_robot_model.m`), so no blocks are placed by hand:
- **Stateflow chart:** job logic (Idle → ToPick → Picking → ToPack → Packing,
  going to the charger when the battery drops below 30% and charging to 90%)
- **Navigator:** A* path (same planner as step 2) + Pure Pursuit path following
- **Dynamics:** differential drive with motor lag, acceleration and wheel-speed limits
- **Battery:** drains with speed, charges at the charger

| Metric (10 min run) | Value |
|---|---|
| Jobs completed | 6 |
| Distance driven | 419 m |
| Effective speed while driving | 0.93 m/s |
| Time charging | 11.3% |
| Shelf collisions | 0 |

**Takeaway:** the grid model's 1 m/s assumption is ~7% optimistic once
acceleration and cornering are included, so real-world throughput would be
roughly 7% below the step 5 curve.

![Step 7](results/step7_robot.png)

## Step 8 – Robustness: what happens when things go wrong?
Real warehouses have spills, blocked aisles and broken robots. Step 8 adds
disruptions to the simulator and measures the cost (24 robots, optimal
allocation, 5 seeds each, 15-minute runs):

| Disruption | Throughput change |
|---|---|
| Central aisle closed for 5 min | −8.7% |
| **East access lane closed for 5 min** | **−27.8%** |
| 1 robot breaks down (4% of fleet) | −1.3% |
| 3 robots break down (12.5%) | −7.5% |
| 6 robots break down (25%) | −18.7% |

0 collisions and no gridlock in all 70 runs.

**Findings**
- The **east access lane is the critical link**: closing it costs 3× more than
  closing the central aisle. A second route there would be the best layout upgrade.
- **Graceful degradation**: losing 25% of the fleet costs only 19% of throughput,
  because at 24 robots the packing stations are already near their limit.
- Throughput is **back to normal within ~45 s** after an aisle reopens.

![Disruptions](results/step8_disruptions.png)

Repeating the fleet-size curve over 5 seeds gives tight error bars (±1–2%):

![Fleet error bars](results/step8_fleet_errorbars.png)

## Step 9 – AI operations analyst: the LLM proposes, the simulator decides
The simulator measures where robots lose time; an LLM reads those
measurements and proposes layout changes. Nothing it says is trusted:

1. **Diagnosis** – 3 runs record where robots stand waiting. All 8 worst
   spots were queues at the packing stations (columns 37–38), not aisles.
2. **Proposals** – Gemini gets a text map, the hotspots, the station loads
   and the rules (`results/step9_prompt.txt`) and replies in JSON.
   A rule-of-thumb proposer runs alongside as a baseline.
3. **Guardrails** (`src/apply_actions.m`) – fixed rules the LLM can't argue
   past: only allowed actions, legal station spots, ≥80% of storage kept,
   everything still reachable. Covered by unit tests.
4. **Evidence** – each change runs on the same 5 seeds as the current
   layout; accepted only if the paired gain is significant (t > 2.78).
   The recommendation is the best gain per unit of cost
   (1 extra station = 1, 5% of storage lost = 1).

| Same budget | Best rule of thumb | Best LLM |
|---|---|---|
| +1 station | +13.7% | – |
| +2 stations | +19.4% (next to the busiest stations) | **+34.5%** (on the west wall) |

**Recommended:** two stations on the west wall – 1186 → 1596 orders/h with no
storage lost. The rule of thumb shortens the queues; the LLM noticed that
robots picking from the left-hand shelves were crossing the whole warehouse
to pack. Cutting cross-aisles through the shelves cost storage for no
significant gain. Gemini's reply is saved in `results/step9_llm_reply.txt`,
so the result can be reproduced without an API key.

![Step 9](results/step9_analyst.png)

## Step 10 – Automatic tests + CI
`tests/test_warehouse.m` has 13 tests, each checking a promise the project makes:

| Area | What is checked |
|---|---|
| Layout | walls closed, no station inside a shelf, every pick cell next to a shelf, every station reachable |
| A* | 20 random trips: valid path, never through a shelf, true shortest length (= BFS), never searches more than Dijkstra; no-path case |
| Collisions | vertex, swap and "robot has docked" cases counted correctly |
| Space-time A* | a robot waits when the corridor ahead is reserved |
| Fleet planning | 12 robots × 3 seeds: zero collisions, every robot visits its pick and ends at its drop |
| Lifelong sim | zero collisions with all 3 allocation policies; same seed → same result; no robot enters a closed aisle; broken robots stay put |

GitHub Actions (`.github/workflows/ci.yml`) installs MATLAB and runs all tests
on every push. Its first run caught a real problem: the repo held an older
`lifelong_sim.m` than the one the Step 8 results came from.

Run locally: `runtests('tests')`

## Known limitations (next steps)
- Prioritised planning is **not complete**: at 14 robots, 1% of runs had a robot that couldn't find a path because higher-priority robots blocked it. Smarter priority ordering is planned.
- Robots in steps 1–6 are grid cells moving at 1 cell/s. Step 7 shows real dynamics average 0.93 m/s, so those throughput numbers are ~7% optimistic.

## Roadmap
- [x] Warehouse grid and own A*
- [x] Naive multi-robot baseline with collision counting
- [x] Conflict-free planning (reservation table)
- [x] Lifelong operation (continuous orders) and throughput vs fleet size
- [x] Task allocation: random vs greedy vs optimal (Hungarian) matching
- [ ] Battery-aware scheduling and charging
- [x] Simulink and Stateflow robot model (differential drive, Pure Pursuit)
- [x] AI operations analyst (LLM proposes, deterministic checks verify): +34.5% with the same station budget
- [x] Unit tests and CI
- [x] Robustness: blocked aisles, robot breakdowns, error bars

## How to run
Open MATLAB in this folder and run the step scripts in order. Steps 1–6 use plain MATLAB only (`matchpairs` is built in). Steps 5–6 take a few minutes each.  Step 7 needs Simulink + Stateflow and builds the model automatically. Step 8 takes about 5 minutes. Tests: runtests('tests')  Step 9: run `step9_ai_analyst` (uses the saved Gemini reply; set MODE = 'api' to call an LLM directly).

## References
1. D. Silver, "Cooperative Pathfinding," AIIDE 2005.
2. R. Stern et al., "Multi-Agent Pathfinding: Definitions, Variants, and Benchmarks," SoCS 2019.
3. P. Wurman, R. D'Andrea, M. Mountz, "Coordinating Hundreds of Cooperative, Autonomous Vehicles in Warehouses," AI Magazine 2008.
4. J. Li et al., "Lifelong Multi-Agent Path Finding in Large-Scale Warehouses," AAAI 2021.
