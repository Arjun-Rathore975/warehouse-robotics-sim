# Warehouse Robotics Simulation #GlobalStudentChallenge2026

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

## Known limitations (next steps)
- Prioritised planning is **not complete**: at 14 robots, 1% of runs had a robot that couldn't find a path because higher-priority robots blocked it. Smarter priority ordering is planned.
- Orders are assigned randomly. Smarter task allocation (nearest robot, optimal matching) comes next.
- Robots are grid cells moving at 1 cell/s. Simulink differential-drive dynamics come next.

## Roadmap
- [x] Warehouse grid and own A*
- [x] Naive multi-robot baseline with collision counting
- [x] Conflict-free planning (reservation table)
- [x] Lifelong operation (continuous orders) and throughput vs fleet size
- [ ] Task allocation: greedy vs optimal assignment vs battery-aware
- [ ] Simulink and Stateflow robot model (differential drive, Pure Pursuit)
- [ ] AI operations analyst (LLM proposes, deterministic checks verify)
- [ ] Unit tests and CI

## How to run
Open MATLAB in this folder and run the step scripts in order. Steps 1–4 use plain MATLAB only.

## References
1. D. Silver, "Cooperative Pathfinding," AIIDE 2005.
2. R. Stern et al., "Multi-Agent Pathfinding: Definitions, Variants, and Benchmarks," SoCS 2019.
3. P. Wurman, R. D'Andrea, M. Mountz, "Coordinating Hundreds of Cooperative, Autonomous Vehicles in Warehouses," AI Magazine 2008.
4. J. Li et al., "Lifelong Multi-Agent Path Finding in Large-Scale Warehouses," AAAI 2021.
