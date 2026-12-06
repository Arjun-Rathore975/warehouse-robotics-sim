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

![A* vs Dijkstra](results/step2_astar_vs_dijkstra.png)

### Key ideas
- **Occupancy grid:** the warehouse is a logical matrix (true = shelf or wall), with 1 cell = 1 m.
- **A\*:** expands the open cell with the lowest f = g + h. h is the Manhattan distance, which never overestimates, so the path is optimal. Dijkstra is the same code with h = 0.
- **Conflicts** (MAPF terms, Stern et al. 2019): *vertex* (two robots in the same cell at the same time) and *swap* (two robots pass through each other head-on).
- **Space-time A\*:** the search state is (cell, time) and robots may wait. The heuristic is the true BFS distance around shelves.
- **Prioritised planning:** robots plan in order, and each one books its cells in a reservation table `occ(cell, t)`. Later robots plan around the bookings.
- **Assumption:** robots leave the floor when they reach their packing station ("disappear at target").

## Known limitations (next steps)
- Prioritised planning is **not complete**: at 14 robots, 1% of runs had a robot that couldn't find a path because higher-priority robots blocked it. Smarter priority ordering is planned.
- Jobs are one-shot. Real warehouses are *lifelong*: robots keep receiving new jobs (Li et al. 2021).
- Robots are grid cells moving at 1 cell/s. Simulink differential-drive dynamics come next.

## Roadmap
- [x] Warehouse grid and own A*
- [x] Naive multi-robot baseline with collision counting
- [x] Conflict-free planning (reservation table)
- [ ] Lifelong operation (continuous orders) and throughput vs fleet size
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
