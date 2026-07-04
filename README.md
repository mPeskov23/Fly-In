*This project has been created as part of the 42 curriculum by mpeskov.*

# Fly-In

## Description

Fly-In is a multi-drone routing simulator. Given a map of interconnected zones
(a start hub, an end hub, and any number of intermediate hubs with capacity
and movement-cost rules), the program routes a fleet of drones from the start
zone to the end zone in as few simulation turns as possible.

The simulation respects:

- **Zone occupancy limits** (`max_drones`), with unlimited capacity at the
  start and end zones.
- **Connection capacity limits** (`max_link_capacity`) on every edge.
- **Zone-type movement costs**: `normal` and `priority` zones cost 1 turn to
  enter, `restricted` zones cost 2 turns (and cannot be "paused" on halfway —
  once a drone commits to a restricted transit it must arrive on the following
  turn), and `blocked` zones cannot be entered at all.
- **Turn-by-turn conflict resolution**, so drones never exceed a zone's or a
  connection's capacity, even when moving simultaneously.

The project is entirely custom: no graph library (`networkx`, `graphlib`,
etc.) is used anywhere — all graph, pathfinding, and scheduling logic is
implemented from scratch in an object-oriented style.

## Instructions

### Requirements

- Python 3.10+
- `pygame` (optional — only required for the graphical renderer; the
  simulation runs fully in `--no-gui` mode without it)

### Makefile targets

```bash
make install      # install project dependencies
make run          # run the simulation (see MAP= below)
make debug        # run the simulation under pdb
make clean        # remove __pycache__, .mypy_cache, etc.
make lint         # flake8 . && mypy . (with the mandated flags)
make lint-strict  # flake8 . && mypy . --strict
```

### Running a map directly

```bash
python3 main.py <map_file> [--no-gui] [--delay <ms>]
```

Examples:

```bash
python3 main.py maps/easy/01_linear_path.txt
python3 main.py maps/hard/01_maze_nightmare.txt --no-gui
python3 main.py maps/medium/02_circular_loop.txt --delay 300
```

- `--no-gui` disables the pygame window and prints the turn-by-turn log to
  stdout only.
- `--delay <ms>` controls the pause (in milliseconds) between turns in the
  GUI (default: 600ms).

The mandatory turn-by-turn movement log (`D<ID>-<zone>` / `D<ID>-<connection>`
per turn) is always printed to stdout, followed by a summary of the number of
drones routed, total turns, and drones/turn.

## Algorithm Choices and Implementation Strategy

Routing is split into two phases:

1. **Cooperative pre-planning (`SpaceTimeDijkstra`)** — Rather than routing
   drones independently and letting them collide at runtime, each drone's
   full path is planned in advance in a `(zone, turn)` state space (an
   extension of classic Dijkstra where a "node" is *being at a given zone at
   a given turn*, and edges include both real moves and 0-cost "wait in
   place" actions). Drones are planned **one at a time, in priority order**,
   against a shared reservation table (`(zone, turn) → occupancy` and
   `(connection, turn) → occupancy`). Once a drone's path is found it is
   committed to the table, so every subsequent drone is automatically routed
   around already-reserved slots. This is the standard *Cooperative
   Pathfinding* / *Prioritised Planning* technique: not globally optimal (the
   provably optimal algorithm, Conflict-Based Search, is exponential), but
   polynomial in the number of drones and very effective in practice.
2. **Execution (`Scheduler`)** — The planned paths (encoded as zone lists,
   with repeated zone entries representing intentional wait turns) are handed
   to the `Scheduler`, which advances the simulation one turn at a time,
   re-validating zone and connection capacity live (as a safety net against
   any fallback/replanned paths) and handling the two-turn, no-wait semantics
   of restricted-zone transits.

**Complexity.** For each drone, the planner's search space is `O(Z × T)`
states (`Z` zones, `T` turns), so planning all `N` drones sequentially is
`O(N × Z × T × log(Z × T))` with the binary heap. Reservation lookups and
capacity checks are `O(1)` dictionary operations. The `Scheduler` itself
processes each turn in `O(D + C)` (`D` drones, `C` connections). No paths are
recomputed once planned — the initial cooperative plan is cached and only a
narrow fallback re-plan (single-drone Dijkstra) triggers if a drone
unexpectedly runs out of path, which does not happen in normal operation.
Memory usage is dominated by the two reservation dictionaries, which grow
with the number of (zone/connection, turn) pairs actually used across all
drones' paths — negligible for the map sizes involved here.

**Why this beats a single-shortest-path approach:** sending every drone down
one shortest path causes queuing at every bottleneck zone/connection. The
cooperative planner instead lets later drones take slightly longer or
delayed routes so that the *fleet* clears in fewer total turns, which is what
the scoring system actually rewards.

## Visual Representation

The implementation provides visual feedback through two complementary paths:

- **Terminal output**: every turn's drone movements are printed in
  the mandated `D<ID>-<zone>` format.
- **Graphical interface (pygame)**: when the GUI is enabled (default, unless
  `--no-gui` is passed), a `Renderer` draws the zone graph (using each zone's
  `x`/`y` coordinates), animates drone positions turn-by-turn, and shows live
  occupancy counts on each zone. This makes it easy to visually confirm that
  capacity constraints and restricted-zone transit timing are being
  respected, and to see *why* a given routing strategy performs well or
  poorly on a given map topology.

Together these give both a fast, scriptable text output (useful for
benchmarking turn counts) and a graphical replay (useful for understanding
and debugging routing decisions).

## Resources

- [Python `heapq` documentation — used for the Dijkstra priority queue](https://docs.python.org/3/library/heapq.html)
- [`mypy` documentation](https://mypy.readthedocs.io/) and [`flake8` documentation](https://flake8.pycqa.org/) — used to satisfy the project's typesafety and linting constraints.

### AI usage disclosure

AI (Claude) was used during this project for:

- **Debugging two turn-count regressions** that caused the simulation to
  take more turns than the reference benchmarks: (1) a path-trimming bug
  where a drone's planned wait-at-start turns were silently shortened by one
  because both the planner's schedule-to-path conversion and
  `Drone.assign_path` each tried to strip the leading "current zone" entry;
  and (2) an off-by-one in the `Scheduler`'s restricted-zone transit timer,
  where the turn a drone commits to a 2-turn transit wasn't counted as the
  first of those two turns, silently adding one extra turn to every
  restricted-zone move. Both fixes were verified by comparing the
  `SpaceTimeDijkstra` planner's predicted `(zone, turn)` schedule against the
  `Scheduler`'s actual executed turns on isolated single-drone test cases
  before re-testing on the full multi-drone map.
- Drafting this README's structure and wording.

All AI-assisted changes were reviewed, traced through by hand against the
subject's movement/capacity rules, and tested against the provided maps
before being accepted — no AI-generated code was used without being
understood.
