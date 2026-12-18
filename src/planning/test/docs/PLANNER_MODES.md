# Primary planner modes for CRA comparisons

Select the online primary path-search policy in `src/cra/config/robot.yaml`:

```yaml
planning:
  planner_mode: combined # gng / rrt / combined
```

Restart the normal CRA launch after editing. No additional launch argument or
workspace path is required. `combined` preserves the previous graph-first
behavior. Invalid values fail at startup.

| Mode | Primary search | Typical trade-off |
| --- | --- | --- |
| `gng` | Search the stored joint roadmap with the configured graph algorithm and consider local connectors and alternative joint goals. | Reuses the stored graph; scene-valid connectivity and goal coverage can limit success. |
| `rrt` | Select a shared valid goal, then request RRT-Connect directly. No primary A* or graph-alternative path search is run. | Searches outside stored graph edges; sampling can time out or produce longer routes. Worker startup and fresh-scene certification add latency. |
| `combined` | Start with the configured graph algorithm. A definitive `NO_GRAPH_PATH`, a configured timeout, or a rejected graph path can request RRT. | Reuses valid graph routes; fallback adds search time. |

The current RRT implementation remains simulation-only, so selecting `rrt` or
`combined` on a physical-robot profile is rejected. `rrt` does not mean "move
despite invalid start/goal, UNKNOWN humans or manual STOP". It uses the same
bounded worker, two-scene certification, ownership checks and final Motion
handshake as the existing RRT fallback.

## What is shared and what is compared

For a graph-only comparison, use `planner_mode: gng` and set
`planning.astar.algorithm` to `astar`, `dijkstra`, or `combined`.
Dijkstra uses the same roadmap and validation, with a zero heuristic.
`dijkstra` and graph `combined` require `planning.astar.mode: incremental`.
Graph `combined` gives A* `primary_budget_s` seconds (10 by default), measured
across snapshot retries for the same planning request. It starts Dijkstra
after that deadline, or after a fresh, completed `NO_GRAPH_PATH` in
graph-only mode, using a new
snapshot subject to the same safety checks. The log records
`DIJKSTRA_FALLBACK`, the switch reason, and `GNG_DIJKSTRA` when it finds a
route. A valid A* result completed before the deadline keeps priority.

This graph policy is independent of the top-level `planner_mode: combined`,
which also enables RRT. The A*-timeout-to-RRT setting applies when the graph
algorithm is `astar`. With both combined modes selected, a definitive
`NO_GRAPH_PATH` from either graph algorithm can request RRT directly. With
`fallback_on_timeout: true`, Dijkstra also hands off to RRT after
`dijkstra_budget_s` seconds across snapshot retries. The timeout trigger
is `DIJKSTRA_BUDGET_EXHAUSTED`.

In `planner_mode: combined`, rejecting an A* or Dijkstra route at a waypoint
or edge also gives RRT the next attempt (`GRAPH_PATH_REJECTED`). Admission
still waits for a valid start, a valid goal and the normal Motion handshake.

These modes compare the **primary online path-search policy**, not GNG training
or a completely independent end-to-end RRT stack. All modes retain the same
target window, joint limits, collision geometry/margins, target GUI, goal
selection/IK recovery and Motion controller. Goal selection and visualization
still load existing workspace/graph data even in `rrt` mode; RRT path search
does not use its edges. No mode regenerates the stored graph.

`planning.astar.mode` remains the blocking/incremental scheduling choice. In
`rrt` mode, incremental scheduling applies only to goal selection: its status
is GOAL_SEARCHING and its recorded task is GOAL_SELECTION. The RRT worker is
already asynchronous. It is not secretly running A* in that mode.

Human Retreat and controller/contact fault recovery retain their existing
separate roles. In particular, special controller fault recovery can use the
existing graph-based recovery machinery; those SAFE_RECOVERY/SAFE_POSITION
motions are not primary-planner trials. RRT-only primary search failure does
not invoke the graph-based safe-position fallback. Report recovery episodes
separately when comparing policies. An invalid primary RRT start is rejected;
it is not permission to grow an RRT tree out of contact.

YAML `planning.human_avoidance.simulation_only_ignore_unknown` applies to GNG
and execution-capable RRT in MuJoCo. When enabled, either can start without
camera data before a human is observed. Loss of a human observation still
requires STOP until valid observations return. A fresh EMPTY observation can
reset the observed-human latch. Physical Planning always requires valid vision.
Compare planners with the same camera policy and inputs.

## Worker settings and old configurations

`planning.rrt` now contains budgets, visualization and retry settings; its
normal YAML mode switch is replaced by `planning.planner_mode`. There is no
need to set a second worker mode. RRT-only and combined use the same search
and validation budgets.

Older configurations without `planner_mode` still resolve legacy `rrt.mode`
or `rrt_shadow.enabled`. The explicit diagnostic node parameter `rrt_mode`
remains for old off/shadow/fallback probes. Such an override changes the
effective primary policy where necessary, and the effective mode is logged;
do not use it in ordinary three-mode comparisons.

## Code map

| To change or debug | Start here |
| --- | --- |
| ROS subscriptions, commands, and RViz publishing | [`planning_node.py`](../planning/planning_node.py) and [`visualization/`](../planning/visualization/) |
| Planner modes, timeout destinations, and budgets | [`planner_modes.cpp`](../../src/planner_modes.cpp) for routing, [`astar_execution.py`](../planning/astar_execution.py) for graph settings, and [`robot.yaml`](../../cra/config/robot.yaml) for configured values |
| Safety gates and Motion commands | [`planning_manager.py`](../planning/planning_manager.py) coordinates requests, STOP/recovery, candidate paths, and execution |
| Goal selection and graph path search | [`goal_selection.py`](../planning/goal_selection.py) selects joint goals, [`path_planner.py`](../planning/path_planner.py) prepares paths, and [`astar_execution.py`](../planning/astar_execution.py) runs incremental search against a scene snapshot |
| Workspace samples and GNG roadmap generation | [`offline/`](../planning/offline/) generates workspace samples and the GNG roadmap used by graph search |
| A* and Dijkstra | [A*](../../src/graph/a_star.cpp) and [Dijkstra](../../src/graph/dijkstra.cpp) define priority. They share traversal in [roadmap_search.cpp](../../src/graph/roadmap_search.cpp) and use one [legacy test binding](../legacy_bindings/roadmap_bindings.cpp). |
| RRT-Connect | [`rrt_fallback.py`](../planning/rrt_fallback.py) coordinates the worker. [`rrt_connect.cpp`](../../src/rrt/rrt_connect.cpp) grows the trees and [`rrt_session.cpp`](../../src/rrt/rrt_session.cpp) manages continuation |
| Collision geometry and validation | [`collision_filter.py`](../planning/algorithms/collision_filter.py) checks robot states and transitions, using [`human_geometry.cpp`](../../src/collision/human_geometry.cpp) for human geometry |

In `PlanningManager`, follow `step()` for the cycle order,
`_plan_requested_route()` for how a candidate becomes `PATH_READY`, and
`_dispatch_ready_path()` for final checks and Motion commands. A search result
and the decision to send `EXECUTE` occur at separate stages. For example,
RRT-Connect can report a candidate while Planning still needs to revalidate it
against current inputs before Motion can execute it in MuJoCo.

Start with [`test_planner_modes.py`](test_planner_modes.py) for mode selection,
[`test_astar_execution.py`](test_astar_execution.py) for graph deadlines and
handoffs, and [`test_rrt_fallback.py`](test_rrt_fallback.py) for RRT admission
and candidate validation.

## Reading the logs

Startup, Planning snapshots/profiles and RRT events include `planner_mode`.
`planner_source` identifies the route actually executed; goal-selection
`source` separately says GRAPH or IK.

- `planner_mode=gng`, `planner_source=GNG_ASTAR`: normal graph route.
- `planner_mode=rrt`, `rrt_trigger=PRIMARY_RRT`: deliberate direct RRT request.
  `last_graph_failure` remains empty; no graph failure is fabricated.
- `planner_mode=combined`, `rrt_trigger=NO_GRAPH_PATH`: graph-first fallback.
- Pending goal work, IK exhaustion or invalid/unknown input do not count as
  graph failures. An RRT search budget expiry is a failure of that RRT trial,
  not permission to execute an uncertified path.

SEARCH_SUBMITTED events also include the RRT seed (the attempt sequence).
The reused backend still logs `RRT fallback` and FALLBACK_VALIDATED even for
primary RRT; read planner_mode and trigger to distinguish its actual role.
RViz workspace-graph visibility is independent of the route policy, so visible
graph markers do not prove that A* ran.
Useful comparison measures include path discovery latency, goal-selection cost,
success rate, waypoint count, joint-space path length, STOP/recovery counts,
input age and system CPU/RAM. Worker search time, elapsed wall time and Motion
completion time are different measurements. `cycle_work_ms` is not total CPU
usage and excludes asynchronous worker work.

Use identical start/target/obstacle/human conditions and repeat RRT trials;
the baseline RRT-Connect planner does not promise shortest paths or guaranteed
success under a fixed budget. The latest-only logger is unchanged: preserve
each trial's output before starting another launch if results must be compared.

## Verification

The mode-routing tests reject invalid settings, prevent RRT in `gng`, prove
that `rrt` bypasses A* even when the graph would work, and check goal-only
incremental cancellation plus shared freshness/manual-stop/certification gates.

An isolated native Planning -> C++ Motion -> headless MuJoCo probe uses the
same connected two-node fixture and synthetic FAR-human input for all three
modes. `gng` and `combined` execute GNG_ASTAR without RRT search events; `rrt`
executes RRT_CONNECT with PRIMARY_RRT. All complete the first movement and stop
on synthetic input loss. A separate disconnected control makes `combined`
request RRT with NO_GRAPH_PATH.

Reports are `results/planner_mode_gng_20261124.json`,
`results/planner_mode_rrt_20261124.json`,
`results/planner_mode_combined_20261124.json`, and
`results/planner_mode_combined_gap_20261124.json`.
The probe accepts `--planner-mode gng|rrt|combined --connected-graph`; the
disconnected control omits `--connected-graph` and uses `combined`.

These controls verify routing and execution ownership, not which algorithm
performs best with Kinect, moving humans, narrow passages or the full roadmap.
The clear fixture allows a direct RRT connection and is not a sampling-quality
benchmark.
