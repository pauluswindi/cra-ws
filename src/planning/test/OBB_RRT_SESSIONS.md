# OBB collision and continuable RRT-Connect sessions

## Robot-human collision

The active CollisionFilter uses nearest_obb_collision exclusively for robot-human
clearance. Each robot collision geometry has an enclosing local box, transformed
by the measured/sampled geom pose. Mesh vertices are enclosed with 1 um numeric
padding; supported primitives have analytical enclosing boxes. Unsupported or
missing geometry fails closed. Capsule-to-OBB distance minus capsule radius is
compared with the existing human safety margin. Whole-arm sampled edge checks,
static MuJoCo contacts, freshness and recovery rules remain in force.

RViz displays these oriented boxes instead of enclosing spheres. Legacy radius
and center-distance fields remain diagnostic only; enclosing sphere radius does
not participate in OBB clearance or collision decisions. The old standalone
sphere/combined helper is retained for compatibility/offline tests, not called
by the active CollisionFilter. OBB corners remain conservative; this is not
exact mesh-surface collision. Numerical timings and selected paths may change.

## Persistent search within one admitted request

Fallback workers (primary rrt and the RRT phase of combined) own ONE session,
keyed by attempt and target generation. Two trees, parent links, RNG, alternation
and cumulative node/iteration limits survive SEARCH_PAUSED. SEARCH_CONTINUED
submits another slice with fresh scene geometry, same attempt/seed and original
request deadline. Default search slice remains 0.5 s; total request allowance
is 5 s including worker startup, polling and final validation (raised from
1.5 s on 2026-11-26). Each search/validation job retains its own snapshot expiry;
fresh frames allow subsequent slices without extending the fixed session deadline.
The human timeout and margin are unchanged. Session continuation is bounded, not
infinite, and cannot guarantee discovery in that allowance.

When a node will be used, stale root-chain certificates are recomputed on the
current worker snapshot. A blocked state/edge disables its subtree; siblings
remain candidates. Disconnected descendants are never used as independent
roots. This version does not reattach/reactivate disabled subtrees. Goal-tree
edges are checked toward the goal root, preserving execution direction.

All directed edges of a returned candidate have already been checked while
extending/certifying root chains. A separate latest-scene worker preparation
job still certifies the WHOLE assembled candidate before manager adoption and
normal execution validation. Search slices do not repeat this complete route
check themselves, avoiding starvation on slices shorter than full-path checks.
No candidate is executed based solely on the retained tree or visualization.

Unknown/stale human inputs, invalid start/goal, changed target/start, manual STOP,
fault/recovery, node/iteration limits and original deadline terminate the attempt
through existing coordinator/manager gates. A new attempt replaces the worker
session. Static primary GNG/A* and observation-only shadow retain their search
ownership; all active planners share the new OBB human collision model.

## Presentation

Stable session IDs distinguish continuation from a new request. SEARCH_RESUMED,
SUBTREE_DISABLED and SEARCH_CONTINUED expose the process. Blue/magenta nodes have
current certificates; gray nodes require revalidation; red nodes are inactive.
Color is a snapshot diagnostic, not an execution authorization. Live and playback
share one bounded trace; additional slices do not reset playback's clock for the
same session. Expired/changed scenes are faded and explicitly historical.

## Verification and limitations

Unit controls cover OBB clearance independent of sphere radius, missing-OBB
rejection, enclosing mesh vertices, continued tree/RNG identity, ancestry pruning,
sibling retention, changed-scene recertification and original-deadline ownership.
Native ROS/Cpp Motion/headless MuJoCo probes use distant synthetic human geometry.
They do not establish live-human avoidance or worst-case latency. A deliberately
30 ms slice with changing geometry exhausted total budgets; very short slices
can spend their allowance recertifying ancestry or inside indivisible edge
queries. Native collision calls are cooperative, not preemptible.
