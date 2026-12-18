# Working on CRA Planning

Read the [root project instructions](../../AGENTS.md) and
[Planning architecture](ARCHITECTURE.md) before editing this package.

Production runtime is C++. Start at `src/planning_node.cpp`,
`include/planning/runtime.hh`, `src/planning_runtime.cpp`, `src/planning_manager.cpp`, and
`src/planning_safety.cpp`. Graph and RRT coordination live in their own folders.
`planning_debug` is a separate Python viewer. Never send Motion commands from it.

Use source and YAML as the behavioral contract. Preserve collision checking,
human freshness, STOP/RELEASE/EXECUTE, and simulation-only camera policy.
Do not alter legacy `src/workspace_planning/`.

The native default build and two ROS/Motion/MuJoCo headless probes passed on
12 December 2026. Camera, dynamic-human safety, and full parity remain untested.
See ARCHITECTURE.md for evidence and limits. Do not report historical reference
tests as verification of the native runtime.

Python files under `test/legacy/planning_test_reference/` are comparison fixtures,
not an installed or launched fallback runtime. New production behavior belongs
in C++; add no runtime dependency on these fixtures.

Keep headers `.hh`, implementations `.cpp`, comments English, and explanations
Indonesian. Record architecture and verification-status changes in ARCHITECTURE.md.

Default Python bindings are limited to `src/bindings/`: module registration,
visualization helpers, and a native research harness. Legacy callback bindings
live under `test/legacy_bindings/` and are excluded unless
`PLANNING_BUILD_LEGACY_TEST_BRIDGE=ON`. Use a separate build/install for this
legacy flavor; it replaces the module rather than extending the default API.
