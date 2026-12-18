# Python reference adapters

These files preserve the previous Python adapter surface for existing unit-test
fixtures. They are not installed, launched, or imported by the native production
runtime. Source-level mocks and ROS probes which instantiate these classes do
not validate the new C++ node. Convert the harness to `NativePlanningRuntime`
or launch `ros2 run planning planning_node` before reporting native parity.

Do not add runtime features here. Retire these adapters after native equivalents
cover the retained assertions. No test was run during this migration.
