# Legacy comparison bindings

These sources preserve the old callback API used by `planning_test_reference`
and historical benchmark harnesses. They are not part of the default module,
and the native ROS node never calls them.

Configure a separate build/install with
`-DPLANNING_BUILD_LEGACY_TEST_BRIDGE=ON` when running those legacy fixtures.
The option replaces `cra_planning_native` with this API; do not mix both flavors
in one Python environment. The default module in `src/bindings/` only exports
viewer helpers and the real native runtime research harness.

Preserve comparison assertions while moving them to native harnesses. Remove
this directory only after those callers have been migrated. No parity results
for the unbuilt native runtime are implied by keeping these sources.
