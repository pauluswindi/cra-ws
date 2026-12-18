"""Keep legacy comparison fixtures out of default native test collection."""

# These tests require a separately built legacy binding API. Run them explicitly
# with pytest test/legacy; their results do not validate the native ROS node.
collect_ignore = ["legacy"]
