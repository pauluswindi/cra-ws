from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _merge_dicts(dst, src):
    for key, val in src.items():
        if key == "includes":
            continue
        if isinstance(dst.get(key), dict) and isinstance(val, dict):
            _merge_dicts(dst[key], val)
        else:
            dst[key] = val


def load_config(path: Path) -> dict:
    with path.open(encoding="utf-8") as file:
        root = yaml.safe_load(file) or {}
    merged = {}
    for inc in root.get("includes", []):
        inc_path = path.parent / inc
        if not inc_path.is_file():
            raise FileNotFoundError(f"Included YAML not found: {inc_path}")
        with inc_path.open(encoding="utf-8") as f:
            _merge_dicts(merged, yaml.safe_load(f) or {})
    _merge_dicts(merged, root)
    return merged


def generate_launch_description():
    cra_share = Path(get_package_share_directory("cra"))
    config = load_config(cra_share / "config/robot.yaml")
    gui_enabled = config.get("simulation", {}).get("target_gui", {}).get(
        "enabled", False,
    )
    if not isinstance(gui_enabled, bool):
        raise ValueError("simulation.target_gui.enabled must be a YAML boolean")

    data_dir = Path.home() / "living-lab/cra_ws/src/planning/data"
    workspace_default = str(Path(config.get("workspace", {}).get(
        "path", str(data_dir / "raw_workspace.npz"))).expanduser())

    simulation_node = Node(
        package="simulation",
        executable="robot_simulation",
        name="robot_simulation",
        output="screen",
    )

    actions = [
        DeclareLaunchArgument(
            "workspace_path",
            default_value=workspace_default,
            description="Workspace samples shared by Target GUI and Planning",
        ),
        simulation_node,
    ]
    if gui_enabled:
        actions.append(Node(
            package="simulation",
            executable="target_gui",
            name="cra_target_control",
            arguments=["--workspace", LaunchConfiguration("workspace_path")],
            output="screen",
        ))

    return LaunchDescription(actions)
