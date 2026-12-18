from pathlib import Path

from ament_index_python.packages import (
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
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
    cra_share = Path(
        get_package_share_directory("cra")
    )

    model_path = (
        cra_share
        / "models/robot_model/cognitive_robotics_arm.xml"
    )

    config_path = cra_share / "config/robot.yaml"
    config = load_config(config_path)
    data_dir = Path.home() / "living-lab/cra_ws/src/planning/data"
    workspace_default = str(Path(config.get("workspace", {}).get(
        "path", str(data_dir / "raw_workspace.npz"))).expanduser())
    graph_default = str(Path(config.get("gng", {}).get(
        "graph_path", str(data_dir / "workspace_graph.npz"))).expanduser())

    workspace_path = LaunchConfiguration(
        "workspace_path"
    )

    graph_path = LaunchConfiguration(
        "graph_path"
    )

    goal_index = LaunchConfiguration(
        "goal_index"
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "workspace_path",
            default_value=workspace_default,
            description="Absolute path to raw_workspace.npz",
        ),
        DeclareLaunchArgument(
            "graph_path",
            default_value=graph_default,
            description="Absolute path to workspace_graph.npz",
        ),
        DeclareLaunchArgument(
            "goal_index",
            default_value="100",
        ),
        Node(
            package="planning",
            executable="planning_node",
            name="planning_node",
            output="screen",
            parameters=[{
                "workspace_path": workspace_path,
                "graph_path": graph_path,
                "model_path": str(model_path),
                "config_path": str(config_path),
                "goal_index": ParameterValue(
                    goal_index,
                    value_type=int,
                ),
                "feedback_timeout": 1.0,
                "obstacle_timeout": 1.0,
            }],
        ),
        Node(
            package="planning",
            executable="planning_debug",
            name="planning_debug",
            output="screen",
            parameters=[{
                "workspace_path": workspace_path,
                "graph_path": graph_path,
                "model_path": str(model_path),
                "config_path": str(config_path),
            }],
        ),
    ])
