"""RViz presentation for the native planner; never publishes Motion commands."""

import json
from pathlib import Path
import time
from types import SimpleNamespace

import mujoco
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseArray
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from planning.visualization.planning_visualizer import PlanningVisualizer
from planning.visualization.rrt_display import RRTDisplay
from planning.visualization.rrt_animation import LiveProjection
from planning.visualization.workspace_graph_mask import WorkspaceGraphMask, workspace_graph_period
from simulation.frame_transform import FrameTransform


def _merge_dicts(dst, src):
    for key, val in src.items():
        if key == 'includes':
            continue
        if isinstance(dst.get(key), dict) and isinstance(val, dict):
            _merge_dicts(dst[key], val)
        else:
            dst[key] = val


def load_config(path: Path) -> dict:
    with path.open(encoding='utf-8') as file:
        root = yaml.safe_load(file) or {}
    merged = {}
    for inc in root.get('includes', []):
        inc_path = path.parent / inc
        if not inc_path.is_file():
            raise FileNotFoundError(f'Included YAML not found: {inc_path}')
        with inc_path.open(encoding='utf-8') as f:
            _merge_dicts(merged, yaml.safe_load(f) or {})
    _merge_dicts(merged, root)
    return merged


def format_planner_status(data):
    status = data.get('status', 'UNKNOWN')
    source = data.get('planner_source') or (
        'GNG_ASTAR' if status.startswith('ASTAR_') else
        'GNG_DIJKSTRA' if status.startswith('DIJKSTRA_') else
        'RRT_CONNECT' if status.startswith('RRT_') else 'PLANNING')
    search = data.get('astar_search') or {}
    goal = data.get('goal_selection') or {}
    pose = data.get('current_state_report') or {}
    elapsed = ''
    if status in ('ASTAR_SEARCHING', 'DIJKSTRA_SEARCHING') and search.get('elapsed_ms'):
        elapsed = f" ({search['elapsed_ms'] / 1000.:.1f}s)"
    line1 = f'[{source}] {status}{elapsed}'
    if status in ('PATH_READY', 'RRT_PATH_READY', 'TRAJECTORY_SENT', 'EXECUTING', 'COMPLETED'):
        return f'{line1}\nBERHASIL ({source})', (.2, .95, .3)
    if status == 'TARGET_BLOCKED_BY_HUMAN':
        return f'{line1}\nTUNGGU: Target tertutup manusia', (1., .55, .1)
    if (status in ('NO_PATH', 'RRT_FAILED', 'GOAL_UNREACHABLE', 'HUMAN_TOO_CLOSE',
                   'HUMAN_PATH_BLOCKED', 'HUMAN_RETREAT_BLOCKED', 'HUMAN_VISION_UNKNOWN',
                   'MOTION_ERROR') or status.endswith(('_UNSAFE', '_ERROR'))):
        reason = (data.get('rrt_result') if status == 'RRT_FAILED' else None) or (
            goal.get('reason') if status == 'GOAL_UNREACHABLE' else None) or (
            f"clearance={pose['clearance']:.3f}m" if status == 'HUMAN_TOO_CLOSE' and 'clearance' in pose else None) or (
            data.get('human_reason') if status == 'HUMAN_VISION_UNKNOWN' else None) or (
            search.get('reason') or data.get('retreat_reason') or data.get('path_validation') or status)
        return f'{line1}\nGAGAL/STOP: {reason}', (1., .3, .3)
    detail = data.get('rrt_trigger') or search.get('reason') or ''
    line2 = f'PROSES: {detail}' if detail and detail != 'NONE' else f"Human: {data.get('human_status', 'UNKNOWN')}"
    return f'{line1}\n{line2}', (1., .9, .2)


class PlanningDebug(Node):
    def __init__(self):
        super().__init__('planning_debug')
        for name in ('workspace_path', 'graph_path', 'model_path', 'config_path'):
            self.declare_parameter(name, '')
        self.declare_parameter('publish_workspace_graph_mask', True)
        get = lambda name: self.get_parameter(name).value
        config = load_config(Path(get('config_path')))
        robot = config['robot']
        self.visualizer = PlanningVisualizer(
            self, get('workspace_path'), get('graph_path'), get('model_path'),
            robot['joints'], robot['frames']['base'], robot['frames']['end_effector'], robot['frames']['base'])
        mujoco.mj_forward(self.visualizer.model, self.visualizer.data)
        self.display = RRTDisplay(self, self.visualizer, config['planning'].get('rrt', config['planning'].get('rrt_shadow', {})).get('visualization'))
        self.live_projection = LiveProjection(
            SimpleNamespace(model=self.visualizer.model, qpos_addresses=self.visualizer.qpos_ids),
            (robot['frames']['base'], robot['frames']['end_effector']))
        self.period = workspace_graph_period(config['planning'])
        self.mask = WorkspaceGraphMask(self.visualizer.gng_nodes, self.visualizer.gng_edges)
        self.mask_enabled = get('publish_workspace_graph_mask')
        self.mask_key = None
        self.data = {}
        self.data_received = float('-inf')
        self.obstacle_revision = 0
        self.last_obstacles = None
        self.path = None
        self.last_target = None
        self.requested = None
        self.last_planner_banner = None
        checker = SimpleNamespace(environment_revision=0)
        self.view = SimpleNamespace(
            planner=SimpleNamespace(collision_filter=checker), target_generation=0, status='WAITING_FOR_FEEDBACK',
            obstacle_data_ready=lambda: self.fresh() and self.data.get('obstacles_ready', False),
            rrt_human_ready=lambda: self.fresh() and self.data.get('rrt_human_ready', False))
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.request_pub = self.create_publisher(Bool, '/planning/rrt/visualization_requested', durable)
        self.runtime_sub = self.create_subscription(String, '/planning/runtime', self.runtime_callback, durable)
        self.path_sub = self.create_subscription(JointTrajectory, '/planning/joint_path_preview', self.path_callback, durable)
        self.trace_sub = self.create_subscription(String, '/planning/rrt/trace', self.trace_callback, 1)
        self.event_sub = self.create_subscription(String, '/planning/rrt/events', self.event_callback, 10)
        self.obstacle_sub = self.create_subscription(PoseArray, '/simulation/obstacle_poses', self.obstacle_callback, 10)
        self.target_sub = self.create_subscription(Marker, '/simulation/target_marker', self.target_callback, 10)
        self.status_pub = self.create_publisher(String, '/planning/workspace_graph_mask_status', durable)
        self.timer = self.create_timer(min(self.period, .05), self.tick)
        self.last_mask_at = float('-inf')
        self.obstacle_names = sorted(self.visualizer.model.body(i).name for i in range(self.visualizer.model.nbody)
                                     if self.visualizer.model.body(i).name.startswith('obstacle_'))
        self.original_masks = {i: (int(self.visualizer.model.geom_contype[i]), int(self.visualizer.model.geom_conaffinity[i]))
                               for i in range(self.visualizer.model.ngeom)}

    def fresh(self):
        return time.monotonic() - self.data_received < 1.

    def runtime_callback(self, message):
        try:
            self.data = json.loads(message.data)
            self.data_received = time.monotonic()
            self.view.target_generation = self.data['target_generation']
            self.view.status = self.data['status']
            if self.data.get('rrt_mode') == 'off':
                self.display.status('RRT_DISABLED: graph planner selected')
            self.view.planner.collision_filter.environment_revision = self.data['revision']
            self.publish_planner_status()
        except (ValueError, KeyError) as error:
            self.get_logger().warning(f'Invalid runtime display payload: {error}')

    def publish_planner_status(self):
        text, rgb = format_planner_status(self.data)
        if (text, rgb) == self.last_planner_banner:
            return
        self.last_planner_banner = (text, rgb)
        marker = self.visualizer.make_marker('planner_status', Marker.TEXT_VIEW_FACING, .032, rgb)
        marker.scale.z = .032
        marker.pose.position.z = .88
        marker.text = text
        array = MarkerArray()
        array.markers = [marker]
        self.display.publishers['search_step'].publish(array)

    def path_callback(self, message):
        if message.joint_names != self.visualizer.joint_names:
            return
        path = np.asarray([row.positions for row in message.points], dtype=float)
        if path.size == 0:
            self.path = None
            for kind in ('initial', 'invalid', 'replanned'):
                self.visualizer.clear_path(kind)
        elif path.ndim == 2 and path.shape[1] == 5 and np.isfinite(path).all():
            if self.path is None or not np.array_equal(self.path, path):
                self.path = path.copy()
                self.visualizer.publish_path(path, 'initial')

    def trace_callback(self, message):
        try:
            packet = json.loads(message.data)
            if packet.get('joint_space', False):
                packet = self.live_projection.project(packet)
            self.display.accept(packet)
        except (ValueError, KeyError) as error:
            self.get_logger().warning(f'Invalid RRT display payload: {error}')

    def event_callback(self, message):
        try:
            event = json.loads(message.data)
            text = 'RRT ' + event['event'] + ': ' + (event.get('disposition') or event.get('reason', ''))
            if event['event'] in ('SEARCH_SUBMITTED', 'DISCARDED', 'DISABLED'):
                self.display.clear(text)
            else:
                self.display.status(text)
        except (ValueError, KeyError):
            pass

    def obstacle_callback(self, message):
        if message.header.frame_id != 'mujoco_world' or len(message.poses) != len(self.obstacle_names):
            return
        rows = tuple((p.position.x, p.position.y, p.position.z, p.orientation.w,
                      p.orientation.x, p.orientation.y, p.orientation.z) for p in message.poses)
        if self.last_obstacles is not None:
            current, previous = np.asarray(rows).reshape(-1, 7), np.asarray(self.last_obstacles).reshape(-1, 7)
            if np.allclose(current[:, :3], previous[:, :3], atol=1e-6, rtol=0.):
                norms = np.linalg.norm(current[:, 3:], axis=1) * np.linalg.norm(previous[:, 3:], axis=1)
                dots = np.abs(np.sum(current[:, 3:] * previous[:, 3:], axis=1))
                if np.all(norms > 1e-8) and np.all(dots / norms > 1. - 1e-8):
                    return
        self.last_obstacles = rows
        model, data = self.visualizer.model, self.visualizer.data
        for name, row in zip(self.obstacle_names, rows):
            body = model.body(name).id
            mocap = int(model.body_mocapid[body])
            position, quaternion = np.asarray(row[:3]), np.asarray(row[3:])
            norm = np.linalg.norm(quaternion)
            if not np.isfinite(position).all() or not np.isfinite(norm) or norm < 1e-8:
                continue
            data.mocap_pos[mocap], data.mocap_quat[mocap] = position, quaternion / norm
            removed = np.allclose(position, [100., 100., 100.], atol=1e-5, rtol=0.)
            for geom in range(model.ngeom):
                if model.geom_bodyid[geom] == body:
                    mask = (0, 0) if removed else self.original_masks[geom]
                    model.geom_contype[geom], model.geom_conaffinity[geom] = mask
        mujoco.mj_forward(model, data)
        self.obstacle_revision += 1

    def target_callback(self, marker):
        if marker.action != Marker.ADD or marker.header.frame_id != self.visualizer.frame_id:
            return
        model, data = self.visualizer.model, self.visualizer.data
        target = np.array([marker.pose.position.x, marker.pose.position.y, marker.pose.position.z])
        if not np.isfinite(target).all():
            return
        if self.last_target is not None and np.allclose(target, self.last_target, atol=1e-6, rtol=0.):
            return
        self.last_target = target.copy()
        base = self.visualizer.base_id
        world = data.xpos[base] + data.xmat[base].reshape(3, 3) @ FrameTransform.robot_base_to_mujoco_base(target)
        mocap = int(model.body_mocapid[model.body('target').id])
        data.mocap_pos[mocap] = world
        data.mocap_quat[mocap] = [1., 0., 0., 0.]
        mujoco.mj_forward(model, data)
        self.obstacle_revision += 1

    def tick(self):
        try:
            requested = self.display.interested()
            if requested != self.requested:
                self.requested = requested
                self.request_pub.publish(Bool(data=requested))
            self.display.tick(self.view)
            if not self.mask_enabled or time.monotonic() - self.last_mask_at < self.period:
                return
            self.last_mask_at = time.monotonic()
            if self.visualizer.workspace_mask_pub.get_subscription_count() == 0:
                return
            status = self.data.get('human_status', 'UNKNOWN') if self.fresh() else 'UNKNOWN'
            known = self.fresh() and self.data.get('obstacles_ready', False)
            capsules = tuple((tuple(a), tuple(b), radius) for a, b, radius in self.data.get('capsules', [])) if status == 'OBSERVED' else ()
            key = status, capsules, known, self.obstacle_revision
            if key == self.mask_key:
                return
            boxes = []
            if known:
                model, data = self.visualizer.model, self.visualizer.data
                base = self.visualizer.base_id
                rotation = FrameTransform.ROBOT_FROM_MUJOCO_BASE @ data.xmat[base].reshape(3, 3).T
                for geom in range(model.ngeom):
                    name = model.body(int(model.geom_bodyid[geom])).name
                    if name != 'target' and not name.startswith('obstacle_'):
                        continue
                    if not (model.geom_contype[geom] or model.geom_conaffinity[geom]):
                        continue
                    if model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_BOX:
                        boxes.append((rotation @ (data.geom_xpos[geom]-data.xpos[base]),
                                      rotation @ data.geom_xmat[geom].reshape(3, 3), model.geom_size[geom, :3].copy()))
            result = self.mask.update(capsules, boxes, status if known else status + '_OBSTACLES_STALE')
            self.mask_key = key
            if result is not None:
                self.visualizer.publish_workspace_graph_mask(result)
                self.status_pub.publish(String(data=json.dumps(dict(status=status, display_only=True,
                    hidden_nodes=int(np.count_nonzero(~result['visible_node_mask'])),
                    hidden_edges=int(np.count_nonzero(~result['visible_edge_mask'])),
                    calculation_ms=result['elapsed_s'] * 1000.))))
        except Exception as error:
            self.get_logger().error(f'Planning visualization: {error}')


def main():
    rclpy.init()
    node = None
    try:
        node = PlanningDebug()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
