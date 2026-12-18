"""Native ROS Planning -> Motion -> headless MuJoCo, on isolated domain 229.

Two-node synthetic roadmaps isolate connected routing and disconnected fallback.
No camera or physical robot is used. This is not a live GNG performance test.
"""
import argparse
from contextlib import nullcontext
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from unittest.mock import patch

import mujoco
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Point
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from msgs.msg import HumanCapsule, HumanCapsuleArray
from trajectory_msgs.msg import JointTrajectory
from cra_planning_native import project_configuration
from simulation.frame_transform import FrameTransform

ROOT = Path(__file__).resolve().parents[3]
START = np.array([.023162707686424255, -1.3472504615783691,
                  1.1848934888839722, -.5477003455162048, .6865991950035095])

class HeadlessViewer:
    def __enter__(self): return self
    def __exit__(self, *_): pass
    def is_running(self): return True
    def lock(self): return nullcontext()
    def sync(self): pass

def simulate():
    from simulation.robot_simulation import RobotSimulation
    rclpy.init(args=[])
    robot = RobotSimulation()
    robot.data.qpos[robot.qpos_ids] = START
    robot.data.qvel[:] = 0.
    mujoco.mj_forward(robot.model, robot.data)
    robot.q_des = robot.hold_position_target()
    robot.data.ctrl[robot.actuator_ids] = robot.q_des
    try:
        with patch('mujoco.viewer.launch_passive', return_value=HeadlessViewer()):
            robot.run()
    finally:
        robot.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

def _merge_dicts(dst, src):
    for key, val in src.items():
        if key == 'includes': continue
        if isinstance(dst.get(key), dict) and isinstance(val, dict): _merge_dicts(dst[key], val)
        else: dst[key] = val


def _load_config(path: Path) -> dict:
    root = yaml.safe_load(path.read_text()) or {}
    merged = {}
    for inc in root.get('includes', []):
        _merge_dicts(merged, yaml.safe_load((path.parent / inc).read_text()) or {})
    _merge_dicts(merged, root)
    return merged


def trial(connected, output, human=False):
    config = _load_config(ROOT / 'src/cra/config/robot.yaml')
    assert config['robot']['mode'] == 'simulation'
    config['planning']['planner_mode'] = 'combined'
    config['planning'].setdefault('astar', {})['algorithm'] = 'astar'
    config['planning']['rrt']['mode'] = 'fallback'
    model_path = ROOT / 'src/cra/models/robot_model/cognitive_robotics_arm.xml'
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    addresses = [int(model.jnt_qposadr[model.joint(name).id]) for name in config['robot']['joints']]
    goal = START + [.9, 0., 0., 0., 0.]
    eof = np.array([project_configuration(model, data, addresses, model.body('base_link').id,
                    model.body('end_effector').id, q, FrameTransform.ROBOT_FROM_MUJOCO_BASE)
                    for q in (START, goal)])
    target = eof[1] + [.08, 0., 0.]
    output.mkdir(parents=True, exist_ok=True)
    children, handles = [], []
    node = None
    report = {'connected': connected, 'human_test': human, 'scope': __doc__, 'passed': False}
    with tempfile.TemporaryDirectory(prefix='cra-native-probe-') as tmp:
        directory = Path(tmp)
        cfg = directory / 'robot.yaml'
        cfg.write_text(yaml.safe_dump(config))
        with np.load(ROOT / 'src/planning/data/workspace_graph.npz') as source:
            graph = {key: source[key] for key in source.files}
        graph.update(joint_q=np.array([START, goal]), joint_eof=eof,
                     joint_edges=np.array([[0, 1]], dtype=np.int64) if connected else np.empty((0, 2), dtype=np.int64),
                     joint_costs=np.array([.9]) if connected else np.empty(0),
                     joint_node_ids=np.array([0, 1]), joint_sample_indices=np.array([0, 1]))
        graph_path = directory / 'graph.npz'
        np.savez(graph_path, **graph)
        commands = [
            [sys.executable, str(Path(__file__).resolve()), '--simulate'],
            ['ros2', 'launch', 'cra', 'motion.launch.py'],
            [str(ROOT / 'install/planning/lib/planning/planning_node'), '--ros-args',
             '-p', f'graph_path:={graph_path}', '-p', f'model_path:={model_path}',
             '-p', f'config_path:={cfg}', '-p', 'execute_path:=true',
             '-p', 'simulation_only_ignore_unknown:=true']]
        try:
            for name, command in zip(('simulation', 'motion', 'planning'), commands):
                handle = (output / f'{name}.log').open('w')
                handles.append(handle)
                children.append(subprocess.Popen(command, stdout=handle, stderr=handle, start_new_session=True))
            rclpy.init(args=[])
            node = Node('native_runtime_probe')
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            telemetry, motion, paths, feedback, completions, path_times = [], [], [], [], [], []
            motion_timeline = []
            def receive_telemetry(message):
                row = json.loads(message.data)
                row['probe_elapsed_s'] = time.monotonic() - began
                telemetry.append(row)
            def receive_path(message):
                paths.append(message)
                path_times.append(time.monotonic())
            def receive_motion(message):
                motion.append(message.data)
                motion_timeline.append({"status": message.data, "elapsed_s": time.monotonic() - began})
                if message.data == "COMPLETED": completions.append(time.monotonic())
            subscriptions = [
                node.create_subscription(String, '/planning/runtime', receive_telemetry, qos),
                node.create_subscription(String, '/motion/execution_status', receive_motion, qos),
                node.create_subscription(JointTrajectory, '/motion/joint_path', receive_path, 10),
                node.create_subscription(JointState, '/joint_states', feedback.append, 10)]
            pub = node.create_publisher(Point, '/simulation/set_target', 10)
            human_pub = node.create_publisher(HumanCapsuleArray, '/vision/human/geometry', 10)
            inserted = removed = None
            timeline = []
            began = time.monotonic()
            expected = 'GNG_ASTAR' if connected else 'RRT_CONNECT'
            while time.monotonic() - began < 65:
                if any(child.poll() is not None for child in children):
                    raise RuntimeError('A child exited; inspect process logs')
                if time.monotonic() - began > 3:
                    pub.publish(Point(x=float(target[0]), y=float(target[1]), z=float(target[2])))
                rclpy.spin_once(node, timeout_sec=.05)
                if human:
                    now = time.monotonic()
                    if inserted is None and now - began > 3.5 and motion and motion[-1] == 'EXECUTING':
                        inserted = now
                        timeline.append({'event': 'HUMAN_INSERTED', 'elapsed_s': now - began})
                    if inserted is not None and removed is None and now - inserted > 4.:
                        removed = now
                        timeline.append({'event': 'HUMAN_MOVED_AWAY', 'elapsed_s': now - began})
                    center = eof[1] if inserted is not None and removed is None else np.array([3., 3., 3.])
                    capsule = HumanCapsule(body_id=1, segment_id=0, radius=.09)
                    capsule.start = Point(x=float(center[0]), y=float(center[1]), z=float(center[2] - .12))
                    capsule.end = Point(x=float(center[0]), y=float(center[1]), z=float(center[2] + .12))
                    message = HumanCapsuleArray()
                    message.header.frame_id = 'base_link'
                    message.header.stamp = node.get_clock().now().to_msg()
                    message.valid = True
                    message.capsules = [capsule]
                    human_pub.publish(message)
                sources = {row.get('planner_source') for row in telemetry}
                error = None
                if paths and feedback:
                    actual = dict(zip(feedback[-1].name, feedback[-1].position))
                    endpoint = paths[-1].points[-1].positions
                    error = max(abs(actual[name] - value) for name, value in
                                zip(paths[-1].joint_names, endpoint))
                completed_after_path = bool(path_times and completions and completions[-1] > path_times[-1])
                human_ok = not human or (removed is not None and 'STOPPED' in motion and len(paths) >= 2)
                if human_ok and paths and expected in sources and completed_after_path and error is not None and error < .03:
                    report['passed'] = True
                    break
            report.update(expected_source=expected, motion=motion, motion_timeline=motion_timeline, human_timeline=timeline,
                          path_messages=len(paths), telemetry=telemetry,
                          final_joint_error_rad=error,
                          elapsed_s=time.monotonic() - began)
            if human and inserted is not None and removed is not None:
                inserted_s, removed_s = inserted - began, removed - began
                stop_times = [item['elapsed_s'] for item in motion_timeline
                              if item['status'] == 'STOPPED' and inserted_s < item['elapsed_s'] < removed_s]
                blocked_commands = [row for row in telemetry
                                    if inserted_s < row['probe_elapsed_s'] < removed_s
                                    and row['action'] == 'EXECUTE']
                report['stop_latency_s'] = stop_times[0] - inserted_s if stop_times else None
                report['execute_commands_while_blocked'] = len(blocked_commands)
                report['passed'] = bool(report['passed'] and stop_times and not blocked_commands)
                report['criterion'] = 'STOP after insertion, no EXECUTE while blocked, completion after removal'
        except Exception as error:
            report['error'] = str(error)
        finally:
            if node is not None: node.destroy_node()
            if rclpy.ok(): rclpy.shutdown()
            for child in children:
                if child.poll() is None: os.killpg(child.pid, signal.SIGINT)
            for child in children:
                try: child.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
            for handle in handles: handle.close()
    (output / 'result.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({key: value for key, value in report.items() if key != 'telemetry'}, indent=2))
    return report['passed']

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--simulate', action='store_true')
    parser.add_argument('--human', action='store_true', help='Inject a capsule during execution, then move it away')
    parser.add_argument('--output', type=Path, default=ROOT / 'src/planning/test/results/native_runtime')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '229' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        parser.error('Requires ROS_DOMAIN_ID=229 ROS_LOCALHOST_ONLY=1')
    if args.simulate:
        simulate()
    else:
        results = ([trial(True, args.output / 'human_block_recovery', human=True)] if args.human else
                   [trial(connected, args.output / name) for connected, name in
                    ((True, 'connected'), (False, 'disconnected'))])
        sys.exit(0 if all(results) else 1)
