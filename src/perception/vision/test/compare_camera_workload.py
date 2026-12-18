"""Compare physical Kinect with/without CRA workload; save metrics, never images.

Run inside CRA container on isolated domain 230. Camera parameters are copied
verbatim from the installed body-tracking launch and robot YAML tracker wait.
The full phase opens the normal simulation/RViz UI; no physical robot is used.
"""
import argparse
import ast
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from visualization_msgs.msg import MarkerArray
from ament_index_python.packages import get_package_share_directory, get_package_prefix
import yaml


def kernel_tail():
    return subprocess.run(['dmesg'], capture_output=True, text=True).stdout


def resource_sample():
    memory = {}
    for line in Path('/proc/meminfo').read_text().splitlines():
        key, value = line.split(':', 1)
        if key in ('MemAvailable', 'SwapFree', 'MemFree'):
            memory[key + '_kb'] = int(value.split()[0])
    gpu = subprocess.run(['nvidia-smi', '--query-gpu=memory.used,memory.total,utilization.gpu',
                          '--format=csv,noheader,nounits'], capture_output=True, text=True)
    return {'memory': memory, 'gpu_mib_used_total_util_percent': gpu.stdout.strip(),
            'loadavg': Path('/proc/loadavg').read_text().strip()}


def run_phase(name, command, output, duration, subscribe_images=True):
    node = rclpy.create_node('camera_workload_probe')
    samples = {'depth': [], 'rgb': [], 'body_index': [], 'skeleton': []}
    subs = []
    topics = [('/depth/image_raw', Image, 'depth'),
                             ('/rgb/image_raw/compressed', CompressedImage, 'rgb'),
                             ('/body_index_map/image_raw', Image, 'body_index'),
                             ('/body_tracking_data', MarkerArray, 'skeleton')]
    for topic, kind, key in topics if subscribe_images else []:
        subs.append(node.create_subscription(kind, topic,
                    lambda message, key=key: samples[key].append(time.monotonic()),
                    qos_profile_sensor_data))
    before = kernel_tail()
    (output / (name + '.kernel_before.log')).write_text(before)
    resources = []
    began = time.monotonic()
    last_sample = float('-inf')
    with (output / (name + '.log')).open('w') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            while time.monotonic() - began < duration and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=.05)
                elapsed = time.monotonic() - began
                if elapsed - last_sample >= 2:
                    resources.append({'elapsed_s': elapsed, **resource_sample()})
                    last_sample = elapsed
            natural_exit = process.poll()
            observed_s = time.monotonic() - began
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
            node.destroy_node()
    after = kernel_tail()
    # Preserve raw kernel output; the delta is valid only if the ring did not wrap.
    delta = after[len(before):] if after.startswith(before) else after
    (output / (name + '.kernel_delta.log')).write_text(delta)
    text = (output / (name + '.log')).read_text(errors='replace')
    streams = {}
    for key, stamps in samples.items():
        gaps = [b-a for a, b in zip(stamps, stamps[1:])]
        streams[key] = {'count': len(stamps), 'max_callback_gap_s': max(gaps, default=None),
                        'active_rate_hz': (len(stamps)-1)/(stamps[-1]-stamps[0]) if gaps else None,
                        'last_callback_age_at_end_s': began+observed_s-stamps[-1] if stamps else None}
    report = {'phase': name, 'requested_s': duration, 'observed_s': observed_s,
              'natural_exit': natural_exit, 'subscribe_images': subscribe_images, 'streams': streams, 'resources': resources,
              'capture_fps_reports': re.findall(r'capture_fps=([0-9.]+)', text),
              'fatal_capture_timeouts': text.count('No capture after '),
              'color_queue_drops': text.count('type:Color'),
              'new_kernel_nvidia_oom': 'NV_ERR_NO_MEMORY' in delta,
              'new_kernel_usb_reset': bool(re.search(r'usb .*reset .*USB device', delta)),
              'command': command}
    (output / (name + '.json')).write_text(json.dumps(report, indent=2))
    print(json.dumps({k:v for k,v in report.items() if k not in ('resources','command')}, indent=2), flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=60)
    parser.add_argument('--driver-idle', action='store_true',
                        help='Driver without body tracker or image subscribers; no full launch')
    parser.add_argument('--layers', action='store_true',
                        help='Compare driver with body tracker disabled/enabled; no full CRA launch')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--driver-executable', type=Path, help='Optional uninstalled diagnostic binary')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '230' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        parser.error('Requires ROS_DOMAIN_ID=230 ROS_LOCALHOST_ONLY=1')
    if not 20 <= args.duration <= 120:
        parser.error('duration must be 20..120 seconds')
    driver = Path(get_package_prefix('azure_kinect_ros_driver')) / 'lib/azure_kinect_ros_driver/node'
    installed_driver = driver
    if args.driver_executable:
        driver = args.driver_executable.resolve()
        if not driver.is_file(): parser.error('Diagnostic driver does not exist')
    for entry in Path('/proc').iterdir():
        if entry.name.isdigit():
            try:
                if (entry/'exe').resolve() in (driver.resolve(), installed_driver.resolve()):
                    raise SystemExit('Camera driver already running; leave it undisturbed')
            except (OSError, RuntimeError):
                pass
    cra_config = Path(get_package_share_directory('cra'))/'config/robot.yaml'
    config = yaml.safe_load(cra_config.read_text())
    if config['robot']['mode'] != 'simulation':
        parser.error('Full phase requires robot.mode=simulation')
    launch = Path(get_package_share_directory('vision'))/'launch/body_tracking.launch.py'
    settings = None
    for node in ast.walk(ast.parse(launch.read_text())):
        if isinstance(node, ast.Assign) and any(isinstance(t,ast.Name) and t.id=='kinect_config' for t in node.targets):
            settings = ast.literal_eval(node.value)
    if settings is None:
        raise RuntimeError('Cannot read camera settings')
    settings['tracker_enqueue_wait_ms'] = config['vision']['tracker_enqueue_wait_ms']
    args.output.mkdir(parents=True, exist_ok=True)
    params = args.output/'camera.params.yaml'
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': settings}}))
    (args.output/'settings.json').write_text(json.dumps({'settings':settings,
        'launch_sha256':hashlib.sha256(launch.read_bytes()).hexdigest(),
        'robot_yaml_sha256':hashlib.sha256(cra_config.read_bytes()).hexdigest()}, indent=2))
    rclpy.init()
    try:
        if args.driver_idle:
            idle_settings = dict(settings, body_tracking_enabled=False)
            idle_params = args.output/'driver_idle.params.yaml'
            idle_params.write_text(yaml.safe_dump({'/**': {'ros__parameters': idle_settings}}))
            result = run_phase('driver_idle', [str(driver), '--ros-args', '--params-file',
                               str(idle_params.resolve())], args.output, args.duration,
                               subscribe_images=False)
            (args.output/'comparison.json').write_text(json.dumps([result], indent=2))
            return
        if args.layers:
            reports = []
            for enabled, name in ((False, 'sensor_only'), (True, 'sensor_body_tracker')):
                trial_settings = dict(settings, body_tracking_enabled=enabled)
                trial_params = args.output/(name + '.params.yaml')
                trial_params.write_text(yaml.safe_dump({'/**': {'ros__parameters': trial_settings}}))
                print('Starting ' + name, flush=True)
                result = run_phase(name, [str(driver), '--ros-args', '--params-file',
                                         str(trial_params.resolve())], args.output, args.duration)
                result['body_tracking_enabled'] = enabled
                reports.append(result)
            (args.output/'comparison.json').write_text(json.dumps(reports, indent=2))
            return
        print('Starting camera-only phase',flush=True)
        first = run_phase('camera_only', [str(driver),'--ros-args','--params-file',str(params.resolve())],args.output,args.duration)
        print('Starting full CRA phase after camera cleanup',flush=True)
        second = run_phase('full_cra', ['ros2','launch','cra','cra.launch.py'],args.output,args.duration)
        (args.output/'comparison.json').write_text(json.dumps([first,second],indent=2))
    finally:
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__':
    main()
