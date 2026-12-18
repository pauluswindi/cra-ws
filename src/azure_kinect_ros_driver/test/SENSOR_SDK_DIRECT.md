# Direct Sensor SDK capture probe

`probe_sensor_sdk.cpp` calls libk4a directly. It does not link ROS, Body Tracking,
MuJoCo, or rendering libraries, and never saves image payloads. It writes a CSV
of capture result and color/depth device timestamps, plus a JSON summary.

The probe deliberately fixes the profile used in this investigation:
MJPG 1536p + WFOV_2X2BINNED, 30 FPS, standalone, synchronized images only,
zero depth/color offset. Verify this matches production before reusing it for
another profile. IMU is enabled and drained in its own thread. Capture wait is
4 seconds on the first attempt, then 166 ms; five consecutive timeouts end the
probe, as in the driver's current recovery policy. Maximum duration is 120 s.

Run inside the CRA container only after the ROS camera driver has stopped.
The SDK will fail to open a device owned by another process; do not terminate
another application automatically. Use a new output prefix to retain evidence.

```bash
cd /home/lvinz/living-lab/cra_ws
mkdir -p logs/sensor_sdk_direct
g++ -std=c++17 -O2 -Wall -Wextra \
  src/azure_kinect_ros_driver/test/probe_sensor_sdk.cpp \
  -lk4a -pthread -o /tmp/cra_probe_sensor_sdk
/tmp/cra_probe_sensor_sdk 60 logs/sensor_sdk_direct/trial \
  > logs/sensor_sdk_direct/trial.log 2>&1
```

Build dependencies: C++17 compiler, Azure Kinect Sensor SDK headers/library,
and nlohmann JSON headers. These are available in the tested CRA container.
No source/install YAML is changed. An exit code of 0 means requested duration
completed, 1 means interrupted/capture failure, and 2 means startup/input error.
Body Tracking and image processing/publication are absent, so stable results
narrow the investigation but do not prove the physical camera is fault-free.

## Follow-up isolation modes

The optional fourth argument selects one isolated behavior:

- `--retain-last`: keep the previous capture alive until the next get_capture
  returns, matching the driver's wrapper lifetime. No ROS is loaded.
- `--transformation`: create the SDK calibration transformation before starting
  cameras, matching driver startup. No transformation operation is executed.

The two switches are deliberately separate experiments, not cumulative.
For a library-load experiment, apply `LD_PRELOAD=/lib/libk4abt.so.1.1` only to
this probe process. It loads Body Tracking and its dependencies but creates no
tracker. This also changes dynamic symbol resolution order, so a failure is a
library-coexistence clue, not proof of a particular library bug. Never export
LD_PRELOAD globally or use it as a production fix.

The Python diagnostic `src/perception/vision/test/compare_camera_workload.py`
now supports `--driver-idle`: driver running without tracker or image
subscribers. Zero callback counts are expected in this mode; inspect capture
profiles and fatal timeout counts. `--driver-executable` can select a separate
uninstalled experimental binary. The normal CRA launch is unaffected.
