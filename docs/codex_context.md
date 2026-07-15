# AtlasCar ROS 2 Project Context

This repository root is a ROS 2 Humble workspace for the Atlas/OrangePi smart car upper controller. The active package is `src/atlas_car`.

## Purpose

`atlas_car` is the ROS 2 rewrite/integration of the older `szy_202507` smart-car code. It keeps the old action semantics and Ascend `.om` perception models, but splits the system into:

- ROS 2 nodes for camera/image source, perception result bridging, decision making, and serial output.
- Non-ROS worker processes for YOLO and LaneNet inference.
- Shared memory as the transport between image source, inference workers, and ROS bridge.

## Important Paths

- `README.md`: user-facing build/run notes.
- `src/atlas_car/configs/config.yaml`: main configuration. `ros_nodes` is passed through launch; `workers` is read directly by `tools/*.py`.
- `src/atlas_car/launch/upper_serial.launch.py`: starts selected image node, perception bridge, decision node, and serial driver.
- `src/atlas_car/scripts/start_model_workers.sh`: starts YOLO and LaneNet workers from config.
- `src/atlas_car/scripts/start_upper_serial.sh`: sources ROS and launches the ROS nodes.
- `src/atlas_car/models/*.om`: Ascend offline models.
- `src/atlas_car/configs/labels.txt`: YOLO labels.

## Build and Run

Build from workspace root:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Run full system in two terminals:

```bash
bash src/atlas_car/scripts/start_model_workers.sh
bash src/atlas_car/scripts/start_upper_serial.sh
```

Both scripts accept an optional config path:

```bash
bash src/atlas_car/scripts/start_model_workers.sh /absolute/path/to/config.yaml
bash src/atlas_car/scripts/start_upper_serial.sh /absolute/path/to/config.yaml
```

## Current Configuration Snapshot

`src/atlas_car/configs/config.yaml` currently uses:

- `ros_nodes.image_source: usb_cam`
- Camera frame size: `1280x720`
- Shared image memory: `atlas_camera_frame`
- YOLO result memory: `atlas_yolo_result`
- Lane result memory: `atlas_lane_result`
- Serial port: `/dev/ttyUSB0`
- Baudrate: `115200`
- YOLO model: `models/yolo_rhr_0714_our.om`
- LaneNet model: `models/lanenet_psq_0710_310b1.om`

Switch fake/real image source using:

```yaml
ros_nodes:
  image_source: fake_pic  # or usb_cam
```

Do not run `pic_shm_node` and `camera_shm_node` against the same `shm_name` at the same time.

## ROS Nodes

Package entry points are declared in `src/atlas_car/setup.py`:

- `camera_shm_node`: reads USB camera, publishes `/camera/image_raw`, writes BGR frames to shared memory.
- `pic_shm_node`: reads a single image or image directory, publishes `/camera/image_raw`, writes frames to shared memory.
- `perception_bridge_node`: reads worker JSON results from shared memory and publishes ROS JSON topics plus overlay image.
- `decision_node`: consumes detection/lane JSON topics and publishes 6-field action commands.
- `serial_driver_node`: sends action commands to the lower controller over serial.

Key ROS topics:

- `/camera/image_raw` (`sensor_msgs/Image`)
- `/perception/detections_json` (`std_msgs/String`)
- `/perception/lane_json` (`std_msgs/String`)
- `/perception/status_json` (`std_msgs/String`)
- `/perception/overlay_image` (`sensor_msgs/Image`)
- `/decision/action_command` (`std_msgs/Int16MultiArray`)
- `/decision/status_json` (`std_msgs/String`)
- `/serial/status_json` (`std_msgs/String`)

## Shared Memory Protocol

Implemented in `src/atlas_car/atlas_car/shm_utils.py`.

Image shared memory:

- Magic: `ATLASIMG`
- Header includes version, sequence, timestamp, width, height, channels, dtype, and data size.
- Payload is `uint8` BGR frame.
- Writer uses odd/even sequence numbers to avoid torn reads.

JSON shared memory:

- Magic: `ATLASJSN`
- Header includes version, sequence, timestamp, and JSON byte length.
- Payload is UTF-8 JSON.
- Used for YOLO and LaneNet worker outputs.

Workers skip repeated image sequence numbers and publish invalid results when frames are stale or unavailable.

## Perception Workers

Workers are non-ROS Python processes:

- `src/atlas_car/tools/yolo_worker.py`
- `src/atlas_car/tools/lanenet_worker.py`

They read `workers.yolo` and `workers.lanenet` from `config.yaml` when launched with `--config`.

Backends:

- The package dependencies include `onnxruntime`, but current configured models are `.om`.
- Backend selection is controlled by `backend: auto`; model code under `atlas_car/model_infer` handles the backend-specific path.

Result schemas are JSON objects. YOLO results contain `valid` and `detections`; lane results contain `valid`, `lane_visible`, `center_offset`, `heading_error`, confidence, and line data.

## Decision Logic

Main files:

- `src/atlas_car/atlas_car/decision_core.py`
- `src/atlas_car/atlas_car/decision_node.py`
- `src/atlas_car/atlas_car/actions/*.py`

`DecisionEngine` preserves the old action model: an action state is 6 integers:

```text
[motor_0, motor_1, motor_2, motor_3, servo_0, servo_1]
```

The serial layer appends a check value when encoding.

Decision modes:

- `PERSON_STOP`: stop when `person` appears inside the configured ROI.
- `LANDMARK`: execute a queued landmark action sequence for `p`, `back`, `left`, or `right`.
- `LANE_FOLLOW`: use LaneNet `center_offset` and `heading_error` to advance/turn.
- `SAFE_STOP`: stop when lane data is invalid or stale.

Landmark priority:

```python
("p", "back", "left", "right")
```

Parking starts when the `p` sign enters the configured upper-right approach
region, then runs a timed approach segment before the `Parking` action
sequence. It is latched once per decision-node process via
`parking_completed`.

Most decision parameters come from `DEFAULT_DECISION_PARAMS` and are overridden by `ros_nodes.decision_node` in `config.yaml`.

## Serial Protocol

`serial_driver_node` subscribes:

```text
/decision/action_command  std_msgs/msg/Int16MultiArray
```

`src/atlas_car/atlas_car/serial_protocol.py` encodes:

```text
7 little-endian int16 values = 14 bytes
[six action fields..., -12345]
```

Protocol constants:

- `ACTION_FIELD_COUNT = 6`
- `FRAME_FIELD_COUNT = 7`
- `FRAME_SIZE_BYTES = 14`
- `CHECK_VALUE = -12345`

Serial driver reconnects once per second, sends a stop frame on connect/shutdown, and publishes `/serial/status_json`. It accepts lower-controller replies like `$ACK,<seq>`, `SUCC`, `SUCCESS`, `OK`, or `FAIL`.

## Tests

Existing tests:

- `src/atlas_car/test/test_decision_core.py`
- `src/atlas_car/test/test_serial_protocol.py`

Run from workspace/package context with pytest after dependencies are available.

## Known Notes and Risks

- `start_model_workers.sh` has old commented setup code and currently just starts both workers with the config.
- `start_upper_serial.sh` assumes `/opt/ros/humble/setup.bash` and `install/setup.bash` exist.
- The project is designed for real hardware; serial, camera, Ascend ACL/OM inference, and ROS environment may not work in a generic host environment.
- Runtime tuning should generally happen in `src/atlas_car/configs/config.yaml`, then restart affected workers/nodes.
