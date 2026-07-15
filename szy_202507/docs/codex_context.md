# szy_202507 Project Context

`szy_202507` is the older standalone Python smart-car project. It is not a ROS 2 package. The root `src/atlas_car` ROS 2 project reuses and ports many concepts from this project, especially action classes, binary serial frames, YOLO landmark behavior, and LaneNet steering logic.

## Purpose

This project runs a smart car on Atlas/Ascend hardware using:

- OpenCV camera capture.
- Python multiprocessing.
- `multiprocessing.shared_memory` for camera frames.
- Ascend `.om` models for YOLO and LaneNet inference.
- A singleton/file-lock serial controller for the ESP32/lower controller.

The primary user-facing entry point is:

```bash
python main.py --mode easy
```

## Important Paths

- `README.md`: high-level project overview and run instructions.
- `main.py`: process orchestration and mode selection.
- `camera.py`: simple image capture utility that saves frames into `capture/round4`.
- `src/utils/camera_broadcaster.py`: live camera process that writes frames to shared memory.
- `src/utils/controller.py`: global serial controller and binary frame sender.
- `src/utils/constant.py`: camera size, ACL constants, ESP32 USB serial identifier.
- `src/actions/*.py`: primitive and complex vehicle actions.
- `src/scenes/*.py`: manual, command, LaneNet, YOLO helper, and tracking scenes.
- `src/models/*.py`: Ascend model wrappers.
- `weights/`: top-level `.om` models used by scenes.
- `test_om/`: standalone model test scripts.
- `logs/`: runtime logs.

## Run Modes

`main.py` supports:

- `manual`: starts camera broadcaster and a manual-control scene. Keyboard input drives actions.
- `cmd`: reads scene names from stdin, starts those scenes as processes, and supports `stop` and `clear`.
- `voice`: declared but not implemented.
- `easy`: starts both `LF_Lanenet` and `Helper` scenes at the same time.

In all modes, `CameraBroadcaster` starts first and exposes a shared-memory name to scenes.

## Easy Mode

`easy` mode starts:

- `LF_Lanenet`: lane following using LaneNet.
- `Helper`: YOLO landmark/object detection and action triggers.

Both processes use the same shared camera frame and the same global `Controller`. The controller uses a file lock and serialized state under `~/temp/controller` so multiple processes do not write to serial at exactly the same time.

## Camera

Default camera config is in `src/utils/constant.py`:

```python
CAMERA_INFO = {
    "height": 720,
    "width": 1280,
    "fps": 30,
}
```

`CameraBroadcaster`:

- Opens camera `0` using V4L2, falling back to `1` on exception.
- Requests MJPG, configured width/height/fps.
- Allocates raw shared memory of shape `(height, width, 3)` and dtype `uint8`.
- Copies the latest BGR frame into shared memory continuously.

There is no header/sequence/timestamp in this old shared-memory format; scenes directly map the raw buffer as a NumPy array.

## Controller and Serial Protocol

Main file: `src/utils/controller.py`.

The controller:

- Is a singleton per process via `SingleTonType`.
- Uses `filelock.FileLock` to coordinate across processes.
- Finds the ESP32 serial port by USB serial string from `ESP32_NAME = "1a86_USB_Serial"`.
- Opens serial at `115200`.
- Saves shared state in `~/temp/controller/controller.pickle`.
- Tracks global process count in `~/temp/controller/controller.count`.
- Sends a reset/stop and removes the temp directory when the last controller instance exits.

Frame format sent to ESP32:

```text
7 little-endian signed int16 values = 14 bytes
[motor_0, motor_1, motor_2, motor_3, servo_0, servo_1, -12345]
```

The lower controller reply is read as a line. `FAIL` means ultrasonic obstacle avoidance activated.

## Actions

Primitive actions live in `src/actions/base_action.py`; complex sequences live in `src/actions/complex_actions.py`.

Primitive action output is the 6-field state:

```text
[four motor speeds, two servo angles]
```

Key primitive actions:

- `Advance`
- `BackUp`
- `Stop`
- `TurnLeft`
- `TurnRight`
- `ShiftLeft`
- `ShiftRight`
- `SpinClockwise`
- `SpinAntiClockwise`
- `SetServo`
- `Sleep`
- `CustomAction`

Motor calibration in `BaseAction`:

```python
self.motor_rating = [-1.10, -1.0, 1.12, 1.12]
```

Default servo initialization in scenes is usually:

```python
SetServo(servo=[90, 65])
```

## Lane Following Scene

Main file: `src/scenes/LANENET.py`, class `LF_Lanenet`.

Model wrapper:

- `src/models/quickLF.py`
- Uses `LFModel`
- Expected model size: `512x256`
- Fits lane lines as `x = k*y + b`
- Lane confidence is connected-component pixel count.

Current hard-coded model path in `LF_Lanenet.init_state`:

```python
model_path = "/root/supercar/car/weights/lanenet.om"
```

This is absolute and may not match this repository location.

Steering logic:

- Sort lane lines by confidence and take top 2.
- If both left/right lines exist, compute their intersection and angle from image vertical.
- If one line exists, estimate angle from its slope.
- Filter steering with `alpha = 0.8`.
- If filtered steering is within +/-30 degrees, execute `Advance(speed=26)`.
- If steering is positive beyond threshold, execute `TurnRight(speed=15, degree=filtered_steering)`.
- Otherwise execute `TurnLeft(speed=15, degree=-filtered_steering)`.
- Sleeps `0.1s` after each command.

## YOLO Helper Scene

Main file: `src/scenes/helper.py`, class `Helper`.

Model wrapper:

- `src/models/yolov5.py`, class `YoloV5`
- Uses `ais_bench.infer.interface.InferSession`
- Input shape: `640x640`
- Config thresholds: `conf_thres=0.3`, `iou_thres=0.5`

Current model path:

```python
os.path.join(os.getcwd(), "weights", "yolo.om")
```

Class names in `YoloV5`:

```python
["park", "stop", "right", "back", "sideway", "left"]
```

Helper behavior:

- Runs inference on the latest shared frame.
- Skips `back` in the active loop.
- Requires score >= `0.30`.
- Keeps a small `last_cates` history.
- `park`: if score >= `0.8`, center x > 640, and y >= 50, runs a parking-like sequence and disables `park_flag`.
- `stop`: if center is inside `abs(x - 640) < 320` and `abs(y - 320) < 160`, executes stop and sleep.
- Several older left/right/sideway action branches are currently commented out.

The helper contains a `clear()` method that updates `ctrl.last_modify_time` and saves controller state to reduce stale command effects between action blocks.

## Manual Scene

Main file: `src/scenes/manual.py`, class `Manual`.

Default speed: `29`; arrow keys adjust speed between `25` and `60`.

Keyboard mappings include:

- `w`: advance
- `s`: back up
- `a`: turn left
- `d`: turn right
- `q`: spin anticlockwise
- `e`: spin clockwise
- `j`/`l`: shift left/right
- `space`: stop
- `c`: save current frame to `capture/`
- `z`: `TurnAround`
- `esc`: stop and exit

## Model/ACL Layer

Model base code is in `src/models/bsae_model.py` (note the filename typo). It wraps Huawei ACL model loading/execution and handles input/output device buffers.

`quickLF.py` wraps `LFNet` and postprocesses binary segmentation output into lane lines. `yolov5.py` wraps `InferSession` and uses preprocessing/NMS helpers from `src/utils/cv_utils.py`.

This project expects Ascend runtime dependencies such as `acl`, `ais_bench`, and `torch` to be available.

## Relationship to ROS 2 Project

The root ROS 2 project ports these concepts:

- The 6-field action state and 14-byte serial frame with check value `-12345`.
- Camera-to-inference flow, but with a safer shared-memory header/sequence protocol.
- LaneNet steering math from `LF_Lanenet`.
- YOLO landmark classes and trigger logic from `Helper`, mapped into `DecisionEngine`.
- The action classes and many speed/time constants.

Use `szy_202507` as behavioral reference, but prefer changing `src/atlas_car` for the active ROS 2 implementation unless the user explicitly asks to modify the old project.

## Known Notes and Risks

- `LF_Lanenet` uses an absolute model path outside this repo; verify before running.
- The old raw shared-memory camera frame has no sequence or timestamp, so readers can see partially updated frames.
- Multiple scenes run concurrently in `easy` mode and coordinate only through the controller file lock; long action sequences can still dominate behavior.
- Some code paths are commented out or experimental, especially in `Helper`.
- Hardware assumptions are strong: real camera, ESP32 USB serial, Ascend runtime, and `.om` models are required.
