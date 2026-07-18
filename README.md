# Atlas Car ROS 2 Upper Controller

本仓库是 Atlas/OrangePi 智能车上位机 ROS 2 Humble 工作空间。核心包为 `src/atlas_car`，负责摄像头/图片输入、共享内存图像发布、YOLO 与 LaneNet 推理结果桥接、决策控制，以及通过串口向下位机发送动作帧。

## 功能概览

- 图像源支持 USB 摄像头或本地图片/图片目录。
- 模型推理 worker 独立于 ROS 运行，通过共享内存读取图像并写回 JSON 结果。
- ROS 节点将共享内存推理结果发布为标准 ROS topic，并输出可视化 overlay 图像。
- 决策节点融合目标检测与车道线结果，输出 6 字段动作命令。
- 串口节点将动作命令编码为二进制 int16 小端帧，发送给下位机控制器。

## 目录结构

```text
.
├── docs/                         # 项目说明、示例图片、辅助脚本
└── src/atlas_car/
    ├── atlas_car/                # ROS 节点、决策、串口、共享内存工具
    │   ├── actions/              # 基础动作与复合动作序列
    │   ├── model_infer/          # YOLO / LaneNet 推理封装与后处理
    │   ├── camera_shm_node.py    # USB 摄像头图像源
    │   ├── pic_shm_node.py       # 图片/图片目录图像源
    │   ├── perception_bridge_node.py
    │   ├── decision_node.py
    │   ├── decision_core.py
    │   ├── serial_driver_node.py
    │   ├── serial_protocol.py
    │   └── shm_utils.py
    ├── configs/
    │   ├── config.yaml           # 主配置文件
    │   └── labels.txt            # YOLO 类别
    ├── launch/
    │   └── upper_serial.launch.py
    ├── models/                   # Ascend .om 模型文件
    ├── scripts/
    │   ├── start_model_workers.sh
    │   └── start_upper_serial.sh
    ├── tools/
    │   ├── yolo_worker.py
    │   └── lanenet_worker.py
    └── test/                     # pytest 测试
```

## 运行环境

该项目面向真实小车硬件环境，通常需要：

- Ubuntu / ROS 2 Humble
- Python 3
- OpenCV、NumPy、PyYAML、pyserial、cv_bridge
- Ascend 推理运行环境，当前配置默认使用 `.om` 模型
- USB 摄像头或测试图片
- 下位机串口设备，默认 `/dev/ttyUSB0`

ROS 包依赖写在 `src/atlas_car/package.xml`，Python 安装依赖写在 `src/atlas_car/setup.py`。

## 构建

在工作空间根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 使用方法

### 1. 检查配置

主配置文件：

```bash
src/atlas_car/configs/config.yaml
```

常用配置项：

- `ros_nodes.image_source`: 图像源，支持 `usb_cam` 或 `fake_pic`
- `ros_nodes.camera_shm_node`: USB 摄像头参数
- `ros_nodes.pic_shm_node`: 本地图片/图片目录参数
- `ros_nodes.perception_bridge_node`: 感知结果共享内存名与发布频率
- `ros_nodes.decision_node`: 决策阈值、ROI、动作速度和动作时长
- `ros_nodes.serial_driver_node`: 串口号和波特率
- `workers.yolo`: YOLO 模型、类别、阈值、共享内存名和推理频率
- `workers.lanenet`: LaneNet 模型、共享内存名和推理频率

切换图像源示例：

```yaml
ros_nodes:
  image_source: usb_cam   # 使用真实摄像头
```

或：

```yaml
ros_nodes:
  image_source: fake_pic  # 使用 pic_shm_node 读取图片/图片目录
```

注意：不要让 `camera_shm_node` 和 `pic_shm_node` 同时写同一个 `shm_name`。

### 2. 启动模型 worker

第一个终端：

```bash
bash src/atlas_car/scripts/start_model_workers.sh
```

传入自定义配置文件：

```bash
bash src/atlas_car/scripts/start_model_workers.sh /absolute/path/to/config.yaml
```

该脚本会同时启动：

- `tools/yolo_worker.py`
- `tools/lanenet_worker.py`

两个 worker 都不是 ROS 节点，它们直接读写共享内存。

### 3. 启动 ROS 上位机节点

第二个终端：

```bash
bash src/atlas_car/scripts/start_upper_serial.sh
```

传入自定义配置文件：

```bash
bash src/atlas_car/scripts/start_upper_serial.sh /absolute/path/to/config.yaml
```

该脚本会 source ROS 环境和 `install/setup.bash`，然后执行：

```bash
ros2 launch atlas_car upper_serial.launch.py config_file:=src/atlas_car/configs/config.yaml
```

launch 文件会按 `ros_nodes.image_source` 选择启动 `camera_shm_node` 或 `pic_shm_node`，并同时启动：

- `perception_bridge_node`
- `decision_node`
- `serial_driver_node`

## ROS 节点与 Topic

### 图像源节点

`camera_shm_node`

- 从 USB 摄像头读取 BGR 图像
- 写入图像共享内存
- 可选发布 `/camera/image_raw`

`pic_shm_node`

- 从单张图片或图片目录读取 BGR 图像
- 写入图像共享内存
- 可选发布 `/camera/image_raw`

### 感知桥接节点

`perception_bridge_node`

- 读取 YOLO JSON 共享内存
- 读取 LaneNet JSON 共享内存
- 读取原始图像共享内存并绘制 overlay
- 发布：

```text
/perception/detections_json  std_msgs/String
/perception/lane_json        std_msgs/String
/perception/status_json      std_msgs/String
/perception/overlay_image    sensor_msgs/Image
```

### 决策节点

`decision_node`

- 订阅：

```text
/perception/detections_json
/perception/lane_json
```

- 发布：

```text
/decision/action_command     std_msgs/Int16MultiArray
/decision/status_json        std_msgs/String
```

动作命令是 6 个整数：

```text
[motor_0, motor_1, motor_2, motor_3, servo_0, servo_1]
```

### 串口节点

`serial_driver_node`

- 订阅：

```text
/decision/action_command
```

- 发布：

```text
/serial/status_json
```

- 串口默认参数：

```yaml
port: /dev/ttyUSB0
baudrate: 115200
```

## 数据流

整体数据流：

```text
USB 摄像头 / 本地图片
        |
        v
camera_shm_node / pic_shm_node
        |
        |  图像共享内存 atlas_camera_frame
        v
+----------------------+        +----------------------+
| yolo_worker          |        | lanenet_worker       |
| 目标检测             |        | 车道线检测           |
+----------------------+        +----------------------+
        |                               |
        | YOLO JSON 共享内存            | Lane JSON 共享内存
        | atlas_yolo_result             | atlas_lane_result
        v                               v
              perception_bridge_node
                         |
                         | ROS JSON topics
                         v
                   decision_node
                         |
                         | /decision/action_command
                         v
                 serial_driver_node
                         |
                         | int16 小端二进制帧
                         v
                    下位机控制器
```

### 共享内存数据

共享内存工具在 `atlas_car/shm_utils.py`。

图像共享内存：

- magic: `ATLASIMG`
- payload: `uint8` BGR 图像
- header 包含版本号、序列号、时间戳、宽高、通道数、dtype 和数据长度
- 写入时使用奇偶序列号避免读取到半帧数据

JSON 共享内存：

- magic: `ATLASJSN`
- payload: UTF-8 JSON
- header 包含版本号、序列号、时间戳和 JSON 长度
- 用于 YOLO 与 LaneNet worker 输出结果

### YOLO 结果格式

`yolo_worker` 写出的 JSON 结构：

```json
{
  "seq": 1,
  "stamp_ns": 123456789,
  "valid": true,
  "detections": [
    {
      "class_name": "person",
      "confidence": 0.95,
      "bbox": [x1, y1, x2, y2]
    }
  ]
}
```

当前类别来自 `configs/labels.txt`：

```text
person
back
cross
right
left
p
```

### LaneNet 结果格式

`lanenet_worker` 写出的 JSON 结构：

```json
{
  "seq": 1,
  "stamp_ns": 123456789,
  "valid": true,
  "lane_visible": true,
  "center_offset": 0.0,
  "heading_error": 0.0,
  "confidence": 0.9,
  "left_line": {},
  "right_line": {}
}
```

`decision_node` 主要使用：

- `valid`
- `lane_visible`
- `center_offset`
- `heading_error`
- `left_line`
- `right_line`

## 决策逻辑

核心实现：

```text
src/atlas_car/atlas_car/decision_core.py
```

优先级从高到低：

1. `PERSON_STOP`: 检测到人且位于配置 ROI 内时停车。
2. `LANDMARK`: 检测到地标后执行预设动作序列。
3. `LANE_FOLLOW`: 车道线有效时，根据 `center_offset` 和 `heading_error` 巡线。
4. `SAFE_STOP`: 感知无效、过期或车道不可见时停车。

地标优先级：

```python
("p", "back", "left", "right")
```

主要行为：

- `person`: 人在停车 ROI 内时停止，消失若干帧后恢复。
- `p`: 触发停车动作序列，进入停车、等待、掉头、出库和恢复。
- `left`: 前进一段时间后逆时针旋转。
- `right`: 前进一段时间后顺时针旋转。
- `back`: 执行前进与掉头相关动作序列。
- lane follow: 使用滤波后的转向量判断前进、左转或右转。

## 串口协议

实现文件：

```text
src/atlas_car/atlas_car/serial_protocol.py
```

帧格式：

```text
7 个 little-endian int16 = 14 bytes
[motor_0, motor_1, motor_2, motor_3, servo_0, servo_1, -12345]
```

常量：

```text
ACTION_FIELD_COUNT = 6
FRAME_FIELD_COUNT = 7
FRAME_SIZE_BYTES = 14
CHECK_VALUE = -12345
```

串口节点连接成功和关闭时都会尽量发送停止帧。下位机回复支持：

```text
$ACK,<seq>
SUCC
SUCCESS
OK
FAIL
```

## 调试命令

查看 ROS topic：

```bash
ros2 topic list
```

查看感知状态：

```bash
ros2 topic echo /perception/status_json
```

查看决策状态：

```bash
ros2 topic echo /decision/status_json
```

查看串口状态：

```bash
ros2 topic echo /serial/status_json
```

查看 overlay 图像：

```bash
ros2 run rqt_image_view rqt_image_view
```

然后选择：

```text
/perception/overlay_image
```

## 测试

已有 pytest 测试：

```text
src/atlas_car/test/test_decision_core.py
src/atlas_car/test/test_serial_protocol.py
```

可在依赖满足后执行：

```bash
pytest src/atlas_car/test
```

## 常见注意事项

- 修改 `config.yaml` 后需要重启受影响的 worker 或 ROS 节点。
- 当前默认模型是 Ascend `.om`，普通 PC 上可能无法直接运行模型推理。
- `start_upper_serial.sh` 假设已经完成 `colcon build`，且存在 `install/setup.bash`。
- `start_model_workers.sh` 和 `start_upper_serial.sh` 可以传入同一个自定义配置文件，避免 ROS 节点与 worker 使用不同的共享内存名。
- 如果串口未连接，`serial_driver_node` 会持续重连，并通过 `/serial/status_json` 发布错误状态。
- worker 会跳过重复图像序列号；图像过期或共享内存不可用时，会写出 `valid: false` 的结果。
