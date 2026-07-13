# AtlasCar 项目长期上下文

> 用途：供后续开发者与 Codex 快速恢复项目背景。内容依据当前仓库代码与配置整理；硬件型号、实机效果等无法由仓库确认的事项均明确标注为待确认。
>
> 最近更新：2026-07-13

### 2026-07-13 推理输入限频更新

- `camera_shm_node` 和 `pic_shm_node` 新增 `shm_fps` 参数；默认仍以 30Hz 采集/发布 `/camera/image_raw`，但只以 10Hz 写入 `atlas_camera_frame` 共享内存，降低模型推理输入频率。
- YOLO/LaneNet worker 默认 `rate` 调整为 10Hz，并记录上一帧共享内存序号；如果读到同一帧，不再重复推理。

### 2026-07-12 感知格式更新

- YOLO 训练类别顺序已依据 `docs/yolo_classes.txt` 固定为：`person`、`back`、`cross`、`right`、`left`、`p`。
- LaneNet 标注依据 `docs/lanenet_label.json` 确认为 LabelMe `line`，每图两条名为 `edge` 的车道边缘。
- LaneNet 后处理现将模型掩码坐标缩放回原图坐标，并按画面底部横坐标区分左右边缘；结果中的 `left_line/right_line` 同时提供 `{k,b}` 和原图像素 `points`。
- `/perception/overlay_image` 优先按模型返回的 `points` 绘制两条车道边缘，画面中线用蓝色箭头表示固定的小车车头方向；YOLO 六类使用不同颜色及语义标签绘制。

### 2026-07-12 决策状态机更新

- `decision_node` 已从简单 P 控制重构为分层任务状态机；不依赖 ROS 的核心逻辑位于 `atlas_car/decision_core.py`，ROS 节点负责订阅、参数和发布。
- 巡线控制不再持续追踪车道中心：仅当画面中线将在图像有效范围内与某条车道边缘相交且超过风险阈值时修正，使用进入/退出滞回、smoothstep 角速度曲线和单周期角速度变化限制，减少摆头。
- 状态包括 `LANE_FOLLOW`、`PERSON_STOP`、`CROSSWALK`、`LEFT_TURN`、`RIGHT_TURN`、`U_TURN` 和 `PARKING`；复杂任务具有 `APPROACH/TURNING/RECOVER` 或对应分阶段模板。
- 人偶是最高业务优先级：只在检测框脚点位于车道走廊时触发，按框底部位置减速/停车，保存被中断任务的阶段与已执行时间，人偶连续离开后恢复。
- 左右转、掉头、斑马线和停车先按检测框 `bottom_y` 到达阈值提交，地标丢失时使用 approach 超时兜底。核心动作按参数化速度和时间执行，恢复阶段等待双车道稳定或超时。
- `back` 完成后切换 `lane_side`；`p` 仅在 `inner` 车道触发，每进程执行一次，依次横移入库、静止 3 秒、横移出库并重新捕获车道。
- 感知消息流超时始终输出零速度；车道不可见时，依赖车道的巡线/接近/恢复阶段停车，而已经提交的核心转向或横移动作可以继续执行。
- 所有动作参数集中在 `src/atlas_car/configs/config.yaml`，除 `control_rate` 外可通过 `ros2 param set /decision_node <name> <value>` 动态调节；满意后需写回 YAML。
- 新增 `/decision/status_json`，发布状态、阶段、原因、车道侧、抢占任务、可见事件、车道风险和最终速度命令。
- 当前速度、角速度、检测框阈值和动作时间均为初始模板，尚未完成实车标定；实机首次测试必须使用架空车轮或低速安全场地。

## 1. 项目目标

AtlasCar 是一个基于 ROS 2 Humble 的智能小车上位机工作空间。当前目标是打通“图像采集 → YOLO 目标检测与 LaneNet 车道感知 → ROS 2 感知桥接 → 行驶决策 → 串口下发底盘速度”的闭环，使车辆能够沿车道行驶，并在检测到指定目标（默认 `stop_sign`、`person`、`obstacle`）时停车。

项目当前更偏向系统联调阶段：已建立完整的软件数据链路、统一配置和安全停车机制，但模型语义、车道参数、底盘协议及实车控制效果仍需在目标硬件上验证和调优。

## 2. 硬件环境

### 代码与配置可确认的硬件接口

- 计算平台使用 Ascend 推理模型（`.om`），通过 `ais_bench.infer.interface.InferSession` 调用，默认 NPU `device_id: 0`。
- 图像输入支持 Linux V4L2/OpenCV 摄像头，依次尝试 `/dev/video0`、`/dev/video1`、`/dev/video2` 和配置的摄像头编号。
- 默认图像规格为 1280×720；摄像头/图片节点默认 30 FPS 采集或发布 ROS 图像，但写入模型输入共享内存的默认频率为 10Hz。
- 上位机通过 `/dev/ttyUSB0`、115200 baud 与下位机/底盘通信。
- 底盘接收三自由度速度量：前后 `v_x`、横移 `v_y`、旋转 `angular_z`。仓库中的旧动作类包含四电机速度组合，但当前闭环没有直接使用这些动作类。

### 待确认并补充

- Ascend 开发板/模组的准确型号、操作系统镜像和 CANN/驱动版本。
- 摄像头型号、视场角、安装高度/俯角及最终设备节点。
- 底盘、主控板、电机与驱动板型号；轮式结构及速度单位。
- 下位机固件版本，以及 `VEL` 协议和 ACK 格式是否已与固件最终对齐。
- 供电、急停和其他传感器配置。

## 3. 软件架构

### 基础环境

- ROS 2 Humble，Python 包名 `atlas_car`，构建类型 `ament_python`。
- 主要依赖：`rclpy`、OpenCV、NumPy、`cv_bridge`、PyYAML、pyserial、ONNX Runtime；Ascend `.om` 推理额外依赖 `ais_bench`/CANN 环境。
- 统一运行配置：`src/atlas_car/configs/config.yaml`。`ros_nodes` 由 launch 读取（其中 `image_source` 用于选择图像节点，其余节点配置注入 ROS 参数），`workers` 由两个独立推理进程直接读取。

### 数据流

```text
pic_shm_node（当前默认）或 camera_shm_node
  ├─ POSIX 共享内存 atlas_camera_frame
  └─ ROS /camera/image_raw（可关闭）
             │
       ┌─────┴─────┐
       │           │
yolo_worker   lanenet_worker          （独立于 ROS 2 的 Python 进程）
       │           │
atlas_yolo_result  atlas_lane_result   （JSON 共享内存）
       └─────┬─────┘
             │
perception_bridge_node
  ├─ /perception/detections_json
  ├─ /perception/lane_json
  ├─ /perception/status_json
  └─ /perception/overlay_image
             │
       decision_node
             │ /cmd_vel (geometry_msgs/Twist)
             ▼
    serial_driver_node
             │ `VEL <v_x> <v_y> <angular_z>\r\n`
             ▼
          下位机/底盘
```

### 关键设计

- 图像与推理结果通过 POSIX 共享内存传输，避免大图像在推理进程间反复复制；共享内存头使用奇偶序列号检测并发写入。
- YOLO 和 LaneNet 分进程运行，各自默认 10Hz；worker 会跳过重复的共享内存帧。模型后缀为 `.om` 时自动选择 Ascend `ais_bench`，其他模型走 ONNX Runtime CPU 后端。
- 感知桥以 20 Hz 将共享内存结果转换为 ROS 话题，并生成叠加检测框/车道线的调试图像。
- 决策节点采用任务状态机；正常巡线基于车头中线与车道边缘交点风险，复杂地标采用可调的分阶段动作模板。
- 安全策略：感知结果超时、车道不可见/无效或检测到指定停车类别时发布零速度；串口节点在 `/cmd_vel` 超时及退出时也发送零速度。
- 串口节点支持断线重连，并识别 `$ACK,<seq>`、`SUCC`、`SUCCESS`、`OK`、`FAIL` 等回复，通过 `/serial/status_json` 发布状态。

### 启动方式

构建时使用：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

运行时需要两个终端：

```bash
bash src/atlas_car/scripts/start_model_workers.sh
bash src/atlas_car/scripts/start_upper_serial.sh
```

`upper_serial.launch.py` 根据 `ros_nodes.image_source` 二选一启动图像节点：`fake_pic` 启动 `pic_shm_node`，`usb_cam` 启动 `camera_shm_node`；随后启动 `perception_bridge_node`、`decision_node` 和 `serial_driver_node`。launch 保证不会同时启动两个图像节点写入 `atlas_camera_frame`。

## 4. 当前完成内容

### 已有实现

- ROS 2 Python 包、安装入口、launch 文件及双脚本启动流程。
- 统一 YAML 配置，支持切换模型路径、推理后端、共享内存名、频率、控制参数和串口参数。
- 静态图片与真实摄像头两种图像源，并可选发布 ROS Image。
- 图像/JSON 共享内存读写协议及并发一致性检查。
- YOLO 和 LaneNet 的预处理、推理后端封装、后处理、标准结果结构及独立 worker。
- 多份 Ascend `.om` 模型；当前默认模型为 `models/yolo.om` 和 `models/lanenet.om`。
- 感知结果 ROS 桥接、结果过期判断、状态话题和可视化叠加图。
- 带死区/滞回的巡线、人偶抢占停车、斑马线、左右转、掉头及横移停车状态机，输出标准 `/cmd_vel`。
- ASCII 速度串口驱动、重连、ACK/状态读取、命令超时停车和退出停车。
- 仓库中存在旧版基础/复合动作类，可描述四轮动作序列，但尚未接入当前 `Twist` 控制链路。
- 工作空间内已有 `build/`、`install/` 和 `log/` 产物，表明至少执行过构建；仅凭仓库内容不能确认当前版本已完成端到端实机验证。

### 当前限制与风险

- `configs/yolo.yaml`、`configs/lanenet.yaml` 是模型格式说明/独立配置，实际启动脚本读取的是 `configs/config.yaml`；后续应避免参数继续漂移。
- 配置注释和模型代码均提示当前阶段以跑通为主，YOLO 输出语义、LaneNet 方向/偏移和阈值不保证正确。
- 当前默认使用静态图片，不代表摄像头、NPU、串口和底盘已完成联调。
- 状态机已建立，但当前目标距离仍使用检测框 `bottom_y` 近似，核心动作仍以时间模板为主，缺少里程计/IMU 闭环，必须实车标定。
- `.om` 推理依赖目标机上的 `ais_bench`；直接 ACL/CANN 后端仍为 TODO。
- 仓库未发现自动化测试、标定数据、实测指标、部署环境锁定文件或明确验收记录。
- 当前目录虽有 `.git` 目录，但执行 Git 命令未识别为有效仓库；版本历史和工作区状态暂不可用，需检查仓库元数据。

## 5. 下一步任务

建议按以下优先级推进：

1. **确认硬件与协议**：补齐开发板、CANN、摄像头、底盘、固件版本；用串口工具确认 `VEL` 单位、符号、坐标系和 ACK 格式。
2. **完成目标机冒烟测试**：验证 ROS 环境、`ais_bench`、两个 `.om` 模型加载、共享内存、摄像头枚举和串口权限。
3. **逐段联调数据链路**：先用 `00266.jpg` 验证 worker 输出和 overlay，再切真实摄像头，最后接串口；记录各段频率、延迟和过期率。
4. **验证并校准感知**：确认 YOLO 类别标签/框坐标和 LaneNet 输出张量；校准车道左右、偏移与航向误差符号，选择并固定正确的模型版本和阈值。
5. **底盘安全测试**：架空车轮或低速场地验证 `linear.x/y`、`angular.z` 方向和量纲，测试断感知、断 ROS、断串口、程序退出时的停车行为，并配置物理急停。
6. **实车控制调参**：从低速开始调整 `base_speed`、`kp_offset`、`kp_heading`、`max_angular`，随后增加弯道降速、输出平滑和控制状态机。
7. **完善停车策略**：结合检测框尺寸/位置或距离估计，避免仅凭类别置信度停车；根据赛题/道路任务接入必要的复杂动作。
8. **补工程保障**：为共享内存协议、后处理、决策和串口格式增加单元/集成测试；增加日志、性能统计、启动前依赖检查和故障诊断文档。
9. **整理配置与版本管理**：明确唯一配置来源，归档非默认模型及其指标，修复/确认 Git 元数据，并记录每次实机验证结论。

## 维护约定

后续每次完成重要功能、改变硬件/接口、切换默认模型或得到实机结论后，应同步更新本文件的“硬件环境”“当前完成内容”和“下一步任务”。不要把计划写成已完成；实机验证结论应包含日期、硬件/模型版本、关键参数和结果。
