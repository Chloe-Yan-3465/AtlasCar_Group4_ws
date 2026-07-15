# AtlasCar ROS 2 工作空间

## 配置

统一配置文件为：

```text
src/atlas_car/configs/config.yaml
```

配置分为两个区域：

- `ros_nodes`：ROS 2 节点参数，由 launch 读取并传给各节点。
- `workers`：YOLO/LaneNet 独立进程参数，由 worker 自己读取，不进入 ROS 2 参数系统。

模型版本通过下面两个字段切换：

```yaml
workers:
  yolo:
    model_path: models/yolo.om
  lanenet:
    model_path: models/lanenet.om
```

相对路径以 `src/atlas_car` 为基准，也可以填写绝对路径。修改配置后只需重启相应节点或 worker，不需要重新编译。

## 编译

在工作空间根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

必须保留 `--symlink-install`，开发期间 Python 源码、launch 和资源采用符号链接方式使用，避免每次修改都重新编译。

## 启动

完整系统需要分别启动 AI worker 和 ROS 2 节点。

终端 1：

```bash
cd /root/AtlasCar_Group4_ws_0714
bash src/atlas_car/scripts/start_model_workers.sh
```

终端 2：

```bash
cd /root/AtlasCar_Group4_ws_0714
bash src/atlas_car/scripts/start_upper_serial.sh
```

两个脚本默认直接读取源码目录中的 `configs/config.yaml`，所以修改参数后无需重新编译。也可以显式指定配置文件：

```bash
bash src/atlas_car/scripts/start_model_workers.sh /absolute/path/to/config.yaml
bash src/atlas_car/scripts/start_upper_serial.sh /absolute/path/to/config.yaml
```

也可手动启动 ROS launch：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch atlas_car upper_serial.launch.py \
  config_file:=/root/AtlasCar_Group4_ws_0714/src/atlas_car/configs/config.yaml
```

## 图像源

通过统一配置中的 `ros_nodes.image_source` 选择图像源：

```yaml
ros_nodes:
  image_source: fake_pic  # fake_pic 使用假图；usb_cam 使用真实 USB 摄像头
```

`fake_pic` 启动 `pic_shm_node` 并读取 `image_path`；`usb_cam` 启动 `camera_shm_node`。修改后重启 launch 即可。

不要同时启动两个图像节点写入同一个 `shm_name`。

## 串口协议

`serial_driver_node` 只订阅决策节点输出的动作数组：

```text
/decision/action_command  std_msgs/msg/Int16MultiArray
```

动作数组包含 6 个 int16 字段：

```text
[motor_0, motor_1, motor_2, motor_3, servo_0, servo_1]
```

串口输出为 14 字节小端二进制帧：

```text
7 * int16 little-endian
[motor_0, motor_1, motor_2, motor_3, servo_0, servo_1, -12345]
```

最后一个字段 `-12345` 是校验值。串口状态发布在：

```text
/serial/status_json
```

可使用以下命令单独测试串口发送链路：

```bash
ros2 topic pub --once /decision/action_command std_msgs/msg/Int16MultiArray \
  "{data: [20, 20, 22, 22, 90, 65]}"
```

## 常用调参项

- 图像：分辨率、帧率、图像文件/摄像头编号、共享内存名。
- 推理：模型与标签路径、输入尺寸、置信度/NMS 阈值、后端、NPU 设备号、频率。
- 感知桥：发布频率、结果超时时间。
- 决策：巡线滤波、转向阈值、基础速度、目标触发区域、停车/转向/掉头动作的速度和时间。
- 串口：设备、波特率。

ROS 参数可通过以下命令检查：

```bash
ros2 param list /decision_node
ros2 param get /decision_node lane_turn_threshold_deg
```

修改 YAML 后需要重启对应进程；worker 配置修改后重启 worker 脚本。

## 决策状态机

`decision_node` 当前包含以下任务状态：

- `LANE_FOLLOW`：根据 LaneNet 输出的 `center_offset` 和 `heading_error` 计算前进或左右修正。
- `PERSON_STOP`：`person` 进入配置的停车 ROI 后抢占当前动作并停车，连续丢失若干帧后恢复。
- `LANDMARK`：检测到 `p`、`back`、`left`、`right` 后执行对应动作序列。
- `SAFE_STOP`：感知结果无效、过期或没有可见车道时停车。

调试状态发布在：

```text
/decision/status_json
```

`configs/config.yaml` 中的 decision 参数包括：

- `person_*`：人偶停车 ROI 和离开确认帧数。
- `parking_approach_*`：停车牌右上区域触发和触发后的靠近速度/时间。
- `parking_*`：停车动作序列速度/时间。
- `left_*` / `right_*` / `back_*`：路标触发区域和动作序列速度/时间。
- `lane_*`：巡线滤波、转向阈值、直行/启动/转向速度。

当前代码读取启动时的参数快照；实车确认后应把最终值写回 `src/atlas_car/configs/config.yaml` 并重启节点。转弯、掉头和停车动作的默认速度/时间只是初始模板，必须先架空车轮或在低速安全场地标定。
