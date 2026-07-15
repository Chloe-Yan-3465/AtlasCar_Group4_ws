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
cd /root/AtlasCar_Group4_ws
bash src/atlas_car/scripts/start_model_workers.sh
```

终端 2：

```bash
cd /root/AtlasCar_Group4_ws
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
  config_file:=/root/AtlasCar_Group4_ws/src/atlas_car/configs/config.yaml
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

`serial_driver_node` 只订阅：

```text
/cmd_vel  geometry_msgs/msg/Twist
```

字段映射：

```text
Twist.linear.x  -> v_x
Twist.linear.y  -> v_y
Twist.angular.z -> angular_z
```

串口输出为 ASCII 文本：

```text
VEL <v_x> <v_y> <angular_z>\r\n
```

例如默认三位小数时：

```text
VEL 0.250 0.000 -0.100\r\n
```

当 `/cmd_vel` 超过 `cmd_timeout` 未更新时，驱动持续发送零速度：

```text
VEL 0.000 0.000 0.000\r\n
```

可使用以下命令单独测试：

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2, y: 0.0}, angular: {z: 0.1}}"
```

## 常用调参项

- 图像：分辨率、帧率、图像文件/摄像头编号、共享内存名。
- 推理：模型与标签路径、输入尺寸、置信度/NMS 阈值、后端、NPU 设备号、频率。
- 感知桥：发布频率、结果超时时间。
- 决策：基础/最大速度、最大角速度、横向与航向控制增益、停车类别及阈值、控制频率。
- 串口：设备、波特率、发送频率、命令超时、浮点小数位数。

ROS 参数可通过以下命令检查：

```bash
ros2 param list /decision_node
ros2 param get /decision_node lane_enter_y
```

修改 YAML 后需要重启对应进程；worker 配置修改后重启 worker 脚本。决策节点多数参数也支持下述运行时动态调整。

## 决策状态机与动态调参

`decision_node` 当前包含以下任务状态：

- `LANE_FOLLOW`：基于车头中线与车道边缘交点的死区巡线控制。
- `PERSON_STOP`：人偶进入车道走廊时抢占并暂停当前任务，连续确认离开后恢复。
- `CROSSWALK`：接近斑马线并低速通过。
- `LEFT_TURN` / `RIGHT_TURN`：接近、固定转向、重新捕获车道。
- `U_TURN`：掉头并切换 `inner/outer` 车道侧记录。
- `PARKING`：仅在内环执行一次横移入库、静止、横移出库和车道恢复。

调试状态发布在：

```text
/decision/status_json
```

`configs/config.yaml` 中的 decision 参数均可在运行时调整。例如：

```bash
ros2 param set /decision_node lane_enter_y 440.0
ros2 param set /decision_node lane_correction_speed_ratio 0.65
ros2 param set /decision_node lane_max_angular 0.7
ros2 param set /decision_node control_rate 15.0
ros2 param set /decision_node right_angular_z -0.6
ros2 param set /decision_node right_approach_bottom_y 0.54
ros2 param set /decision_node p_shift_in_time 1.2
```

动态参数仅在当前进程有效；实车确认后应把最终值写回 `src/atlas_car/configs/config.yaml`。`control_rate` 会在运行时重建决策定时器。转弯、掉头和横移的默认速度/时间只是初始模板，必须先架空车轮或在低速安全场地标定。

巡线短时保持相关参数：

- `lane_hold_time`：车道结果短暂无效或丢帧时，允许复用上一帧有效车道的时间。
- `cmd_hold_time`：车道不可用后极短时间内保留上一条运动命令。
- `hold_speed_ratio` / `hold_max_angular`：命令保持期间降低速度并限制角速度。

这些参数只用于覆盖短时抖动；超过保持窗口仍会停车。调试时可观察 `/decision/status_json` 中的 `lane_hold_active` 和 `cmd_hold_active`。
