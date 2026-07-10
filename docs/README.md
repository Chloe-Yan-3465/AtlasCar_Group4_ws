# ESP32 麦轮小车 PID 控制项目

## 1. 轮子索引

所有四轮数组和串口状态都严格使用这个顺序：

| 索引 | 名称 | 位置 |
|---:|---|---|
| 0 | `FRONT_LEFT` / FL | 左前 |
| 1 | `FRONT_RIGHT` / FR | 右前 |
| 2 | `REAR_LEFT` / RL | 左后 |
| 3 | `REAR_RIGHT` / RR | 右后 |

```text
        车头
   FL(0)    FR(1)
   RL(2)    RR(3)
```

## 2. 默认接线

| 轮子 | 电机 A | 电机 B | 编码器 A | 编码器 B |
|---|---:|---:|---:|---:|
| FL | GPIO12 | GPIO13 | GPIO21 | GPIO22 |
| FR | GPIO14 | GPIO15 | GPIO23 | GPIO27 |
| RL | GPIO16 | GPIO17 | GPIO32 | GPIO33 |
| RR | GPIO18 | GPIO19 | GPIO34 | GPIO35 |

编码器常见的 4 根线是电源、地、A 相、B 相。ESP32 GPIO 只能接收 3.3V
逻辑信号；如果编码器输出为 5V，必须进行电平转换。

GPIO34、GPIO35 没有内部上拉。如果编码器不是主动推挽输出，应分别外接
约 4.7k～10k 电阻上拉到 3.3V。

## 3. 上电前必须确认

编辑 `include/config.h`：

1. `COUNTS_PER_WHEEL_REV`：车轮一圈的四倍频计数。
2. `WHEEL_RADIUS_M`：麦轮有效半径。
3. `HALF_LENGTH_M`、`HALF_WIDTH_M`：底盘几何尺寸。
4. `MAX_WHEEL_RPM`：安全最大轮速。
5. 电机和编码器的方向修正数组。

常见计算方式：

```text
COUNTS_PER_WHEEL_REV = 电机轴编码器线数 × 4（A/B 双边沿）× 减速比
```

不同厂家对“线数”和“脉冲数”的定义可能不同。最可靠的办法是手动转动车轮
恰好一圈并读取累计计数。

## 4. 固件串口命令

串口为 115200 波特率，命令以换行结束。

```text
VEL 0.10 0.00 0.00
```

`vx` 前进为正，`vy` 向左为正，`wz` 逆时针为正，单位分别是 m/s、m/s、
rad/s。

PID 调试时可以绕过麦轮运动学，直接指定四个轮子的 RPM：

```text
RPM 60 0 0 0
```

这只让左前轮以 60 RPM 转动。四个数字始终依次为 FL、FR、RL、RR。

其他命令：

```text
PID 0.35 0.80 0.00
STATUS
STOP
CLEAR
HELP
```

`VEL` 和 `RPM` 必须持续发送；超过 500 ms 未收到新运动命令就自动停车。
`STOP` 会锁存急停，执行 `CLEAR` 后还必须发送新的运动命令才会启动。

状态格式：

```text
SAFE,NONE,TARGET,<四轮目标RPM>,RPM,<四轮实测RPM>,PWM,<四轮占空比>
```

每组四个数字同样依次为 FL、FR、RL、RR。

## 5. PlatformIO 编译与烧录

查看串口：

```powershell
pio device list
```

假设开发板为 `COM5`：

```powershell
pio run
pio run --target upload --upload-port COM5
pio device monitor --port COM5 --baud 115200
```

串口监视器里可以直接输入命令并按回车。单独输入一次 `VEL` 或 `RPM` 时，
小车最多运动 500 ms，这是正常的失联保护。

## 6. 发送指定时长的临时速度

项目提供了 `tools/car_cli.py`，它会以 10 Hz 自动续发命令，并在指定时间结束
或按下 `Ctrl+C` 后主动发送零速度。

如果当前 Python 没有串口库：

```powershell
python -m pip install pyserial
```

让底盘以 0.1 m/s 前进 2 秒：

```powershell
python tools/car_cli.py --port COM5 drive --vx 0.1 --duration 2
```

向左平移 2 秒：

```powershell
python tools/car_cli.py --port COM5 drive --vy 0.1 --duration 2
```

逆时针旋转 1.5 秒：

```powershell
python tools/car_cli.py --port COM5 drive --wz 0.5 --duration 1.5
```

只让左前轮以 60 RPM 运行 3 秒：

```powershell
python tools/car_cli.py --port COM5 wheel --fl 60 --duration 3
```

指定 PID 参数并立即进行同一次单轮测试：

```powershell
python tools/car_cli.py --port COM5 wheel --fl 60 --duration 3 --kp 0.35 --ki 0.8 --kd 0
```

也可以用 `pid` 子命令只发送参数。不过部分开发板在下次打开串口时会自动复位，
从而丢失 RAM 中的 PID 参数，所以实际整定更推荐上面的组合命令。

注意：串口同一时间只能被一个程序占用。运行调试工具前要先关闭 PlatformIO
串口监视器，反之亦然。

## 7. PID 整定步骤

先把车架稳固架空，一次只测一个轮子。以左前轮为例：

1. 设置 `Ki=0`、`Kd=0`，从较小的 `Kp` 开始。
2. 执行 `wheel --fl 60 --duration 3 --kp 0.1 --ki 0 --kd 0`。
3. 观察状态行中 TARGET、RPM、PWM 三组的第一个数字。
4. 逐步增加 `Kp`，直到实际 RPM 较快接近目标，但不持续振荡。
5. 再从很小的 `Ki` 开始增加，以消除稳定后的转速误差。
6. 速度环通常暂时不需要 `Kd`；只有超调明显且测速平滑时才少量加入。
7. 分别测试 `+60`、`-60` RPM，以及 30、60、100 RPM 等工作点。
8. 四个单轮都稳定后，再测试完整底盘运动。

| 现象 | 优先检查或调整 |
|---|---|
| 响应太慢、长期追不上 | 增大 `Kp`，然后少量增加 `Ki` |
| 转速持续上下振荡 | 减小 `Kp` 或 `Ki` |
| 起步很猛、超调明显 | 减小 `Kp`，检查 `Ki` 是否过大 |
| RPM 与目标符号相反 | 修改 `ENCODER_INVERTED`，不是 PID |
| 车轮方向错误 | 修改 `MOTOR_INVERTED` |
| PWM 到 ±100 仍很慢 | 检查供电、机械阻力、计数参数和最大转速 |

通过串口 `PID` 修改的参数只保存在 RAM 中。重启后恢复 `config.h` 中的默认值。
确定参数后，把结果写回 `DEFAULT_KP`、`DEFAULT_KI`、`DEFAULT_KD` 再重新烧录。

## 8. 后续升级

当前编码器使用 GPIO 中断，便于理解和验证。如果高速运行出现漏计数或 CPU
占用过高，可以只替换 `Encoder` 模块为 ESP32 PCNT 硬件计数，其余架构无需改动。
