#pragma once

#include <Arduino.h>

namespace car {

// ---------------------------------------------------------------------------
// 轮子索引约定
// ---------------------------------------------------------------------------
// 项目中所有长度为 WHEEL_COUNT 的数组都必须严格使用以下顺序：
//
//   车头
//   [0 左前 FL] ---- [1 右前 FR]
//   [2 左后 RL] ---- [3 右后 RR]
//
// 不要用裸数字访问轮子，优先写 FRONT_LEFT、REAR_RIGHT 等名称。
enum WheelIndex : uint8_t {
  FRONT_LEFT = 0,
  FRONT_RIGHT = 1,
  REAR_LEFT = 2,
  REAR_RIGHT = 3,
  WHEEL_COUNT = 4
};

// 官方示例原有的两路 H 桥控制引脚。每个电机占用两个 PWM 输出。
// MOTOR_PIN_A[i]、MOTOR_PIN_B[i] 和轮子索引 i 一一对应。
constexpr uint8_t MOTOR_PIN_A[WHEEL_COUNT] = {12, 14, 16, 18};
constexpr uint8_t MOTOR_PIN_B[WHEEL_COUNT] = {13, 15, 17, 19};

// 如果某个轮子收到正占空比时实际向后转，将对应项改成 true。
constexpr bool MOTOR_INVERTED[WHEEL_COUNT] = {
    true, false, true, false
};

// 编码器 A/B 相引脚。这里使用当前剩余 GPIO 给出一套可用的默认分配。
// GPIO34、GPIO35 是仅输入引脚，而且没有内部上拉电阻。
constexpr uint8_t ENCODER_PIN_A[WHEEL_COUNT] = {21, 23, 32, 34};
constexpr uint8_t ENCODER_PIN_B[WHEEL_COUNT] = {22, 27, 33, 35};

// 如果车轮正转时测得 RPM 为负，只修改相应项，不要交换运动学索引。
constexpr bool ENCODER_INVERTED[WHEEL_COUNT] = {
    true, false, true, false
};

// 编码器每转一圈车轮产生的“计数边沿数”。
// 本项目对 A/B 两相的上升沿和下降沿都计数，即四倍频。
// GMR编码器 500
// 减速比=1:48
// COUNTS_PER_WHEEL_REV = 电机轴每圈线数 × 4 × 减速比 = 
constexpr float COUNTS_PER_WHEEL_REV = 96000.0f;  // TODO: 按实物修改

// 底盘几何参数，单位为米。HALF_LENGTH/HALF_WIDTH 是车体中心到轮轴的距离。
constexpr float WHEEL_RADIUS_M = 0.030f;  // TODO: 测量轮子有效半径
constexpr float HALF_LENGTH_M = 0.040f;   // TODO: 测量前后轮轴距的一半
constexpr float HALF_WIDTH_M = 0.072f;    // TODO: 测量左右轮距的一半
constexpr float MAX_WHEEL_RPM = 60.0f;    // TODO: 实测空载最大轮速

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t CONTROL_PERIOD_US = 10000;   // 10 ms，即 100 Hz
constexpr uint32_t TELEMETRY_PERIOD_MS = 100;
constexpr uint32_t COMMAND_TIMEOUT_MS = 500;    // 超时未收到 VEL 命令则停车

constexpr uint32_t MOTOR_PWM_FREQUENCY_HZ = 20000;
constexpr bool BRAKE_WHEN_STOPPED = true;  // 延续官方代码：双输入高电平制动

// 第一组 PID 初值只是安全的起点，需要通过实车阶跃测试整定。
constexpr float START_ASSIST_DUTY_PERCENT = 35.0f;
constexpr float START_ASSIST_RPM_THRESHOLD = 5.0f;

// PID arrays follow wheel order: FL, FR, RL, RR.
constexpr float PID_KP[WHEEL_COUNT] = {
    0.35f, 0.35f, 0.35f, 0.35f
};
constexpr float PID_KI[WHEEL_COUNT] = {
    0.00f, 0.00f, 0.00f, 0.00f
};
constexpr float PID_KD[WHEEL_COUNT] = {
    0.00f, 0.00f, 0.00f, 0.00f
};
constexpr float PID_OUTPUT_LIMIT = 40.0f;  // MotorDriver 使用百分比占空比
constexpr float PID_INTEGRAL_LIMIT = 80.0f;

}  // namespace car
