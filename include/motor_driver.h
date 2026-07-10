#pragma once

#include <Arduino.h>
#include "driver/mcpwm.h"

namespace car {

// 控制一组“双 PWM 输入”的 H 桥电机驱动。
// dutyPercent 的范围为 -100~100，正负号表示方向，绝对值表示占空比。
class MotorDriver {
 public:
  MotorDriver(uint8_t wheelIndex, uint8_t pinA, uint8_t pinB, bool inverted);

  void begin(uint32_t pwmFrequencyHz);
  void setDuty(float dutyPercent);
  void stop(bool brake);
  float duty() const { return dutyPercent_; }

 private:
  uint8_t wheelIndex_;
  uint8_t pinA_;
  uint8_t pinB_;
  bool inverted_;
  float dutyPercent_ = 0.0f;

  mcpwm_unit_t unit_ = MCPWM_UNIT_0;
  mcpwm_timer_t timer_ = MCPWM_TIMER_0;
  mcpwm_io_signals_t signalA_ = MCPWM0A;
  mcpwm_io_signals_t signalB_ = MCPWM0B;

  void selectMcpwmChannel();
  void writeInputs(float dutyA, float dutyB);
};

}  // namespace car

