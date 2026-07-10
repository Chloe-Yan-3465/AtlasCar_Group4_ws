#include "motor_driver.h"

#include <cmath>

#include "config.h"

namespace car {

MotorDriver::MotorDriver(uint8_t wheelIndex, uint8_t pinA, uint8_t pinB,
                         bool inverted)
    : wheelIndex_(wheelIndex),
      pinA_(pinA),
      pinB_(pinB),
      inverted_(inverted) {
  selectMcpwmChannel();
}

void MotorDriver::selectMcpwmChannel() {
  // 两个 MCPWM 单元各有三个定时器。项目只使用其中四组：
  // 轮0~2 -> MCPWM0 的 TIMER0~2，轮3 -> MCPWM1 的 TIMER0。
  switch (wheelIndex_) {
    case FRONT_LEFT:
      unit_ = MCPWM_UNIT_0;
      timer_ = MCPWM_TIMER_0;
      signalA_ = MCPWM0A;
      signalB_ = MCPWM0B;
      break;
    case FRONT_RIGHT:
      unit_ = MCPWM_UNIT_0;
      timer_ = MCPWM_TIMER_1;
      signalA_ = MCPWM1A;
      signalB_ = MCPWM1B;
      break;
    case REAR_LEFT:
      unit_ = MCPWM_UNIT_0;
      timer_ = MCPWM_TIMER_2;
      signalA_ = MCPWM2A;
      signalB_ = MCPWM2B;
      break;
    case REAR_RIGHT:
    default:
      unit_ = MCPWM_UNIT_1;
      timer_ = MCPWM_TIMER_0;
      signalA_ = MCPWM0A;
      signalB_ = MCPWM0B;
      break;
  }
}

void MotorDriver::begin(uint32_t pwmFrequencyHz) {
  mcpwm_gpio_init(unit_, signalA_, pinA_);
  mcpwm_gpio_init(unit_, signalB_, pinB_);

  mcpwm_config_t config = {};
  config.frequency = pwmFrequencyHz;
  config.cmpr_a = 0.0f;
  config.cmpr_b = 0.0f;
  config.counter_mode = MCPWM_UP_COUNTER;
  config.duty_mode = MCPWM_DUTY_MODE_0;
  mcpwm_init(unit_, timer_, &config);

  stop(BRAKE_WHEN_STOPPED);
}

void MotorDriver::writeInputs(float dutyA, float dutyB) {
  mcpwm_set_duty(unit_, timer_, MCPWM_OPR_A,
                 constrain(dutyA, 0.0f, 100.0f));
  mcpwm_set_duty_type(unit_, timer_, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
  mcpwm_set_duty(unit_, timer_, MCPWM_OPR_B,
                 constrain(dutyB, 0.0f, 100.0f));
  mcpwm_set_duty_type(unit_, timer_, MCPWM_OPR_B, MCPWM_DUTY_MODE_0);
}

void MotorDriver::setDuty(float dutyPercent) {
  dutyPercent = constrain(dutyPercent, -100.0f, 100.0f);
  if (inverted_) {
    dutyPercent = -dutyPercent;
  }

  dutyPercent_ = dutyPercent;
  if (std::fabs(dutyPercent) < 0.01f) {
    stop(BRAKE_WHEN_STOPPED);
  } else if (dutyPercent > 0.0f) {
    writeInputs(0.0f, dutyPercent);
  } else {
    writeInputs(-dutyPercent, 0.0f);
  }
}

void MotorDriver::stop(bool brake) {
  dutyPercent_ = 0.0f;
  // 对官方驱动逻辑，双高为制动、双低为滑行。如果你的驱动板真值表不同，
  // 只需调整这里，无需修改 PID 或运动学模块。
  const float level = brake ? 100.0f : 0.0f;
  writeInputs(level, level);
}

}  // namespace car
