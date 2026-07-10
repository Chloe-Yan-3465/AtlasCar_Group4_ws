#include "wheel_pid.h"

namespace car {

namespace {

float clampValue(float value, float lower, float upper) {
  if (value < lower) {
    return lower;
  }
  if (value > upper) {
    return upper;
  }
  return value;
}

}  // namespace

WheelPid::WheelPid(float kp, float ki, float kd, float outputLimit,
                   float integralLimit)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      outputLimit_(outputLimit),
      integralLimit_(integralLimit) {}

float WheelPid::update(float targetRpm, float measuredRpm, float dtSeconds) {
  if (dtSeconds <= 0.0f) {
    return 0.0f;
  }

  const float error = targetRpm - measuredRpm;
  const float derivative =
      firstUpdate_ ? 0.0f : (error - previousError_) / dtSeconds;

  // 先计算候选积分，再通过输出饱和判断是否接受它，防止积分持续“顶死”。
  const float candidateIntegral = clampValue(
      integral_ + error * dtSeconds, -integralLimit_, integralLimit_);
  const float candidateOutput =
      kp_ * error + ki_ * candidateIntegral + kd_ * derivative;

  const bool saturatedHigh = candidateOutput > outputLimit_;
  const bool saturatedLow = candidateOutput < -outputLimit_;
  if ((!saturatedHigh && !saturatedLow) ||
      (saturatedHigh && error < 0.0f) ||
      (saturatedLow && error > 0.0f)) {
    integral_ = candidateIntegral;
  }

  previousError_ = error;
  firstUpdate_ = false;
  return clampValue(kp_ * error + ki_ * integral_ + kd_ * derivative,
                    -outputLimit_, outputLimit_);
}

void WheelPid::setTunings(float kp, float ki, float kd) {
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
  reset();
}

void WheelPid::reset() {
  integral_ = 0.0f;
  previousError_ = 0.0f;
  firstUpdate_ = true;
}

}  // namespace car
