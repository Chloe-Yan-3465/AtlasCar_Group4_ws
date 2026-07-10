#pragma once

namespace car {

class WheelPid {
 public:
  WheelPid(float kp, float ki, float kd, float outputLimit,
           float integralLimit);

  float update(float targetRpm, float measuredRpm, float dtSeconds);
  void setTunings(float kp, float ki, float kd);
  void reset();

  float kp() const { return kp_; }
  float ki() const { return ki_; }
  float kd() const { return kd_; }

 private:
  float kp_;
  float ki_;
  float kd_;
  float outputLimit_;
  float integralLimit_;
  float integral_ = 0.0f;
  float previousError_ = 0.0f;
  bool firstUpdate_ = true;
};

}  // namespace car

