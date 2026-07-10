#pragma once

#include "config.h"

namespace car {

struct ChassisVelocity {
  float vx = 0.0f;  // 前进为正，单位 m/s
  float vy = 0.0f;  // 向左为正，单位 m/s
  float wz = 0.0f;  // 逆时针为正，单位 rad/s
};

class MecanumDrive {
 public:
  // 输出数组仍严格遵守 FL、FR、RL、RR 的索引顺序，单位为 RPM。
  static void inverseKinematics(const ChassisVelocity& velocity,
                                float wheelTargetRpm[WHEEL_COUNT]);
};

}  // namespace car

