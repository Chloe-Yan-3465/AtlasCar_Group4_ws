#include "mecanum_drive.h"

#include <algorithm>
#include <cmath>

namespace car {

void MecanumDrive::inverseKinematics(
    const ChassisVelocity& velocity,
    float wheelTargetRpm[WHEEL_COUNT]) {
  if (WHEEL_RADIUS_M <= 0.0f) {
    std::fill_n(wheelTargetRpm, WHEEL_COUNT, 0.0f);
    return;
  }

  const float rotationArm = HALF_LENGTH_M + HALF_WIDTH_M;
  const float rpmPerRadSecond = 60.0f / (2.0f * PI);

  // X 型麦轮常用逆运动学。若整车某个方向运动不符，先检查轮子安装方向，
  // 再通过 config.h 的 MOTOR_INVERTED 修正单轮方向。
  wheelTargetRpm[FRONT_LEFT] =
      (velocity.vx - velocity.vy - rotationArm * velocity.wz) /
      WHEEL_RADIUS_M * rpmPerRadSecond;
  wheelTargetRpm[FRONT_RIGHT] =
      (velocity.vx + velocity.vy + rotationArm * velocity.wz) /
      WHEEL_RADIUS_M * rpmPerRadSecond;
  wheelTargetRpm[REAR_LEFT] =
      (velocity.vx + velocity.vy - rotationArm * velocity.wz) /
      WHEEL_RADIUS_M * rpmPerRadSecond;
  wheelTargetRpm[REAR_RIGHT] =
      (velocity.vx - velocity.vy + rotationArm * velocity.wz) /
      WHEEL_RADIUS_M * rpmPerRadSecond;

  // 如果任一轮超过允许转速，四轮同比缩放，保持期望运动方向不变。
  float peak = 0.0f;
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    peak = std::max(peak, std::fabs(wheelTargetRpm[i]));
  }
  if (peak > MAX_WHEEL_RPM && peak > 0.0f) {
    const float scale = MAX_WHEEL_RPM / peak;
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
      wheelTargetRpm[i] *= scale;
    }
  }
}

}  // namespace car

