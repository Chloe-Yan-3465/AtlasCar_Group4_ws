#pragma once

#include <Arduino.h>

namespace car {

enum class StopReason : uint8_t {
  NONE,
  NOT_ARMED,
  COMMAND_TIMEOUT,
  EMERGENCY_STOP
};

class Safety {
 public:
  explicit Safety(uint32_t commandTimeoutMs)
      : commandTimeoutMs_(commandTimeoutMs) {}

  void onVelocityCommand(uint32_t nowMs);
  void emergencyStop();
  void clearEmergencyStop();
  StopReason evaluate(uint32_t nowMs);
  StopReason reason() const { return reason_; }
  bool isStopped() const { return reason_ != StopReason::NONE; }

  static const char* reasonText(StopReason reason);

 private:
  uint32_t commandTimeoutMs_;
  uint32_t lastVelocityCommandMs_ = 0;
  bool armed_ = false;
  bool emergencyStopLatched_ = false;
  StopReason reason_ = StopReason::NOT_ARMED;
};

}  // namespace car

