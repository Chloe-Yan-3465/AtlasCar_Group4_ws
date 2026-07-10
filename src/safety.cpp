#include "safety.h"

namespace car {

void Safety::onVelocityCommand(uint32_t nowMs) {
  lastVelocityCommandMs_ = nowMs;
  if (!emergencyStopLatched_) {
    armed_ = true;
  }
}

void Safety::emergencyStop() {
  emergencyStopLatched_ = true;
  armed_ = false;
  reason_ = StopReason::EMERGENCY_STOP;
}

void Safety::clearEmergencyStop() {
  emergencyStopLatched_ = false;
  armed_ = false;
  reason_ = StopReason::NOT_ARMED;
}

StopReason Safety::evaluate(uint32_t nowMs) {
  if (emergencyStopLatched_) {
    reason_ = StopReason::EMERGENCY_STOP;
  } else if (!armed_) {
    reason_ = StopReason::NOT_ARMED;
  } else if (nowMs - lastVelocityCommandMs_ > commandTimeoutMs_) {
    armed_ = false;
    reason_ = StopReason::COMMAND_TIMEOUT;
  } else {
    reason_ = StopReason::NONE;
  }
  return reason_;
}

const char* Safety::reasonText(StopReason reason) {
  switch (reason) {
    case StopReason::NONE:
      return "NONE";
    case StopReason::NOT_ARMED:
      return "NOT_ARMED";
    case StopReason::COMMAND_TIMEOUT:
      return "COMMAND_TIMEOUT";
    case StopReason::EMERGENCY_STOP:
      return "EMERGENCY_STOP";
    default:
      return "UNKNOWN";
  }
}

}  // namespace car

