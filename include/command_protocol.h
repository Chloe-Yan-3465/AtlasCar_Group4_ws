#pragma once

#include <Arduino.h>

#include "mecanum_drive.h"

namespace car {

enum class CommandType : uint8_t {
  NONE,
  VELOCITY,
  WHEEL_RPM,
  SET_PID,
  STOP,
  CLEAR_STOP,
  STATUS,
  HELP,
  INVALID
};

struct Command {
  CommandType type = CommandType::NONE;
  ChassisVelocity velocity;
  // 直接轮速命令，索引依次为 FL、FR、RL、RR。
  float wheelRpm[WHEEL_COUNT] = {};
  int8_t pidWheelIndex = -1;
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;
};

class CommandProtocol {
 public:
  // 非阻塞读取串口。每收到一行（以 \n 结束）就返回 true。
  bool poll(Stream& stream, Command& command);
  static void printHelp(Stream& stream);

 private:
  static constexpr size_t BUFFER_SIZE = 96;
  char buffer_[BUFFER_SIZE] = {};
  size_t length_ = 0;

  void parseLine(Command& command);
};

}  // namespace car
