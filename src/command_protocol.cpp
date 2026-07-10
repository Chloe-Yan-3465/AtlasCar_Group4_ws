#include "command_protocol.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace car {

namespace {

bool parseWheelToken(const char* token, int8_t& wheelIndex) {
  if (std::strcmp(token, "FL") == 0 || std::strcmp(token, "0") == 0) {
    wheelIndex = FRONT_LEFT;
    return true;
  }
  if (std::strcmp(token, "FR") == 0 || std::strcmp(token, "1") == 0) {
    wheelIndex = FRONT_RIGHT;
    return true;
  }
  if (std::strcmp(token, "RL") == 0 || std::strcmp(token, "2") == 0) {
    wheelIndex = REAR_LEFT;
    return true;
  }
  if (std::strcmp(token, "RR") == 0 || std::strcmp(token, "3") == 0) {
    wheelIndex = REAR_RIGHT;
    return true;
  }
  return false;
}

}  // namespace

bool CommandProtocol::poll(Stream& stream, Command& command) {
  while (stream.available() > 0) {
    const char incoming = static_cast<char>(stream.read());
    if (incoming == '\r') {
      continue;
    }
    if (incoming == '\n') {
      buffer_[length_] = '\0';
      parseLine(command);
      length_ = 0;
      return true;
    }

    if (length_ < BUFFER_SIZE - 1) {
      buffer_[length_++] = incoming;
    } else {
      // 一行过长时丢弃整行，并返回 INVALID，防止缓冲区溢出。
      length_ = 0;
      command.type = CommandType::INVALID;
      return true;
    }
  }
  return false;
}

void CommandProtocol::parseLine(Command& command) {
  command = {};
  if (length_ == 0) {
    command.type = CommandType::NONE;
    return;
  }

  float a = 0.0f;
  float b = 0.0f;
  float c = 0.0f;
  float d = 0.0f;
  char token[8] = {};
  if (std::sscanf(buffer_, "VEL %f %f %f", &a, &b, &c) == 3 &&
      std::isfinite(a) && std::isfinite(b) && std::isfinite(c)) {
    command.type = CommandType::VELOCITY;
    // 逐字段赋值以兼容 Arduino-ESP32 默认使用的 C++11 工具链。
    command.velocity.vx = a;
    command.velocity.vy = b;
    command.velocity.wz = c;
  } else if (std::sscanf(buffer_, "RPM %f %f %f %f", &a, &b, &c, &d) == 4 &&
             std::isfinite(a) && std::isfinite(b) &&
             std::isfinite(c) && std::isfinite(d)) {
    command.type = CommandType::WHEEL_RPM;
    command.wheelRpm[FRONT_LEFT] = a;
    command.wheelRpm[FRONT_RIGHT] = b;
    command.wheelRpm[REAR_LEFT] = c;
    command.wheelRpm[REAR_RIGHT] = d;
  } else if (std::sscanf(buffer_, "PID %f %f %f", &a, &b, &c) == 3 &&
             std::isfinite(a) && std::isfinite(b) && std::isfinite(c) &&
             a >= 0.0f && b >= 0.0f && c >= 0.0f) {
    command.type = CommandType::SET_PID;
    command.pidWheelIndex = -1;
    command.kp = a;
    command.ki = b;
    command.kd = c;
  } else if (std::sscanf(buffer_, "PID %7s %f %f %f", token, &a, &b, &c) == 4 &&
             std::isfinite(a) && std::isfinite(b) && std::isfinite(c) &&
             a >= 0.0f && b >= 0.0f && c >= 0.0f &&
             parseWheelToken(token, command.pidWheelIndex)) {
    command.type = CommandType::SET_PID;
    command.kp = a;
    command.ki = b;
    command.kd = c;
  } else if (std::strcmp(buffer_, "STOP") == 0) {
    command.type = CommandType::STOP;
  } else if (std::strcmp(buffer_, "CLEAR") == 0) {
    command.type = CommandType::CLEAR_STOP;
  } else if (std::strcmp(buffer_, "STATUS") == 0) {
    command.type = CommandType::STATUS;
  } else if (std::strcmp(buffer_, "HELP") == 0) {
    command.type = CommandType::HELP;
  } else {
    command.type = CommandType::INVALID;
  }
}

void CommandProtocol::printHelp(Stream& stream) {
  stream.println(F("Commands:"));
  stream.println(F("  VEL <vx_m/s> <vy_m/s> <wz_rad/s>"));
  stream.println(F("  RPM <FL> <FR> <RL> <RR>"));
  stream.println(F("  PID <kp> <ki> <kd>"));
  stream.println(F("  PID <FL|FR|RL|RR|0..3> <kp> <ki> <kd>"));
  stream.println(F("  STOP      latch emergency stop"));
  stream.println(F("  CLEAR     clear emergency stop; send VEL again"));
  stream.println(F("  STATUS"));
  stream.println(F("  HELP"));
}

}  // namespace car
