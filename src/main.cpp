#include <Arduino.h>
#include <cmath>

#include "command_protocol.h"
#include "config.h"
#include "encoder.h"
#include "mecanum_drive.h"
#include "motor_driver.h"
#include "safety.h"
#include "wheel_pid.h"

using namespace car;

// 下面五组数组全部使用同一个轮子索引：
// 0=左前，1=右前，2=左后，3=右后。新增逻辑时不要改变这一约定。
MotorDriver motors[WHEEL_COUNT] = {
    MotorDriver(FRONT_LEFT, MOTOR_PIN_A[FRONT_LEFT], MOTOR_PIN_B[FRONT_LEFT],
                MOTOR_INVERTED[FRONT_LEFT]),
    MotorDriver(FRONT_RIGHT, MOTOR_PIN_A[FRONT_RIGHT], MOTOR_PIN_B[FRONT_RIGHT],
                MOTOR_INVERTED[FRONT_RIGHT]),
    MotorDriver(REAR_LEFT, MOTOR_PIN_A[REAR_LEFT], MOTOR_PIN_B[REAR_LEFT],
                MOTOR_INVERTED[REAR_LEFT]),
    MotorDriver(REAR_RIGHT, MOTOR_PIN_A[REAR_RIGHT], MOTOR_PIN_B[REAR_RIGHT],
                MOTOR_INVERTED[REAR_RIGHT])
};

Encoder encoders[WHEEL_COUNT] = {
    Encoder(FRONT_LEFT, ENCODER_PIN_A[FRONT_LEFT], ENCODER_PIN_B[FRONT_LEFT],
            ENCODER_INVERTED[FRONT_LEFT]),
    Encoder(FRONT_RIGHT, ENCODER_PIN_A[FRONT_RIGHT],
            ENCODER_PIN_B[FRONT_RIGHT], ENCODER_INVERTED[FRONT_RIGHT]),
    Encoder(REAR_LEFT, ENCODER_PIN_A[REAR_LEFT], ENCODER_PIN_B[REAR_LEFT],
            ENCODER_INVERTED[REAR_LEFT]),
    Encoder(REAR_RIGHT, ENCODER_PIN_A[REAR_RIGHT],
            ENCODER_PIN_B[REAR_RIGHT], ENCODER_INVERTED[REAR_RIGHT])
};

WheelPid wheelPids[WHEEL_COUNT] = {
    WheelPid(PID_KP[FRONT_LEFT], PID_KI[FRONT_LEFT], PID_KD[FRONT_LEFT],
             PID_OUTPUT_LIMIT,
             PID_INTEGRAL_LIMIT),
    WheelPid(PID_KP[FRONT_RIGHT], PID_KI[FRONT_RIGHT], PID_KD[FRONT_RIGHT],
             PID_OUTPUT_LIMIT,
             PID_INTEGRAL_LIMIT),
    WheelPid(PID_KP[REAR_LEFT], PID_KI[REAR_LEFT], PID_KD[REAR_LEFT],
             PID_OUTPUT_LIMIT,
             PID_INTEGRAL_LIMIT),
    WheelPid(PID_KP[REAR_RIGHT], PID_KI[REAR_RIGHT], PID_KD[REAR_RIGHT],
             PID_OUTPUT_LIMIT,
             PID_INTEGRAL_LIMIT)
};

CommandProtocol commandProtocol;
Safety safety(COMMAND_TIMEOUT_MS);
ChassisVelocity requestedVelocity;

enum class TargetMode : uint8_t {
  CHASSIS_VELOCITY,
  DIRECT_WHEEL_RPM
};

TargetMode targetMode = TargetMode::CHASSIS_VELOCITY;
float requestedWheelRpm[WHEEL_COUNT] = {};
float targetRpm[WHEEL_COUNT] = {};
float measuredRpm[WHEEL_COUNT] = {};
bool startAssistActive[WHEEL_COUNT] = {};
uint32_t lastControlUs = 0;
uint32_t lastTelemetryMs = 0;
bool stoppedLastCycle = true;

void stopAllWheels() {
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    wheelPids[i].reset();
    targetRpm[i] = 0.0f;
    motors[i].stop(BRAKE_WHEN_STOPPED);
  }
}

void printStatus() {
  Serial.printf("SAFE,%s,TARGET", Safety::reasonText(safety.reason()));
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    Serial.printf(",%.2f", targetRpm[i]);
  }
  Serial.print(",RPM");
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    Serial.printf(",%.2f", measuredRpm[i]);
  }
  Serial.print(",PWM");
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    Serial.printf(",%.2f", motors[i].duty());
  }
  Serial.print(",START");
  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    Serial.printf(",%u", startAssistActive[i] ? 1 : 0);
  }
  Serial.println();
}

void processCommand(const Command& command) {
  switch (command.type) {
    case CommandType::VELOCITY:
      requestedVelocity = command.velocity;
      targetMode = TargetMode::CHASSIS_VELOCITY;
      safety.onVelocityCommand(millis());
      Serial.println(F("OK VEL"));
      break;

    case CommandType::WHEEL_RPM:
      for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        requestedWheelRpm[i] =
            constrain(command.wheelRpm[i], -MAX_WHEEL_RPM, MAX_WHEEL_RPM);
      }
      targetMode = TargetMode::DIRECT_WHEEL_RPM;
      safety.onVelocityCommand(millis());
      Serial.println(F("OK RPM"));
      break;

    case CommandType::SET_PID:
      if (command.pidWheelIndex >= 0 &&
          command.pidWheelIndex < static_cast<int8_t>(WHEEL_COUNT)) {
        wheelPids[command.pidWheelIndex].setTunings(command.kp, command.ki,
                                                    command.kd);
        Serial.printf("OK PID %d %.4f %.4f %.4f\n", command.pidWheelIndex,
                      command.kp, command.ki, command.kd);
      } else {
        for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
          wheelPids[i].setTunings(command.kp, command.ki, command.kd);
        }
        Serial.printf("OK PID ALL %.4f %.4f %.4f\n", command.kp, command.ki,
                      command.kd);
      }
      break;

    case CommandType::STOP:
      safety.emergencyStop();
      requestedVelocity = {};
      stopAllWheels();
      Serial.println(F("OK STOP"));
      break;

    case CommandType::CLEAR_STOP:
      safety.clearEmergencyStop();
      requestedVelocity = {};
      Serial.println(F("OK CLEAR; send VEL to arm"));
      break;

    case CommandType::STATUS:
      printStatus();
      break;

    case CommandType::HELP:
      CommandProtocol::printHelp(Serial);
      break;

    case CommandType::NONE:
      break;

    case CommandType::INVALID:
    default:
      Serial.println(F("ERR invalid command; type HELP"));
      break;
  }
}

void runControlCycle(uint32_t nowUs) {
  float dtSeconds = static_cast<float>(nowUs - lastControlUs) / 1000000.0f;
  lastControlUs = nowUs;

  // 极端阻塞后不让一个异常大的 dt 进入 PID；安全层仍会负责停车。
  if (dtSeconds <= 0.0f || dtSeconds > 0.1f) {
    dtSeconds = static_cast<float>(CONTROL_PERIOD_US) / 1000000.0f;
  }

  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    measuredRpm[i] = encoders[i].sample(dtSeconds);
  }

  const bool mustStop = safety.evaluate(millis()) != StopReason::NONE;
  if (mustStop) {
    if (!stoppedLastCycle) {
      stopAllWheels();
    }
    stoppedLastCycle = true;
    return;
  }

  stoppedLastCycle = false;
  if (targetMode == TargetMode::CHASSIS_VELOCITY) {
    MecanumDrive::inverseKinematics(requestedVelocity, targetRpm);
  } else {
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
      targetRpm[i] = requestedWheelRpm[i];
    }
  }

  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    // 零目标直接制动并清空积分，防止停车后残留积分让车轮再次窜动。
    if (std::fabs(targetRpm[i]) < 0.01f) {
      wheelPids[i].reset();
      startAssistActive[i] = false;
      motors[i].stop(BRAKE_WHEN_STOPPED);
      continue;
    }
    float pwm =
        wheelPids[i].update(targetRpm[i], measuredRpm[i], dtSeconds);
    startAssistActive[i] =
        std::fabs(measuredRpm[i]) < START_ASSIST_RPM_THRESHOLD &&
        std::fabs(pwm) < START_ASSIST_DUTY_PERCENT;
    if (startAssistActive[i]) {
      pwm = targetRpm[i] > 0.0f ? START_ASSIST_DUTY_PERCENT
                                : -START_ASSIST_DUTY_PERCENT;
    }
    motors[i].setDuty(pwm);
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);

  for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
    motors[i].begin(MOTOR_PWM_FREQUENCY_HZ);
    encoders[i].begin();
  }
  stopAllWheels();

  lastControlUs = micros();
  lastTelemetryMs = millis();

  Serial.println(F("\nESP32 mecanum PID controller ready"));
  Serial.println(F("Wheel index: 0=FL, 1=FR, 2=RL, 3=RR"));
  Serial.println(F("WARNING: verify encoder CPR and wheel geometry in config.h"));
  CommandProtocol::printHelp(Serial);
}

void loop() {
  Command command;
  while (commandProtocol.poll(Serial, command)) {
    processCommand(command);
  }

  const uint32_t nowUs = micros();
  if (static_cast<uint32_t>(nowUs - lastControlUs) >= CONTROL_PERIOD_US) {
    runControlCycle(nowUs);
  }

  const uint32_t nowMs = millis();
  if (nowMs - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    lastTelemetryMs = nowMs;
    printStatus();
  }
}
