#include <Arduino.h>

#include "driver/gpio.h"
#include "esp_attr.h"

#include "config.h"
#include "motor_driver.h"
#include "wheel_pid.h"

using namespace car;

namespace {

constexpr uint8_t TEST_WHEEL = FRONT_LEFT;
constexpr uint8_t TEST_ENCODER_PIN_A = 21;
constexpr uint8_t TEST_ENCODER_PIN_B = 22;

constexpr float TEST_TARGET_RPM = MAX_WHEEL_RPM;

static const int8_t DRAM_ATTR QUADRATURE_TABLE[16] = {
    0, -1, +1, 0,
    +1, 0, 0, -1,
    -1, 0, 0, +1,
    0, +1, -1, 0
};

MotorDriver testMotor(TEST_WHEEL, MOTOR_PIN_A[TEST_WHEEL],
                      MOTOR_PIN_B[TEST_WHEEL], MOTOR_INVERTED[TEST_WHEEL]);
WheelPid testPid(PID_KP[TEST_WHEEL], PID_KI[TEST_WHEEL],
                 PID_KD[TEST_WHEEL], PID_OUTPUT_LIMIT, PID_INTEGRAL_LIMIT);

volatile int64_t rawCount = 0;
volatile uint32_t edgeCount = 0;
volatile uint32_t invalidTransitionCount = 0;
volatile uint8_t previousState = 0;
volatile uint8_t lastTransition = 0;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

int64_t previousSampleCount = 0;
int64_t lastDeltaCount = 0;
float measuredRpm = 0.0f;
float outputDuty = 0.0f;
bool startAssistActive = false;
uint32_t lastControlUs = 0;
uint32_t lastTelemetryMs = 0;

uint8_t readEncoderState() {
  return (static_cast<uint8_t>(
              gpio_get_level(static_cast<gpio_num_t>(TEST_ENCODER_PIN_A)))
          << 1) |
         static_cast<uint8_t>(
             gpio_get_level(static_cast<gpio_num_t>(TEST_ENCODER_PIN_B)));
}

void IRAM_ATTR handleEncoderEdge() {
  const uint8_t currentState =
      (static_cast<uint8_t>(
           gpio_get_level(static_cast<gpio_num_t>(TEST_ENCODER_PIN_A)))
       << 1) |
      static_cast<uint8_t>(
          gpio_get_level(static_cast<gpio_num_t>(TEST_ENCODER_PIN_B)));
  const uint8_t transition = (previousState << 2) | currentState;
  const int8_t delta = QUADRATURE_TABLE[transition];

  previousState = currentState;

  portENTER_CRITICAL_ISR(&encoderMux);
  rawCount += delta;
  edgeCount++;
  lastTransition = transition;
  if (delta == 0 && ((transition >> 2) != (transition & 0x03))) {
    invalidTransitionCount++;
  }
  portEXIT_CRITICAL_ISR(&encoderMux);
}

int64_t correctedCount(int64_t count) {
  return ENCODER_INVERTED[TEST_WHEEL] ? -count : count;
}

void resetEncoderCounters() {
  portENTER_CRITICAL(&encoderMux);
  rawCount = 0;
  edgeCount = 0;
  invalidTransitionCount = 0;
  previousState = readEncoderState();
  lastTransition = previousState;
  portEXIT_CRITICAL(&encoderMux);

  previousSampleCount = 0;
  lastDeltaCount = 0;
  measuredRpm = 0.0f;
  testPid.reset();
}

void printHeader() {
  Serial.println();
  Serial.println(F("LEFT_FRONT_ENCODER_TEST"));
  Serial.printf("Target RPM: %.2f\n", TEST_TARGET_RPM);
  Serial.printf("Motor PWM pins: GPIO%u GPIO%u\n", MOTOR_PIN_A[TEST_WHEEL],
                MOTOR_PIN_B[TEST_WHEEL]);
  Serial.printf("Encoder A/B pins: GPIO%u GPIO%u\n", TEST_ENCODER_PIN_A,
                TEST_ENCODER_PIN_B);
  Serial.printf("PWM frequency: %lu Hz\n",
                static_cast<unsigned long>(MOTOR_PWM_FREQUENCY_HZ));
  Serial.println(F("CSV columns:"));
  Serial.println(F(
      "MS,TARGET_RPM,MEASURED_RPM,PWM,A,B,AB,RAW_COUNT,COUNT,DELTA,"
      "EDGES,INVALID,LAST_TRANSITION,START_ASSIST"));
}

void runControlCycle(uint32_t nowUs) {
  float dtSeconds = static_cast<float>(nowUs - lastControlUs) / 1000000.0f;
  lastControlUs = nowUs;
  if (dtSeconds <= 0.0f || dtSeconds > 0.1f) {
    dtSeconds = static_cast<float>(CONTROL_PERIOD_US) / 1000000.0f;
  }

  int64_t rawSnapshot = 0;
  portENTER_CRITICAL(&encoderMux);
  rawSnapshot = rawCount;
  portEXIT_CRITICAL(&encoderMux);

  const int64_t currentCount = correctedCount(rawSnapshot);
  lastDeltaCount = currentCount - previousSampleCount;
  previousSampleCount = currentCount;

  measuredRpm = (static_cast<float>(lastDeltaCount) / COUNTS_PER_WHEEL_REV) *
                (60.0f / dtSeconds);
  outputDuty = testPid.update(TEST_TARGET_RPM, measuredRpm, dtSeconds);

  startAssistActive =
      fabsf(TEST_TARGET_RPM) > 0.01f &&
      fabsf(measuredRpm) < START_ASSIST_RPM_THRESHOLD &&
      fabsf(outputDuty) < START_ASSIST_DUTY_PERCENT;
  if (startAssistActive) {
    outputDuty = TEST_TARGET_RPM > 0.0f ? START_ASSIST_DUTY_PERCENT
                                        : -START_ASSIST_DUTY_PERCENT;
  }

  testMotor.setDuty(outputDuty);
}

void printTelemetry() {
  int64_t rawSnapshot = 0;
  uint32_t edgeSnapshot = 0;
  uint32_t invalidSnapshot = 0;
  uint8_t transitionSnapshot = 0;
  portENTER_CRITICAL(&encoderMux);
  rawSnapshot = rawCount;
  edgeSnapshot = edgeCount;
  invalidSnapshot = invalidTransitionCount;
  transitionSnapshot = lastTransition;
  portEXIT_CRITICAL(&encoderMux);

  const uint8_t state = readEncoderState();
  const uint8_t levelA = (state >> 1) & 0x01;
  const uint8_t levelB = state & 0x01;
  const int64_t countSnapshot = correctedCount(rawSnapshot);

  Serial.printf(
      "%lu,%.2f,%.2f,%.2f,%u,%u,%u,%lld,%lld,%lld,%lu,%lu,0x%02X,%u\n",
                static_cast<unsigned long>(millis()), TEST_TARGET_RPM,
                measuredRpm, outputDuty, levelA, levelB, state,
                static_cast<long long>(rawSnapshot),
                static_cast<long long>(countSnapshot),
                static_cast<long long>(lastDeltaCount),
                static_cast<unsigned long>(edgeSnapshot),
                static_cast<unsigned long>(invalidSnapshot),
      transitionSnapshot, startAssistActive ? 1 : 0);
}

}  // namespace

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);

  pinMode(TEST_ENCODER_PIN_A, INPUT_PULLUP);
  pinMode(TEST_ENCODER_PIN_B, INPUT_PULLUP);
  resetEncoderCounters();
  attachInterrupt(digitalPinToInterrupt(TEST_ENCODER_PIN_A), handleEncoderEdge,
                  CHANGE);
  attachInterrupt(digitalPinToInterrupt(TEST_ENCODER_PIN_B), handleEncoderEdge,
                  CHANGE);

  testMotor.begin(MOTOR_PWM_FREQUENCY_HZ);
  testMotor.stop(false);

  lastControlUs = micros();
  lastTelemetryMs = millis();

  printHeader();
}

void loop() {
  const uint32_t nowUs = micros();
  if (static_cast<uint32_t>(nowUs - lastControlUs) >=
      CONTROL_PERIOD_US) {
    runControlCycle(nowUs);
  }

  const uint32_t nowMs = millis();
  if (nowMs - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    lastTelemetryMs = nowMs;
    printTelemetry();
  }
}
