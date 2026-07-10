#include "encoder.h"

#include "driver/gpio.h"
#include "esp_attr.h"

#include "config.h"

namespace car {

// 索引由“上一次AB状态 << 2 | 当前AB状态”构成。
// 合法正转跳变返回 +1，反转返回 -1，抖动或非法跨状态返回 0。
static const int8_t DRAM_ATTR QUADRATURE_TABLE[16] = {
    0, -1, +1, 0,
    +1, 0, 0, -1,
    -1, 0, 0, +1,
    0, +1, -1, 0
};

Encoder::Encoder(uint8_t wheelIndex, uint8_t pinA, uint8_t pinB, bool inverted)
    : wheelIndex_(wheelIndex),
      pinA_(pinA),
      pinB_(pinB),
      inverted_(inverted) {}

void Encoder::begin() {
  // 经典 ESP32 的 GPIO34~39 没有内部上拉，因此只能使用 INPUT。
  // 这些引脚需要编码器主动推挽输出，或外接约 4.7k~10k 上拉到 3.3V。
  pinMode(pinA_, pinA_ >= 34 ? INPUT : INPUT_PULLUP);
  pinMode(pinB_, pinB_ >= 34 ? INPUT : INPUT_PULLUP);

  previousState_ =
      (static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(pinA_))) << 1) |
      static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(pinB_)));

  attachInterruptArg(pinA_, &Encoder::isrRouter, this, CHANGE);
  attachInterruptArg(pinB_, &Encoder::isrRouter, this, CHANGE);
  reset();
}

void Encoder::reset() {
  portENTER_CRITICAL(&mux_);
  count_ = 0;
  previousSampleCount_ = 0;
  portEXIT_CRITICAL(&mux_);
  rpm_ = 0.0f;
}

void IRAM_ATTR Encoder::isrRouter(void* argument) {
  static_cast<Encoder*>(argument)->handleEdge();
}

void IRAM_ATTR Encoder::handleEdge() {
  const uint8_t currentState =
      (static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(pinA_))) << 1) |
      static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(pinB_)));
  const uint8_t transition = (previousState_ << 2) | currentState;
  previousState_ = currentState;

  portENTER_CRITICAL_ISR(&mux_);
  count_ += QUADRATURE_TABLE[transition];
  portEXIT_CRITICAL_ISR(&mux_);
}

int64_t Encoder::count() const {
  portENTER_CRITICAL(&mux_);
  const int64_t snapshot = count_;
  portEXIT_CRITICAL(&mux_);
  return inverted_ ? -snapshot : snapshot;
}

float Encoder::sample(float dtSeconds) {
  if (dtSeconds <= 0.0f || COUNTS_PER_WHEEL_REV <= 0.0f) {
    return rpm_;
  }

  const int64_t currentCount = count();
  const int64_t delta = currentCount - previousSampleCount_;
  previousSampleCount_ = currentCount;
  rpm_ = (static_cast<float>(delta) / COUNTS_PER_WHEEL_REV) *
         (60.0f / dtSeconds);
  return rpm_;
}

}  // namespace car

