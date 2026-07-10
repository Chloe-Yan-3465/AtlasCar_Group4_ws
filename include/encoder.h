#pragma once

#include <Arduino.h>

namespace car {

// 一个正交编码器对象对应一个轮子。A/B 两相的每次跳变都会被计数。
class Encoder {
 public:
  Encoder(uint8_t wheelIndex, uint8_t pinA, uint8_t pinB, bool inverted);

  void begin();
  void reset();

  // dtSeconds 是距离上次 sample() 的真实时间。
  // 返回按车轮正方向修正后的 RPM。
  float sample(float dtSeconds);
  int64_t count() const;
  float rpm() const { return rpm_; }

 private:
  uint8_t wheelIndex_;
  uint8_t pinA_;
  uint8_t pinB_;
  bool inverted_;

  volatile int64_t count_ = 0;
  volatile uint8_t previousState_ = 0;
  int64_t previousSampleCount_ = 0;
  float rpm_ = 0.0f;
  mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;

  static void IRAM_ATTR isrRouter(void* argument);
  void IRAM_ATTR handleEdge();
};

}  // namespace car

