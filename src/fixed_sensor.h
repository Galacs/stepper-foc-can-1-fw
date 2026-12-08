#pragma once
#include <Arduino.h>
#include <SimpleFOC.h>
#include <encoders/calibrated/CalibratedSensor.h>
#include <stm32g4xx_hal.h>

extern TIM_HandleTypeDef htim4_;

/** FOC angle from the calibrated SPI; velocity from the AS5047P ABZ (TIM4 x4). */
class FixedCalibratedSensor : public CalibratedSensor {
 public:
  FixedCalibratedSensor(Sensor& wrapped, int n_lut, float* lut)
      : CalibratedSensor(wrapped, n_lut, lut) {}

  void update() override {
    CalibratedSensor::update();

    const uint16_t c   = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4_);
    const uint32_t now = micros();
    const float angle  = getAngle();

    a_buf_[idx_] = angle;      t_buf_[idx_] = now;
    c_buf_[idx_] = c;          ct_buf_[idx_] = now;
    idx_ = (idx_ + 1) % kWin;  if (fill_ < kWin) fill_++;

    if (fill_ >= kWin) {
      const float da  = angle - a_buf_[idx_];
      const float dts = (now - t_buf_[idx_]) * 1e-6f;
      if (dts > 1e-6f) spi_vel_ = da / dts;

      const int16_t d = (int16_t)(uint16_t)(c - c_buf_[idx_]);
      const float dtc = (now - ct_buf_[idx_]) * 1e-6f;
      if (dtc > 1e-6f) abz_vel_ = sign_ * (float)d * (2.0f * PI / cpr_) / dtc;
    }
    last_count_ = c;
  }

  float getVelocity() override { return abz_vel_; }
  float abzVelocity() const { return abz_vel_; }
  float spiVelocity() const { return spi_vel_; }
  uint16_t abzCount() const { return last_count_; }

 private:
  static constexpr uint16_t kWin = 25;

  float    a_buf_[kWin] = {0};
  uint32_t t_buf_[kWin] = {0};
  uint16_t c_buf_[kWin] = {0};
  uint32_t ct_buf_[kWin] = {0};
  uint16_t idx_  = 0;
  uint16_t fill_ = 0;
  float    spi_vel_ = 0.0f;
  float    abz_vel_ = 0.0f;
  float    sign_ = -1.0f;   // ABZ count decreases for + rotation (measured)
  float    cpr_  = 4096.0f; // AS5047P ABI 1024 PPR x 4
  uint16_t last_count_ = 0;
};
