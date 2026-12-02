#pragma once

#include <Arduino.h>
#include <cstdint>

namespace slave_hw {

class DriveEncoderTim2 {
 public:
  void begin() {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();

    GPIO_InitTypeDef gpio{};
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);

    htim_.Instance = TIM2;
    htim_.Init.Prescaler = 0;
    htim_.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim_.Init.Period = 0xFFFF;
    htim_.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim_.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    TIM_Encoder_InitTypeDef enc{};
    enc.EncoderMode = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC1Filter = 4;
    enc.IC2Polarity = TIM_ICPOLARITY_RISING;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Filter = 4;

    HAL_TIM_Encoder_Init(&htim_, &enc);
    HAL_TIM_Encoder_Start(&htim_, TIM_CHANNEL_ALL);
    prev_cnt_ = static_cast<uint16_t>(TIM2->CNT);
  }

  // Panggil berkala (>= 100 Hz) untuk memperbarui total tick kumulatif
  int32_t update(int8_t dir_sign) {
    const uint16_t now_cnt = static_cast<uint16_t>(TIM2->CNT);
    const int16_t delta = static_cast<int16_t>(now_cnt - prev_cnt_);
    prev_cnt_ = now_cnt;
    total_ticks_ += static_cast<int32_t>(delta) * dir_sign;
    return total_ticks_;
  }

  int32_t ticks() const { return total_ticks_; }

 private:
  TIM_HandleTypeDef htim_{};
  uint16_t prev_cnt_ = 0;
  int32_t total_ticks_ = 0;
};

}  // namespace slave_hw