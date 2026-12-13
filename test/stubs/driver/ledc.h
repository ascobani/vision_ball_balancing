// Host-only stand-in: remembers the duty of each PWM channel instead of driving pins.
#pragma once
#include <cstdint>
#include "esp_err.h"
enum ledc_mode_t { LEDC_LOW_SPEED_MODE };
enum ledc_timer_t { LEDC_TIMER_0, LEDC_TIMER_1 };
enum ledc_timer_bit_t { LEDC_TIMER_14_BIT = 14 };
enum ledc_channel_t { LEDC_CHANNEL_0, LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3 };
enum ledc_clk_cfg_t { LEDC_AUTO_CLK };
enum ledc_intr_type_t { LEDC_INTR_DISABLE };
struct ledc_timer_config_t {
    ledc_mode_t speed_mode; ledc_timer_bit_t duty_resolution; ledc_timer_t timer_num;
    uint32_t freq_hz; ledc_clk_cfg_t clk_cfg;
};
struct ledc_channel_config_t {
    int gpio_num; ledc_mode_t speed_mode; ledc_channel_t channel; ledc_intr_type_t intr_type;
    ledc_timer_t timer_sel; uint32_t duty; int hpoint;
};
inline uint32_t stub_duty[4] = {};
inline esp_err_t ledc_timer_config(const ledc_timer_config_t *) { return ESP_OK; }
inline esp_err_t ledc_channel_config(const ledc_channel_config_t *c) { stub_duty[c->channel] = c->duty; return ESP_OK; }
inline esp_err_t ledc_set_duty(ledc_mode_t, ledc_channel_t channel, uint32_t duty) { stub_duty[channel] = duty; return ESP_OK; }
inline esp_err_t ledc_update_duty(ledc_mode_t, ledc_channel_t) { return ESP_OK; }
