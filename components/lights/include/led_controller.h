#pragma once
#include "driver/ledc.h"
#include "driver/gpio.h"

class LEDController{
    private:
        gpio_num_t PIN;
        ledc_channel_t CH;
        ledc_timer_t T_NUM;
        ledc_timer_config_t timer;
        ledc_channel_config_t channel;

    public:
        LEDController(gpio_num_t pin, ledc_channel_t ch, ledc_timer_t num);
        void set(int level);

};