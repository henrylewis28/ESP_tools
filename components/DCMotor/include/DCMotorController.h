#pragma once

#include "driver/ledc.h"
#include "driver/gpio.h"

class DCMotor{
    private:
        gpio_num_t PIN;
        ledc_channel_t CH;
        ledc_timer_t TIMER_NUM;

        float speed;

        static constexpr uint32_t FREQ = 20000;
        static constexpr uint32_t PWM_MAX = 1023;
        static constexpr ledc_mode_t PWM_MODE = LEDC_LOW_SPEED_MODE;

    public:
        DCMotor(gpio_num_t pin, ledc_channel_t channel, ledc_timer_t timer);
        void set_speed(float val);
        float get_speed() const;
        void stop();
};