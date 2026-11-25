#include "DCMotorController.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include <cmath>
#include <algorithm>

DCMotor::DCMotor(gpio_num_t pin, ledc_channel_t channel, ledc_timer_t timer):
PIN(pin),
CH(channel),
TIMER_NUM(timer),
speed(0.0)
{
    // PWM timer
    ledc_timer_config_t timer_config = {};

    timer_config.speed_mode = PWM_MODE;
    timer_config.duty_resolution = LEDC_TIMER_10_BIT;
    timer_config.timer_num = TIMER_NUM;
    timer_config.freq_hz = FREQ;
    timer_config.clk_cfg = LEDC_AUTO_CLK;

    ledc_timer_config(&timer_config);

    // Output pin
    ledc_channel_config_t channel_config = {};

    channel_config.gpio_num = PIN;
    channel_config.speed_mode = PWM_MODE;
    channel_config.channel = CH;
    channel_config.intr_type = LEDC_INTR_DISABLE;
    channel_config.timer_sel = TIMER_NUM;
    channel_config.duty = 0;
    channel_config.hpoint = 0;

    ledc_channel_config(&channel_config);
}

void DCMotor::set_speed(float val){
    // limit speed from 0 to 1
    val = std::clamp(val,0.0f,1.0f);
    // convert to duty input
    uint32_t duty = static_cast<uint32_t>(std::lround(val*PWM_MAX));
    // apply input
    ledc_set_duty(PWM_MODE,CH,duty);
    ledc_update_duty(PWM_MODE,CH);
    speed = val;
}

float DCMotor::get_speed() const{
    return speed;
}

void DCMotor::stop(){
    set_speed(0.0);
}