#include "led_controller.h"
#include "driver/ledc.h"
#include "driver/gpio.h"


LEDController::LEDController(gpio_num_t pin, ledc_channel_t ch, ledc_timer_t num):
PIN(pin),
CH(ch),
T_NUM(num),
timer({}),
channel({})
{
    // initialize timer
    timer.speed_mode = LEDC_LOW_SPEED_MODE;
    timer.duty_resolution = LEDC_TIMER_10_BIT;
    timer.timer_num = T_NUM;
    timer.freq_hz = 5000;
    timer.clk_cfg = LEDC_AUTO_CLK;
    ledc_timer_config(&timer);
    // initialize pin
    channel.gpio_num = PIN;
    channel.speed_mode = LEDC_LOW_SPEED_MODE;
    channel.channel = CH;
    channel.intr_type = LEDC_INTR_DISABLE;
    channel.timer_sel = T_NUM;
    channel.duty = 0;
    channel.hpoint = 0;

    ledc_channel_config(&channel);

}

void LEDController::set(int level){
    if (level < 0 ){
        level = 0;
    }
    if (level > 100){
        level = 100;
    }
    int val = static_cast<int>(level/100.0*1023);
    uint32_t duty = static_cast<uint32_t>(val);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, CH, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH);
}