#include "rgb_indicator.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "led_strip.h"
#include "freertos/FreeRTOS.h"

RGBIndicator::RGBIndicator():
strip(nullptr),
R(0),
G(0),
B(0),
Blinking(false),
ON(false),
ON_MS(0),
OFF_MS(0),
next_toggle_us(0)
{
    led_strip_config_t strip_config = {};
    strip_config.strip_gpio_num = GPIO_NUM_48;
    strip_config.max_leds = 1;
    strip_config.led_model = LED_MODEL_WS2812;
    strip_config.color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB;
    strip_config.flags.invert_out = false;

    led_strip_rmt_config_t rmt_config = {};

    rmt_config.clk_src = RMT_CLK_SRC_DEFAULT;
    rmt_config.resolution_hz = 10 * 1000 * 1000;
    rmt_config.mem_block_symbols = 64;
    rmt_config.flags.with_dma = false;

    led_strip_new_rmt_device(&strip_config,&rmt_config,&strip);
}

void RGBIndicator::applyColor(){
    if (ON){
        led_strip_set_pixel(strip,0,R,G,B);
    } else{
        led_strip_set_pixel(strip,0,0,0,0);
    }
    led_strip_refresh(strip);
}

void RGBIndicator::setColor(uint8_t red, uint8_t green, uint8_t blue){
    R = red;
    G = green;
    B = blue;

    Blinking = false;
    ON = true;

    applyColor();
}

void RGBIndicator::off(){
    Blinking = false;
    ON = false;
    if (strip != nullptr){
        led_strip_clear(strip);
    }
}

void RGBIndicator::blink(uint8_t red, uint8_t green, uint8_t blue, uint32_t on_ms, uint32_t off_ms){
    if (on_ms == 0 || off_ms == 0){
        return;
    }
    R = red;
    G = green;
    B = blue;

    ON_MS = on_ms;
    OFF_MS = off_ms;

    Blinking = true;
    ON = true;

    next_toggle_us = esp_timer_get_time() + static_cast<int64_t>(on_ms)*1000;
    applyColor();
}

void RGBIndicator::update(){
    if (!Blinking){
        return;
    }
    int64_t now = esp_timer_get_time();
    if (now<next_toggle_us){
        return;
    }
    ON = !ON;
    if (ON){
        next_toggle_us = now + static_cast<int64_t>(ON_MS)*1000;
    } else{
        next_toggle_us = now + static_cast<int64_t>(OFF_MS)*1000;
    }
    applyColor();
}


void RGBIndicator::Initialize(){
    //Initialization blink
    setColor(255,0,0);
    vTaskDelay(pdMS_TO_TICKS(500));
    setColor(0,0,255);
    vTaskDelay(pdMS_TO_TICKS(500));
    setColor(0,255,0);
}
