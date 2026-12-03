#pragma once
#include "esp_timer.h"
#include "led_strip.h"

class RGBIndicator{
    private:
        led_strip_handle_t strip;

        uint8_t R;
        uint8_t G;
        uint8_t B;

        bool Blinking;
        bool ON;

        uint32_t ON_MS;
        uint32_t OFF_MS;

        int64_t next_toggle_us;

        void applyColor();
    public:
        RGBIndicator();
        void setColor(uint8_t red, uint8_t green, uint8_t blue);
        void off();
        void blink(uint8_t red, uint8_t green, uint8_t blue, uint32_t on_ms, uint32_t off_ms);
        void update();
        void Initialize();
};