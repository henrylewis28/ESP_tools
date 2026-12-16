
#pragma once

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"

struct JoystickData {
    float x = 0.0f;
    float y = 0.0f;
    bool pressed = false;
    bool valid = false;
};

struct AxisCalibration {
    int min = 0;
    int center = 2048;
    int max = 4095;
    bool invert = false;
};

class Joystick {
public:
    Joystick(adc_oneshot_unit_handle_t adc,
             adc_channel_t xChannel,
             adc_channel_t yChannel,
             gpio_num_t swPin,
             float deadzone = 0.05f);

    esp_err_t init();
    esp_err_t calibrateCenter(int samples = 100);

    void setCalibration(AxisCalibration x,
                        AxisCalibration y);

    JoystickData getData();
    bool wasPressed();

private:
    adc_oneshot_unit_handle_t adc;

    adc_channel_t xChannel;
    adc_channel_t yChannel;
    gpio_num_t swPin;

    AxisCalibration xCal;
    AxisCalibration yCal;

    float deadzone;

    JoystickData data;
    bool pressEvent = false;

    TaskHandle_t taskHandle = nullptr;
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

    float normalize(int raw,
                    const AxisCalibration& cal);

    void update();
    void samplingLoop();

    static void taskEntry(void* arg);
    static void buttonISR(void* arg);
};
