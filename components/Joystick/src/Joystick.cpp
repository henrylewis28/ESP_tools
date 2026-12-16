
#include "Joystick.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include "esp_timer.h"

Joystick::Joystick(adc_oneshot_unit_handle_t adc,
                   adc_channel_t xChannel,
                   adc_channel_t yChannel,
                   gpio_num_t swPin,
                   float deadzone)
    : adc(adc),
      xChannel(xChannel),
      yChannel(yChannel),
      swPin(swPin),
      deadzone(std::clamp(deadzone, 0.0f, 0.95f))
{
}

esp_err_t Joystick::init()
{
    if (taskHandle != nullptr)
        return ESP_ERR_INVALID_STATE;

    // Configure ADC channels
    adc_oneshot_chan_cfg_t adcConfig = {};

    adcConfig.atten = ADC_ATTEN_DB_12;
    adcConfig.bitwidth = ADC_BITWIDTH_12;

    esp_err_t err;

    err = adc_oneshot_config_channel(
        adc, xChannel, &adcConfig);

    if (err != ESP_OK)
        return err;

    err = adc_oneshot_config_channel(
        adc, yChannel, &adcConfig);

    if (err != ESP_OK)
        return err;

    // Configure switch GPIO
    gpio_config_t swConfig = {};

    swConfig.pin_bit_mask = 1ULL << swPin;
    swConfig.mode = GPIO_MODE_INPUT;
    swConfig.pull_up_en = GPIO_PULLUP_ENABLE;
    swConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;
    swConfig.intr_type = GPIO_INTR_DISABLE;

    err = gpio_config(&swConfig);

    if (err != ESP_OK)
        return err;

    // Calibrate while joystick is stationary
    err = calibrateCenter();

    if (err != ESP_OK)
        return err;

    // Install shared GPIO ISR service
    err = gpio_install_isr_service(0);

    if (err != ESP_OK &&
        err != ESP_ERR_INVALID_STATE)
        return err;

    // Create background sampling task
    BaseType_t result = xTaskCreate(
        taskEntry,
        "joystick",
        3072,
        this,
        3,
        &taskHandle
    );

    if (result != pdPASS)
        return ESP_ERR_NO_MEM;

    // Attach switch interrupt
    err = gpio_isr_handler_add(
        swPin, buttonISR, this);

    if (err == ESP_OK)
        err = gpio_set_intr_type(
            swPin, GPIO_INTR_ANYEDGE);

    if (err == ESP_OK)
        err = gpio_intr_enable(swPin);

    if (err != ESP_OK) {
        gpio_intr_disable(swPin);
        gpio_isr_handler_remove(swPin);
        vTaskDelete(taskHandle);
        taskHandle = nullptr;
    }

    return err;
}


esp_err_t Joystick::calibrateCenter(int samples)
{
    if (samples <= 0)
        return ESP_ERR_INVALID_ARG;

    int64_t xSum = 0;
    int64_t ySum = 0;

    int xRaw;
    int yRaw;

    for (int i = 0; i < samples; i++) {

        esp_err_t err = adc_oneshot_read(
            adc, xChannel, &xRaw);

        if (err != ESP_OK)
            return err;

        err = adc_oneshot_read(
            adc, yChannel, &yRaw);

        if (err != ESP_OK)
            return err;

        xSum += xRaw;
        ySum += yRaw;

        vTaskDelay(1);
    }

    portENTER_CRITICAL(&mux);

    xCal.center = xSum / samples;
    yCal.center = ySum / samples;

    portEXIT_CRITICAL(&mux);

    return ESP_OK;
}

void Joystick::setCalibration(AxisCalibration x,
                              AxisCalibration y)
{
    portENTER_CRITICAL(&mux);

    xCal = x;
    yCal = y;

    portEXIT_CRITICAL(&mux);
}


float Joystick::normalize(
    int raw, const AxisCalibration& cal)
{
    if (cal.min >= cal.center ||
        cal.center >= cal.max)
        return 0.0f;

    float value;

    // Normalize independently on each side
    if (raw >= cal.center) {

        value = float(raw - cal.center) /
                float(cal.max - cal.center);

    } else {

        value = float(raw - cal.center) /
                float(cal.center - cal.min);
    }

    // Saturation
    value = std::clamp(value, -1.0f, 1.0f);

    // Deadzone
    if (std::abs(value) <= deadzone)
        return 0.0f;

    // Rescale outside deadzone
    value = std::copysign(
        (std::abs(value) - deadzone) /
        (1.0f - deadzone),
        value
    );

    if (cal.invert)
        value = -value;

    return value;
}


void Joystick::update()
{
    int xRaw;
    int yRaw;

    esp_err_t xErr = adc_oneshot_read(
        adc, xChannel, &xRaw);

    esp_err_t yErr = adc_oneshot_read(
        adc, yChannel, &yRaw);

    AxisCalibration xCalibration;
    AxisCalibration yCalibration;

    portENTER_CRITICAL(&mux);

    xCalibration = xCal;
    yCalibration = yCal;

    portEXIT_CRITICAL(&mux);

    bool valid = xErr == ESP_OK &&
                 yErr == ESP_OK &&
                 xCalibration.min < xCalibration.center &&
                 xCalibration.center < xCalibration.max &&
                 yCalibration.min < yCalibration.center &&
                 yCalibration.center < yCalibration.max;

    float x = 0.0f;
    float y = 0.0f;

    if (valid) {
        x = normalize(xRaw, xCalibration);
        y = normalize(yRaw, yCalibration);
    }

    portENTER_CRITICAL(&mux);

    data.x = x;
    data.y = -y;
    data.valid = valid;

    portEXIT_CRITICAL(&mux);
}


void Joystick::buttonISR(void* arg)
{
    Joystick* joystick =
        static_cast<Joystick*>(arg);

    BaseType_t taskWoken = pdFALSE;

    vTaskNotifyGiveFromISR(
        joystick->taskHandle,
        &taskWoken
    );

    if (taskWoken == pdTRUE)
        portYIELD_FROM_ISR();
}


void Joystick::taskEntry(void* arg)
{
    Joystick* joystick =
        static_cast<Joystick*>(arg);

    joystick->samplingLoop();
}

void Joystick::samplingLoop()
{
    constexpr int64_t samplePeriod = 10000;
    constexpr int64_t debounceTime = 20000;

    int64_t nextSample = esp_timer_get_time();

    bool stableButton = false;
    bool lastButton = false;
    bool debouncePending = true;

    int64_t lastChange = esp_timer_get_time();

    while (true) {

        int64_t now = esp_timer_get_time();

        // Sample analog axes at approximately 100 Hz
        if (now >= nextSample) {

            update();

            nextSample += samplePeriod;

            if (nextSample <= now)
                nextSample = now + samplePeriod;
        }

        // Handle pending button changes
        if (debouncePending) {

            bool button = gpio_get_level(swPin) == 0;

            if (button != lastButton) {

                lastButton = button;
                lastChange = now;

            } else if (now - lastChange >= debounceTime) {

                if (button != stableButton) {

                    stableButton = button;

                    portENTER_CRITICAL(&mux);

                    data.pressed = stableButton;

                    if (stableButton)
                        pressEvent = true;

                    portEXIT_CRITICAL(&mux);
                }

                debouncePending = false;
            }
        }

        // Block until an interrupt or the next sample
        int64_t remaining =
            nextSample - esp_timer_get_time();

        int waitMs = remaining > 0
                   ? (remaining + 999) / 1000
                   : 0;

        TickType_t waitTicks = std::max<TickType_t>(
            1, pdMS_TO_TICKS(waitMs));

        uint32_t notifications =
            ulTaskNotifyTake(pdTRUE, waitTicks);

        if (notifications > 0) {

            debouncePending = true;
            lastChange = esp_timer_get_time();
        }
    }
}


JoystickData Joystick::getData()
{
    portENTER_CRITICAL(&mux);

    JoystickData result = data;

    portEXIT_CRITICAL(&mux);

    return result;
}

bool Joystick::wasPressed()
{
    portENTER_CRITICAL(&mux);

    bool result = pressEvent;
    pressEvent = false;

    portEXIT_CRITICAL(&mux);

    return result;
}
