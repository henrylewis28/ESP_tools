#pragma once

#include <cstdint>
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"

struct IMUData{
    float ax = 0.0f;
    float ay = 0.0f;
    float az = 0.0f;

    float wx = 0.0f;
    float wy = 0.0f;
    float wz = 0.0f;

    int64_t timestamp_us = 0;
    uint32_t sequence = 0;
    bool valid = false;
};


class MPU6050{
    public:
        MPU6050() = default;
        void init(i2c_master_bus_handle_t bus, gpio_num_t interrupt_pin, bool invert);
        ~MPU6050();
        esp_err_t begin();
        bool getData(IMUData& data);
        bool isNewDataAvailable() const;
        void stop();
        void Calibrate();

    private:
        static constexpr uint8_t ADDRESS = 0x68;

        static constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
        static constexpr uint8_t REG_SMPLRT_DIV = 0x19;
        static constexpr uint8_t REG_CONFIG = 0x1A;
        static constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
        static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
        static constexpr uint8_t REG_INT_ENABLE = 0x38;
        static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
        static constexpr uint8_t REG_WHO_AM_I = 0x75;

        i2c_master_bus_handle_t bus = nullptr;
        i2c_master_dev_handle_t device = nullptr;

        gpio_num_t int_pin;

        TaskHandle_t task_handle = nullptr;

        IMUData latest_data;

        mutable portMUX_TYPE data_mux = portMUX_INITIALIZER_UNLOCKED;

        uint32_t last_read_sequence = 0;

        volatile bool running = false;

        // Register operations
        esp_err_t writeRegister(uint8_t reg, uint8_t value);
        esp_err_t readRegister(uint8_t reg, uint8_t& value);

        // Hardware configuration
        esp_err_t configureSensor();

        // Read and convert sensor measurements
        esp_err_t readSensorData();

        // FreeRTOS task
        static void acquisitionTask(void* arg);

        // GPIO interrupt handler
        static void IRAM_ATTR interruptHandler(void* arg);

        // inversion
        float inversion;

        // calibration
        float offset_wx = 0.0f;
        float offset_wy = 0.0f;
        float offset_wz = 0.0f;
        float offset_ax = 0.0f;
        float offset_ay = 0.0f;
        float offset_az = 0.0f;
};