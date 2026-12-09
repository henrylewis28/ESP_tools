#pragma once

#include <cstdint>
#include <cstddef>

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

struct BarometerData {
    float pressure = 0.0f;       // Pa
    float temperature = 0.0f;    // Celsius
    float altitude = 0.0f;       // m, relative to calibration

    int64_t timestamp_us = 0;
    uint32_t sequence = 0;

    bool valid = false;
    bool altitude_valid = false;
};

class BMP280 {
public:

    explicit BMP280(
        i2c_master_bus_handle_t bus_handle,
        uint8_t address = 0x76
    );

    ~BMP280();

    BMP280(const BMP280&) = delete;
    BMP280& operator=(const BMP280&) = delete;

    bool begin();
    void stop();

    bool getData(BarometerData& data);
    bool isNewDataAvailable();

    bool Calibrate(uint16_t samples = 50);

private:

    // I2C handles
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t device = nullptr;

    const uint8_t ADDRESS;

    static constexpr uint32_t I2C_FREQ = 400000;
    static constexpr uint32_t SAMPLE_PERIOD_MS = 40;

    // BMP280 registers
    static constexpr uint8_t REG_ID = 0xD0;
    static constexpr uint8_t REG_RESET = 0xE0;
    static constexpr uint8_t REG_STATUS = 0xF3;
    static constexpr uint8_t REG_CTRL = 0xF4;
    static constexpr uint8_t REG_CONFIG = 0xF5;
    static constexpr uint8_t REG_DATA = 0xF7;
    static constexpr uint8_t REG_CALIB = 0x88;

    static constexpr uint8_t CHIP_ID = 0x58;

    // Factory calibration coefficients
    struct CalibrationData {
        uint16_t T1;
        int16_t T2, T3;

        uint16_t P1;
        int16_t P2, P3, P4, P5;
        int16_t P6, P7, P8, P9;
    };

    CalibrationData calibration = {};

    // Reference conditions for altitude
    float reference_pressure = 0.0f;
    float reference_temperature = 288.15f;

    // Latest sensor reading
    BarometerData latest_data = {};
    uint32_t last_read_sequence = 0;

    // Acquisition task
    TaskHandle_t task_handle = nullptr;

    bool running = false;

    portMUX_TYPE data_lock =
        portMUX_INITIALIZER_UNLOCKED;

    static void acquisitionTask(void* arg);

    bool readSensorData(BarometerData& data);
    bool readCalibration();

    bool writeRegister(uint8_t reg, uint8_t value);

    bool readRegisters(
        uint8_t reg,
        uint8_t* buffer,
        size_t length
    );

    double compensateTemperature(
        int32_t raw_temperature,
        double& t_fine
    );

    double compensatePressure(
        int32_t raw_pressure,
        double t_fine
    );

    float calculateAltitude(
        float pressure,
        float p0,
        float T0
    );
};