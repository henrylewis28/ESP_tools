#include "BMP280.h"

#include "esp_log.h"
#include "esp_timer.h"

#include <cmath>

static const char* TAG = "BMP280";

void BMP280::init(i2c_master_bus_handle_t bus_handle){
    bus = bus_handle;
}

BMP280::~BMP280() {
    stop();
}

bool BMP280::writeRegister(
    uint8_t reg,
    uint8_t value
) {
    if (device == nullptr)
        return false;

    uint8_t buffer[2] = {reg, value};

    return i2c_master_transmit(
        device,
        buffer,
        sizeof(buffer),
        20
    ) == ESP_OK;
}

bool BMP280::readRegisters(
    uint8_t reg,
    uint8_t* buffer,
    size_t length
) {
    if (device == nullptr)
        return false;

    return i2c_master_transmit_receive(
        device,
        &reg,
        1,
        buffer,
        length,
        20
    ) == ESP_OK;
}

bool BMP280::begin() {

    if (device != nullptr || bus == nullptr)
        return false;

    // Check that the sensor is present
    esp_err_t err = i2c_master_probe(
        bus,
        ADDRESS,
        20
    );

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Sensor not detected at 0x%02X",
                 ADDRESS);
        return false;
    }

    // Register device on existing I2C bus
    i2c_device_config_t config = {};

    config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    config.device_address = ADDRESS;
    config.scl_speed_hz = I2C_FREQ;

    err = i2c_master_bus_add_device(
        bus,
        &config,
        &device
    );

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add I2C device");
        return false;
    }

    // Cleanup if initialization fails
    auto fail = [this]() {
        stop();
        return false;
    };

    // Verify chip ID
    uint8_t id = 0;

    if (!readRegisters(REG_ID, &id, 1))
        return fail();

    if (id != CHIP_ID) {
        ESP_LOGE(TAG, "Unexpected chip ID: 0x%02X", id);
        return fail();
    }

    // Soft reset
    if (!writeRegister(REG_RESET, 0xB6))
        return fail();

    vTaskDelay(pdMS_TO_TICKS(20) + 1);

    // Wait for factory coefficients to be loaded
    uint8_t status = 0;
    bool ready = false;

    for (int i = 0; i < 20; i++) {

        if (!readRegisters(REG_STATUS, &status, 1))
            return fail();

        if (!(status & 0x01)) {
            ready = true;
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(10) + 1);
    }

    if (!ready)
        return fail();

    if (!readCalibration())
        return fail();

    // Standby = 0.5 ms, IIR filter disabled
    if (!writeRegister(REG_CONFIG, 0x00))
        return fail();

    // Temperature x2
    // Pressure x8
    // Normal mode
    uint8_t ctrl =
        (0x02 << 5) |
        (0x04 << 2) |
        0x03;

    if (!writeRegister(REG_CTRL, ctrl))
        return fail();

    // Allow first measurement to complete
    vTaskDelay(pdMS_TO_TICKS(50) + 1);

    portENTER_CRITICAL(&data_lock);

    latest_data = {};
    last_read_sequence = 0;
    reference_pressure = 0.0f;
    running = true;

    portEXIT_CRITICAL(&data_lock);

    // Start acquisition task
    BaseType_t result = xTaskCreate(
        acquisitionTask,
        "BMP280_Task",
        4096,
        this,
        4,
        &task_handle
    );

    if (result != pdPASS) {

        portENTER_CRITICAL(&data_lock);
        task_handle = nullptr;
        running = false;
        portEXIT_CRITICAL(&data_lock);

        return fail();
    }

    ESP_LOGI(TAG, "BMP280 initialization complete");

    return true;
}

bool BMP280::readCalibration() {

    uint8_t buffer[24];

    if (!readRegisters(REG_CALIB, buffer, 24))
        return false;

    // Convert little-endian bytes
    auto readU16 = [&](int i) -> uint16_t {
        return static_cast<uint16_t>(
            buffer[i] |
            (buffer[i + 1] << 8)
        );
    };

    auto readS16 = [&](int i) -> int16_t {
        return static_cast<int16_t>(readU16(i));
    };

    calibration.T1 = readU16(0);
    calibration.T2 = readS16(2);
    calibration.T3 = readS16(4);

    calibration.P1 = readU16(6);
    calibration.P2 = readS16(8);
    calibration.P3 = readS16(10);
    calibration.P4 = readS16(12);
    calibration.P5 = readS16(14);
    calibration.P6 = readS16(16);
    calibration.P7 = readS16(18);
    calibration.P8 = readS16(20);
    calibration.P9 = readS16(22);

    if (calibration.P1 == 0)
        return false;

    return true;
}

double BMP280::compensateTemperature(
    int32_t raw_temperature,
    double& t_fine
) {
    double d1 =
        raw_temperature / 16384.0
        - calibration.T1 / 1024.0;

    double d2 =
        raw_temperature / 131072.0
        - calibration.T1 / 8192.0;

    t_fine =
        d1 * calibration.T2
        + d2 * d2 * calibration.T3;

    return t_fine / 5120.0;
}

double BMP280::compensatePressure(
    int32_t raw_pressure,
    double t_fine
) {
    double a = t_fine / 2.0 - 64000.0;

    double b =
        a * a * calibration.P6 / 32768.0
        + 2.0 * a * calibration.P5;

    b = b / 4.0 + 65536.0 * calibration.P4;

    double c =
        calibration.P3 * a * a / 524288.0
        + calibration.P2 * a;

    c /= 524288.0;

    double denominator =
        calibration.P1 * (1.0 + c / 32768.0);

    if (std::abs(denominator) < 1e-12)
        return NAN;

    double p = 1048576.0 - raw_pressure;

    p = (p - b / 4096.0)
        * 6250.0 / denominator;

    double correction =
        calibration.P9 * p * p / 2147483648.0
        + calibration.P8 * p / 32768.0
        + calibration.P7;

    return p + correction / 16.0;
}

bool BMP280::readSensorData(BarometerData& data) {

    uint8_t buffer[6];

    if (!readRegisters(REG_DATA, buffer, 6))
        return false;

    int32_t raw_pressure =
        (static_cast<int32_t>(buffer[0]) << 12) |
        (static_cast<int32_t>(buffer[1]) << 4) |
        (buffer[2] >> 4);

    int32_t raw_temperature =
        (static_cast<int32_t>(buffer[3]) << 12) |
        (static_cast<int32_t>(buffer[4]) << 4) |
        (buffer[5] >> 4);

    // Check for unavailable measurements
    if (raw_pressure == 0x80000 ||
        raw_temperature == 0x80000)
        return false;

    double t_fine = 0.0;

    data.temperature = static_cast<float>(
        compensateTemperature(raw_temperature, t_fine)
    );

    data.pressure = static_cast<float>(
        compensatePressure(raw_pressure, t_fine)
    );

    if (!std::isfinite(data.pressure) ||
        !std::isfinite(data.temperature) ||
        data.pressure < 30000.0f ||
        data.pressure > 110000.0f)
        return false;

    data.timestamp_us = esp_timer_get_time();
    data.valid = true;

    return true;
}

void BMP280::acquisitionTask(void* arg) {

    BMP280* sensor = static_cast<BMP280*>(arg);

    TickType_t last_wake = xTaskGetTickCount();

    const TickType_t period =
        pdMS_TO_TICKS(SAMPLE_PERIOD_MS);

    while (true) {

        // Check whether task should continue
        portENTER_CRITICAL(&sensor->data_lock);

        bool active = sensor->running;

        portEXIT_CRITICAL(&sensor->data_lock);

        if (!active)
            break;

        BarometerData data = {};

        if (sensor->readSensorData(data)) {

            float p0, T0;

            // Copy reference conditions
            portENTER_CRITICAL(&sensor->data_lock);

            p0 = sensor->reference_pressure;
            T0 = sensor->reference_temperature;

            portEXIT_CRITICAL(&sensor->data_lock);

            // Calculate relative altitude
            if (p0 > 0.0f) {

                data.altitude =
                    sensor->calculateAltitude(
                        data.pressure,
                        p0,
                        T0
                    );

                data.altitude_valid =
                    std::isfinite(data.altitude);
            }

            // Publish latest measurement
            portENTER_CRITICAL(&sensor->data_lock);

            // Prevent publishing an altitude calculated
            // using outdated calibration conditions
            if (p0 != sensor->reference_pressure ||
                T0 != sensor->reference_temperature)
                data.altitude_valid = false;

            data.sequence =
                sensor->latest_data.sequence + 1;

            sensor->latest_data = data;

            portEXIT_CRITICAL(&sensor->data_lock);
        }
        else {

            portENTER_CRITICAL(&sensor->data_lock);

            sensor->latest_data.valid = false;
            sensor->latest_data.altitude_valid = false;

            portEXIT_CRITICAL(&sensor->data_lock);
        }

        vTaskDelayUntil(&last_wake, period);
    }

    portENTER_CRITICAL(&sensor->data_lock);

    sensor->task_handle = nullptr;

    portEXIT_CRITICAL(&sensor->data_lock);

    vTaskDelete(nullptr);
}

bool BMP280::getData(BarometerData& data) {
    if (!isNewDataAvailable()){
        return false;
    }

    portENTER_CRITICAL(&data_lock);

    data = latest_data;

    last_read_sequence = data.sequence;

    portEXIT_CRITICAL(&data_lock);
    return true;
}

bool BMP280::isNewDataAvailable() {

    portENTER_CRITICAL(&data_lock);

    bool available =
        latest_data.valid &&
        latest_data.sequence != last_read_sequence;

    portEXIT_CRITICAL(&data_lock);

    return available;
}

void BMP280::stop() {

    portENTER_CRITICAL(&data_lock);

    running = false;

    portEXIT_CRITICAL(&data_lock);

    // Wait for acquisition task to exit
    while (true) {

        portENTER_CRITICAL(&data_lock);

        bool stopped = (task_handle == nullptr);

        portEXIT_CRITICAL(&data_lock);

        if (stopped)
            break;

        vTaskDelay(1);
    }

    // Remove only this sensor from the I2C bus
    if (device != nullptr) {

        writeRegister(REG_CTRL, 0x00);

        i2c_master_bus_rm_device(device);

        device = nullptr;
    }

    portENTER_CRITICAL(&data_lock);

    latest_data.valid = false;
    latest_data.altitude_valid = false;

    portEXIT_CRITICAL(&data_lock);
}

float BMP280::calculateAltitude(
    float pressure,
    float p0,
    float T0
) {
    constexpr float R = 287.05f;
    constexpr float g = 9.80665f;

    if (pressure <= 0.0f ||
        p0 <= 0.0f ||
        T0 <= 0.0f)
        return NAN;

    return (R * T0 / g) *
           std::log(p0 / pressure);
}

bool BMP280::Calibrate(uint16_t samples) {

    if (samples == 0)
        return false;

    double pressure_sum = 0.0;
    double temperature_sum = 0.0;

    uint16_t count = 0;
    uint32_t last_sequence = 0;

    int64_t start = esp_timer_get_time();

    int64_t timeout_us =
        static_cast<int64_t>(samples) *
        SAMPLE_PERIOD_MS * 3000LL +
        1000000LL;

    ESP_LOGI(TAG, "Calibrating barometer...");

    while (count < samples) {

        if (esp_timer_get_time() - start >
            timeout_us) {

            ESP_LOGE(TAG, "Calibration timed out: %03d of %03d samples collected",count,samples);
            return false;
        }

        // Read latest data without consuming the
        // flight software's new-data flag
        portENTER_CRITICAL(&data_lock);

        BarometerData data = latest_data;

        portEXIT_CRITICAL(&data_lock);

        if (data.valid &&
            data.sequence != last_sequence) {

            pressure_sum += data.pressure;
            temperature_sum += data.temperature;

            last_sequence = data.sequence;

            count++;
        }

        vTaskDelay(pdMS_TO_TICKS(5) + 1);
    }

    float p0 = pressure_sum / samples;

    float T0 =
        temperature_sum / samples + 273.15f;

    portENTER_CRITICAL(&data_lock);

    reference_pressure = p0;
    reference_temperature = T0;

    latest_data.altitude_valid = false;

    portEXIT_CRITICAL(&data_lock);

    ESP_LOGI(TAG, "Reference pressure: %.2f Pa", p0);

    ESP_LOGI(TAG, "Reference temperature: %.2f C",
             T0 - 273.15f);

    ESP_LOGI(TAG, "Calibration complete");

    return true;
}