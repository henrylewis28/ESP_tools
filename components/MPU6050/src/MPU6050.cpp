
#include "MPU6050.h"

#include <cmath>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_check.h"

#include "driver/gpio.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "MPU6050";

void MPU6050::init(i2c_master_bus_handle_t bus_handle,gpio_num_t interrupt_pin, bool invert){
    bus = bus_handle;
    device = nullprt;
    int_pin = interrupt_pin;
    if (invert){
        inversion = -1.0f;
    } else{
        inversion = 1.0f;
    }
}

MPU6050::~MPU6050()
{
    stop();
}

esp_err_t MPU6050::writeRegister(
    uint8_t reg,
    uint8_t value
)
{
    uint8_t data[2] = {reg, value};

    return i2c_master_transmit(
        device,
        data,
        sizeof(data),
        100
    );
}

esp_err_t MPU6050::readRegister(
    uint8_t reg,
    uint8_t& value
)
{
    return i2c_master_transmit_receive(
        device,
        &reg,
        1,
        &value,
        1,
        100
    );
}

esp_err_t MPU6050::configureSensor()
{
    esp_err_t err;

    // Wake sensor and select PLL with X gyro reference
    err = writeRegister(REG_PWR_MGMT_1, 0x01);
    if (err != ESP_OK) return err;

    vTaskDelay(pdMS_TO_TICKS(100));

    // Sample rate = 1000 / (1 + 1) = 500 Hz
    err = writeRegister(REG_SMPLRT_DIV, 1);
    if (err != ESP_OK) return err;

    // Digital low-pass filter configuration
    err = writeRegister(REG_CONFIG, 0x03);
    if (err != ESP_OK) return err;

    // Gyroscope: +/- 250 degrees/s
    err = writeRegister(REG_GYRO_CONFIG, 0x00);
    if (err != ESP_OK) return err;

    // Accelerometer: +/- 2g
    err = writeRegister(REG_ACCEL_CONFIG, 0x00);
    if (err != ESP_OK) return err;

    // Enable data-ready interrupt
    err = writeRegister(REG_INT_ENABLE, 0x01);
    if (err != ESP_OK) return err;

    return ESP_OK;
}


esp_err_t MPU6050::readSensorData()
{
    uint8_t reg = REG_ACCEL_XOUT_H;
    uint8_t buffer[14];

    esp_err_t err = i2c_master_transmit_receive(
        device,
        &reg,
        1,
        buffer,
        sizeof(buffer),
        20
    );

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "I2C read failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    // Convert big-endian bytes into signed 16-bit values
    auto toInt16 = [](uint8_t high, uint8_t low) -> int16_t
    {
        return static_cast<int16_t>(
            (static_cast<uint16_t>(high) << 8) | low
        );
    };

    int16_t raw_ax = toInt16(buffer[0], buffer[1]);
    int16_t raw_ay = toInt16(buffer[2], buffer[3]);
    int16_t raw_az = toInt16(buffer[4], buffer[5]);

    int16_t raw_wx = toInt16(buffer[8], buffer[9]);
    int16_t raw_wy = toInt16(buffer[10], buffer[11]);
    int16_t raw_wz = toInt16(buffer[12], buffer[13]);

    constexpr float ACCEL_SCALE = 16384.0f;
    constexpr float GYRO_SCALE = 131.0f;

    constexpr float GRAVITY = 9.80665f;
    constexpr float DEG_TO_RAD = 0.01745329252f;

    IMUData new_data;

    // Accelerometer: raw -> g -> m/s^2
    new_data.ax = -(raw_ay / ACCEL_SCALE) * GRAVITY;
    new_data.ay = -(raw_ax / ACCEL_SCALE) * GRAVITY * inversion;
    new_data.az = (raw_az / ACCEL_SCALE) * GRAVITY * inversion;

    // Gyroscope: raw -> degrees/s -> radians/s
    new_data.wx = (raw_wy / GYRO_SCALE) * DEG_TO_RAD;
    new_data.wy = (raw_wx / GYRO_SCALE) * DEG_TO_RAD * inversion;
    new_data.wz = -(raw_wz / GYRO_SCALE) * DEG_TO_RAD * inversion;

    new_data.timestamp_us = esp_timer_get_time();
    new_data.valid = true;

    // calibration
    new_data.ax -= offset_ax;
    new_data.ay -= offset_ay;
    new_data.az -= offset_az;

    new_data.wx -= offset_wx;
    new_data.wy -= offset_wy;
    new_data.wz -= offset_wz;

    // Atomically update the latest measurement
    portENTER_CRITICAL(&data_mux);

    new_data.sequence = latest_data.sequence + 1;

    latest_data = new_data;

    portEXIT_CRITICAL(&data_mux);

    return ESP_OK;
}


void IRAM_ATTR MPU6050::interruptHandler(void* arg)
{
    MPU6050* imu = static_cast<MPU6050*>(arg);

    BaseType_t higher_priority_task_woken = pdFALSE;

    if (imu->task_handle != nullptr)
    {
        vTaskNotifyGiveFromISR(
            imu->task_handle,
            &higher_priority_task_woken
        );
    }

    if (higher_priority_task_woken)
    {
        portYIELD_FROM_ISR();
    }
}

void MPU6050::acquisitionTask(void* arg)
{
    MPU6050* imu = static_cast<MPU6050*>(arg);

    while (imu->running)
    {
        // Wait until the sensor signals new data
        ulTaskNotifyTake(
            pdTRUE,
            portMAX_DELAY
        );

        if (!imu->running)
            break;

        imu->readSensorData();
    }

    vTaskDelete(nullptr);
}


esp_err_t MPU6050::begin()
{
    if (running || task_handle != nullptr)
        return ESP_ERR_INVALID_STATE;

    // Register MPU-6050 as an I2C device

    esp_err_t probe68 = i2c_master_probe(bus, 0x68, 100);
    esp_err_t probe69 = i2c_master_probe(bus, 0x69, 100);

    ESP_LOGI(TAG, "Probe 0x68: %s",
            esp_err_to_name(probe68));

    ESP_LOGI(TAG, "Probe 0x69: %s",
            esp_err_to_name(probe69));

    if (probe68 != ESP_OK && probe69 != ESP_OK)
    {
        ESP_LOGE(TAG, "No IMU detected");
        return ESP_ERR_NOT_FOUND;
    }

    i2c_device_config_t dev_config = {};

    dev_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_config.device_address =
        (probe68 == ESP_OK) ? 0x68 : 0x69;

    dev_config.scl_speed_hz = 400000;

    esp_err_t err = i2c_master_bus_add_device(
        bus,
        &dev_config,
        &device
    );

    ESP_LOGI(TAG, "Add device status: %s",
            esp_err_to_name(err));

    if (err != ESP_OK)
        return err;

    
    // Verify device identity
    uint8_t who_am_i = 0xFF;

    err = readRegister(REG_WHO_AM_I, who_am_i);

    ESP_LOGI(TAG, "I2C return status: %s",
            esp_err_to_name(err));

    ESP_LOGI(TAG, "WHO_AM_I buffer: 0x%02X",
            who_am_i);

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "I2C transaction failed");
        return err;
    }

    if (who_am_i == 0x68)
    {
        ESP_LOGI(TAG, "Standard MPU6050 identity detected");
    }
    else if (who_am_i == 0x75)
    {
        ESP_LOGW(TAG,
            "Nonstandard MPU6050 identity detected. "
            "Possible compatible clone.");
    }
    else
    {
        ESP_LOGE(TAG,
            "Unexpected device identity: 0x%02X",
            who_am_i);

        return ESP_ERR_INVALID_RESPONSE;
    }

    ESP_LOGI(TAG, "MPU6050 detected");

    // Configure GPIO interrupt pin
    gpio_config_t io_conf = {};

    io_conf.pin_bit_mask = (1ULL << int_pin);
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_POSEDGE;

    err = gpio_config(&io_conf);

    if (err != ESP_OK)
        return err;

    // Install GPIO ISR service
    err = gpio_install_isr_service(0);

    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        return err;

    // Configure MPU registers
    err = configureSensor();

    if (err != ESP_OK)
        return err;

    running = true;

    // Create dedicated acquisition task
    BaseType_t task_result = xTaskCreatePinnedToCore(
        acquisitionTask,
        "IMU_Task",
        4096,
        this,
        10,
        &task_handle,
        1
    );

    if (task_result != pdPASS)
    {
        running = false;
        task_handle = nullptr;
        return ESP_ERR_NO_MEM;
    }

    // Register interrupt handler
    err = gpio_isr_handler_add(
        int_pin,
        interruptHandler,
        this
    );

    if (err != ESP_OK)
    {
        stop();
        return err;
    }

    ESP_LOGI(TAG, "IMU acquisition started");

    return ESP_OK;
}

bool MPU6050::getData(IMUData& data)
{
    portENTER_CRITICAL(&data_mux);

    data = latest_data;

    if (data.valid)
        last_read_sequence = data.sequence;

    portEXIT_CRITICAL(&data_mux);

    return data.valid;
}

bool MPU6050::isNewDataAvailable() const
{
    portENTER_CRITICAL(&data_mux);

    bool result =
        latest_data.valid &&
        latest_data.sequence != last_read_sequence;

    portEXIT_CRITICAL(&data_mux);

    return result;
}

void MPU6050::stop()
{
    running = false;

    if (int_pin >= 0)
    {
        gpio_isr_handler_remove(int_pin);
        gpio_intr_disable(int_pin);
    }

    if (task_handle != nullptr)
    {
        TaskHandle_t task = task_handle;
        task_handle = nullptr;

        xTaskNotifyGive(task);
        vTaskDelete(task);
    }

    if (device != nullptr)
    {
        i2c_master_bus_rm_device(device);
        device = nullptr;
    }
}

void MPU6050::Calibrate(){
    float wx = 0.0;
    float wy = 0.0;
    float wz = 0.0;
    float ax = 0.0;
    float ay = 0.0;
    float az = 0.0;
    IMUData data;
    for (int i = 0; i < 1000; i++){
        getData(data);
        wx += data.wx;
        wy += data.wy;
        wz += data.wz;
        ax += data.ax;
        ay += data.ay;
        az += (data.az - 9.80665);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    offset_wx = wx/1000.0;
    offset_wy = wy/1000.0;
    offset_wz = wz/1000.0;
    offset_ax = ax/1000.0;
    offset_ay = ay/1000.0;
    offset._az = az/1000.0;
    ESP_LOGI(TAG, "Calibration Results: wx: %3.3f, wy: %3.3f, wz: %3.3f, ax: %3.3f, ay: %3.3f, az: %3.3f",offset_wx,offset_wy,offset_wz,offset_ax,offset_ay,offset_az);
}
