# pragma once

#include "driver/i2c_master.h"
#include "driver/gpio.h"

void init_I2C(i2c_master_bus_handle_t &i2c_bus, gpio_num_t I2C_SDA, gpio_num_t I2C_SCL);

