#pragma once

#include <cstdint>
#include <cstring>

#include "esp_err.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs_flash.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

constexpr size_t ESPNOW_MAX_PACKET_SIZE = 250;

class ESPNowCommon {

public:

    static esp_err_t initialize(uint8_t channel = 1);

    static esp_err_t addPeer(
        const uint8_t* macAddress,
        uint8_t channel = 1
    );

};
