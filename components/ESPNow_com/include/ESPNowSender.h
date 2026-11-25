
#pragma once

#include "ESPNowCommon.h"

#include <type_traits>

template <typename Packet>
class ESPNowSender {

    static_assert(
        std::is_trivially_copyable_v<Packet>,
        "Packet must be trivially copyable"
    );

    static_assert(
        sizeof(Packet) <= ESPNOW_MAX_PACKET_SIZE,
        "Packet exceeds ESP-NOW maximum packet size"
    );

private:

    uint8_t receiverMAC[ESP_NOW_ETH_ALEN];

    uint8_t channel;

    bool initialized = false;

public:

    ESPNowSender(
        const uint8_t* macAddress,
        uint8_t channel = 1
    );

    esp_err_t begin();

    esp_err_t send(const Packet& packet);
};

// Template implementation
#include "ESPNowSender.tpp"
