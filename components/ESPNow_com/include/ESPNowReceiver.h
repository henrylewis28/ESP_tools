#pragma once

#include "ESPNowCommon.h"

#include <type_traits>

template <typename Packet>
class ESPNowReceiver {

    static_assert(
        std::is_trivially_copyable_v<Packet>,
        "Packet must be trivially copyable"
    );

    static_assert(
        sizeof(Packet) <= ESPNOW_MAX_PACKET_SIZE,
        "Packet exceeds ESP-NOW maximum packet size"
    );

private:

    QueueHandle_t receiveQueue = nullptr;

    static constexpr uint8_t QUEUE_LENGTH = 5;

    static ESPNowReceiver<Packet>* instance;

    static void receiveCallback(
        const esp_now_recv_info_t* info,
        const uint8_t* data,
        int len
    );

public:

    ESPNowReceiver() = default;

    ~ESPNowReceiver();

    ESPNowReceiver(const ESPNowReceiver&) = delete;
    ESPNowReceiver& operator=(const ESPNowReceiver&) = delete;

    esp_err_t begin(uint8_t channel = 1);

    bool receive(
        Packet& packet,
        TickType_t timeout = 0
    );
};

#include "ESPNowReceiver.tpp"
