#pragma once

template <typename Packet>
ESPNowSender<Packet>::ESPNowSender(
    const uint8_t* macAddress,
    uint8_t channel
) :
    channel(channel)
{
    if (macAddress != nullptr) {

        memcpy(
            receiverMAC,
            macAddress,
            ESP_NOW_ETH_ALEN
        );

    } else {

        memset(
            receiverMAC,
            0,
            ESP_NOW_ETH_ALEN
        );
    }
}


template <typename Packet>
esp_err_t ESPNowSender<Packet>::begin()
{
    // Validate MAC address
    bool validMAC = false;

    for (int i = 0; i < ESP_NOW_ETH_ALEN; i++) {
        if (receiverMAC[i] != 0) {
            validMAC = true;
            break;
        }
    }

    if (!validMAC) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = ESPNowCommon::initialize(channel);

    if (err != ESP_OK) return err;

    err = ESPNowCommon::addPeer(
        receiverMAC,
        channel
    );

    if (err != ESP_OK) return err;

    initialized = true;

    return ESP_OK;
}


template <typename Packet>
esp_err_t ESPNowSender<Packet>::send(
    const Packet& packet
)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    return esp_now_send(
        receiverMAC,
        reinterpret_cast<const uint8_t*>(&packet),
        sizeof(Packet)
    );
}
