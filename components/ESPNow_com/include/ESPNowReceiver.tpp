#pragma once

template <typename Packet>
ESPNowReceiver<Packet>*
ESPNowReceiver<Packet>::instance = nullptr;


template <typename Packet>
ESPNowReceiver<Packet>::~ESPNowReceiver()
{
    // Only destroy resources if this is the active instance
    if (instance == this) {

        esp_now_unregister_recv_cb();

        instance = nullptr;
    }

    if (receiveQueue != nullptr) {

        vQueueDelete(receiveQueue);

        receiveQueue = nullptr;
    }
}


template <typename Packet>
esp_err_t ESPNowReceiver<Packet>::begin(uint8_t channel)
{
    if (instance != nullptr && instance != this) {
        return ESP_ERR_INVALID_STATE;
    }

    if (receiveQueue != nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = ESPNowCommon::initialize(channel);

    if (err != ESP_OK) return err;

    // Create receive queue
    receiveQueue = xQueueCreate(
        QUEUE_LENGTH,
        sizeof(Packet)
    );

    if (receiveQueue == nullptr) {
        return ESP_ERR_NO_MEM;
    }

    instance = this;

    // Register receive callback
    err = esp_now_register_recv_cb(receiveCallback);

    if (err != ESP_OK) {

        instance = nullptr;

        vQueueDelete(receiveQueue);
        receiveQueue = nullptr;

        return err;
    }

    return ESP_OK;
}


template <typename Packet>
void ESPNowReceiver<Packet>::receiveCallback(
    const esp_now_recv_info_t* info,
    const uint8_t* data,
    int len
)
{
    if (instance == nullptr ||
        instance->receiveQueue == nullptr ||
        info == nullptr ||
        data == nullptr) {
        return;
    }

    // Validate packet length
    if (len != sizeof(Packet)) {
        return;
    }

    Packet packet{};

    memcpy(
        &packet,
        data,
        sizeof(Packet)
    );

    // Nonblocking queue operation
    xQueueSend(
        instance->receiveQueue,
        &packet,
        0
    );
}


template <typename Packet>
bool ESPNowReceiver<Packet>::receive(
    Packet& packet,
    TickType_t timeout
)
{
    if (receiveQueue == nullptr) {
        return false;
    }

    return xQueueReceive(
        receiveQueue,
        &packet,
        timeout
    ) == pdTRUE;
}
