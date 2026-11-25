#include "ESPNowCommon.h"

esp_err_t ESPNowCommon::initialize(uint8_t channel)
{
    static bool initialized = false;

    if (initialized) {
        return ESP_OK;
    }

    esp_err_t err;

    // Initialize NVS
    err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {

        err = nvs_flash_erase();
        if (err != ESP_OK) return err;

        err = nvs_flash_init();
    }

    if (err != ESP_OK) return err;

    // Initialize network interface
    err = esp_netif_init();

    if (err != ESP_OK &&
        err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    // Initialize event loop
    err = esp_event_loop_create_default();

    if (err != ESP_OK &&
        err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    // Initialize Wi-Fi
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

    err = esp_wifi_init(&cfg);

    if (err != ESP_OK &&
        err != ESP_ERR_WIFI_INIT_STATE) {
        return err;
    }

    // Set station mode
    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) return err;

    // Start Wi-Fi
    err = esp_wifi_start();

    if (err != ESP_OK &&
        err != ESP_ERR_WIFI_NOT_STOPPED) {
        return err;
    }

    // Set Wi-Fi channel
    err = esp_wifi_set_channel(
        channel,
        WIFI_SECOND_CHAN_NONE
    );

    if (err != ESP_OK) return err;

    // Initialize ESP-NOW
    err = esp_now_init();

    if (err != ESP_OK &&
        err != ESP_ERR_ESPNOW_EXIST) {
        return err;
    }

    initialized = true;

    return ESP_OK;
}


esp_err_t ESPNowCommon::addPeer(
    const uint8_t* macAddress,
    uint8_t channel
)
{
    if (macAddress == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    // Don't add an existing peer twice
    if (esp_now_is_peer_exist(macAddress)) {
        return ESP_OK;
    }

    esp_now_peer_info_t peer = {};

    memcpy(
        peer.peer_addr,
        macAddress,
        ESP_NOW_ETH_ALEN
    );

    peer.channel = channel;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;

    return esp_now_add_peer(&peer);
}
