#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "credentials.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool connected;
    char ssid[CRED_SSID_LEN];
    int8_t rssi;
    char ip_str[16];
    uint32_t connect_gen; /* increments on each new IP assignment */
} wifi_multi_status_t;

typedef void (*wifi_multi_event_cb_t)(const wifi_multi_status_t *status, void *user_ctx);

/**
 * @brief Initialize Wi-Fi station and start background multi-SSID scan/failover loop.
 */
esp_err_t wifi_multi_start(const app_credentials_t *creds,
                           wifi_multi_event_cb_t cb,
                           void *user_ctx);

/**
 * @brief Thread-safe snapshot of current Wi-Fi status (updates RSSI live when connected).
 */
void wifi_multi_get_status(wifi_multi_status_t *out);

/**
 * @brief Block until Wi-Fi gets an IPv4 address (or timeout_ms expires).
 */
bool wifi_multi_wait_connected(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
