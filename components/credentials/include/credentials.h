#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CRED_MAX_WIFI      8
#define CRED_SSID_LEN      33
#define CRED_PSK_LEN       65
#define CRED_AUTH_KEY_LEN  128
#define CRED_HOST_LEN      96
#define CRED_API_KEY_LEN   160

typedef struct {
    char ssid[CRED_SSID_LEN];
    char psk[CRED_PSK_LEN];
} cred_wifi_entry_t;

typedef struct {
    cred_wifi_entry_t wifi[CRED_MAX_WIFI];
    int wifi_count;

    char ts_auth_key[CRED_AUTH_KEY_LEN];
    char ts_hostname[49];

    char omlx_host[CRED_HOST_LEN];
    uint16_t omlx_port;
    char omlx_api_key[CRED_API_KEY_LEN];
    bool omlx_use_tls;
    uint32_t poll_active_ms;
    uint32_t poll_idle_ms;
    bool use_ookla_scale; /* true = Ookla piecewise (default), false = linear_auto */
    float max_decode_tps;
    float max_prefill_tps;
} app_credentials_t;

/**
 * @brief Mount the LittleFS 'config' partition and parse /config/credentials.json.
 *
 * Returns ESP_ERR_NOT_FOUND if the partition has not been flashed yet so the UI
 * can show a friendly setup screen instead of crashing.
 */
esp_err_t credentials_load(app_credentials_t *out);

#ifdef __cplusplus
}
#endif
