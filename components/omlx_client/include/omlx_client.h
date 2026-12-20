#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "credentials.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OMLX_UI_SETUP_NEEDED = 0,  /* No credentials.json flashed yet */
    OMLX_UI_BOOT_WIFI,         /* Scanning / connecting Wi-Fi */
    OMLX_UI_BOOT_TAILSCALE,    /* Joining Tailscale Cloud */
    OMLX_UI_CONNECTING,        /* Waiting for first oMLX response */
    OMLX_UI_IDLE,              /* Server ready, showing average speeds */
    OMLX_UI_PREFILLING,        /* Prompt prefill phase active */
    OMLX_UI_GENERATING,        /* Token decode phase active */
    OMLX_UI_RECONNECTING,      /* Server unreachable / sleeping / retrying */
    OMLX_UI_AUTH_ERROR,        /* HTTP 401/403 — invalid oMLX API key */
    OMLX_UI_TS_AUTH_ERROR,     /* Tailscale auth key rejected / expired */
} omlx_ui_state_t;

typedef struct {
    omlx_ui_state_t state;

    /* Live telemetry */
    float live_decode_tps;
    float live_prefill_tps;
    uint32_t prefill_processed;
    uint32_t prefill_total;
    float prefill_eta_s;
    uint16_t active_gen_slots;
    uint16_t queue_depth;

    /* Aggregate stats */
    float session_avg_decode_tps;
    float session_avg_prefill_tps;
    float alltime_avg_decode_tps;
    float session_peak_decode_tps;
    float cache_hit_pct;
    uint64_t session_total_tokens;
    uint32_t session_requests;
    uint64_t uptime_seconds;

    /* Active loaded model */
    char model_name[64];
    float model_mem_gb;
    float total_mem_gb;

    /* Connection status (mirrored for Details page & header pill) */
    bool wifi_connected;
    char wifi_ssid[33];
    int8_t wifi_rssi;
    bool ts_connected;
    bool ts_direct;
    char ts_vpn_ip[16];
    char omlx_host[64];
    uint16_t omlx_port;

    /* Scale preference */
    bool use_ookla_scale;
} omlx_snapshot_t;

/**
 * @brief Initialize shared snapshot mutex and start Core 0 polling task.
 */
esp_err_t omlx_client_start(const app_credentials_t *creds);

/**
 * @brief Update only the pre-credential setup state (when credentials.json is missing).
 */
void omlx_client_init_setup_mode(void);

/**
 * @brief Thread-safe copy of the latest dashboard snapshot for Core 1 LVGL.
 */
void omlx_client_get_snapshot(omlx_snapshot_t *out);

/**
 * @brief Pure helper exposed for host/unit testing: parse /admin/api/activity JSON.
 */
bool omlx_parse_activity_json(const char *json_str, omlx_snapshot_t *snap, bool *is_gen, bool *is_prefill);

/**
 * @brief Pure helper exposed for host/unit testing: parse /admin/api/stats JSON.
 */
bool omlx_parse_stats_json(const char *json_str, bool is_alltime, omlx_snapshot_t *snap);

#ifdef __cplusplus
}
#endif
