#include "tailscale_link.h"

#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "ts_link";

static microlink_t *s_ml = NULL;
static SemaphoreHandle_t s_lock = NULL;
static microlink_state_t s_state = ML_STATE_IDLE;
static uint32_t s_vpn_ip = 0;
static char s_vpn_ip_str[16] = "";

static const char *state_str(microlink_state_t st) {
    switch (st) {
    case ML_STATE_IDLE:         return "IDLE";
    case ML_STATE_WIFI_WAIT:    return "WIFI_WAIT";
    case ML_STATE_CONNECTING:   return "CONNECTING";
    case ML_STATE_REGISTERING:  return "REGISTERING";
    case ML_STATE_CONNECTED:    return "CONNECTED";
    case ML_STATE_RECONNECTING: return "RECONNECTING";
    case ML_STATE_ERROR:        return "ERROR";
    case ML_STATE_AUTH_FAILED:  return "AUTH_FAILED";
    case ML_STATE_NEEDS_LOGIN:  return "NEEDS_LOGIN";
    default:                    return "UNKNOWN";
    }
}

static void on_state_change(microlink_t *ml, microlink_state_t st, void *user_data) {
    (void)user_data;
    ESP_LOGI(TAG, "Tailscale state -> %s", state_str(st));

    uint32_t ip = (st == ML_STATE_CONNECTED) ? microlink_get_vpn_ip(ml) : 0;
    char buf[16] = "";
    if (ip != 0) {
        microlink_ip_to_str(ip, buf);
        ESP_LOGI(TAG, "Tailscale VPN IP: %s (peers=%d)", buf, microlink_get_peer_count(ml));
    }
    if (st == ML_STATE_AUTH_FAILED) {
        ESP_LOGE(TAG, "Tailscale auth key rejected/expired — generate a fresh key and run scripts/flash_config.py");
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state = st;
    if (ip != 0) {
        s_vpn_ip = ip;
        strncpy(s_vpn_ip_str, buf, sizeof(s_vpn_ip_str) - 1);
    }
    xSemaphoreGive(s_lock);
}

static void on_peer_update(microlink_t *ml, const microlink_peer_info_t *peer, void *user_data) {
    (void)ml;
    (void)user_data;
    char ip_str[16];
    microlink_ip_to_str(peer->vpn_ip, ip_str);
    ESP_LOGD(TAG, "Peer %s (%s) online=%d direct=%d",
             peer->hostname, ip_str, peer->online, peer->direct_path);
}

esp_err_t tailscale_link_start(const app_credentials_t *creds) {
    if (!creds) return ESP_ERR_INVALID_ARG;
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
    }
    if (s_ml) {
        return tailscale_link_rebind();
    }

    uint32_t prio_ip = microlink_parse_ip(creds->omlx_host);

    microlink_config_t cfg = {
        .auth_key = creds->ts_auth_key,
        .device_name = creds->ts_hostname[0] ? creds->ts_hostname : "omlx-speedometer",
        .enable_derp = true,
        .enable_stun = true,
        .enable_disco = true,
        .max_peers = 16,
        .wifi_tx_power_dbm = 15,
        .priority_peer_ip = prio_ip,
    };

    s_ml = microlink_init(&cfg);
    if (!s_ml) {
        ESP_LOGE(TAG, "microlink_init() failed");
        return ESP_FAIL;
    }

    microlink_set_state_callback(s_ml, on_state_change, NULL);
    microlink_set_peer_callback(s_ml, on_peer_update, NULL);

    esp_err_t err = microlink_start(s_ml);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "microlink_start() failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "MicroLink started (hostname='%s', priority_peer=%s)",
             cfg.device_name, prio_ip ? creds->omlx_host : "magicdns");
    return ESP_OK;
}

esp_err_t tailscale_link_rebind(void) {
    if (!s_ml) return ESP_ERR_INVALID_STATE;
    ESP_LOGI(TAG, "Rebinding MicroLink sockets to updated Wi-Fi interface");
    return microlink_rebind(s_ml);
}

void tailscale_link_get_status(uint32_t target_ip, tailscale_status_t *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!s_lock || !s_ml) {
        out->state = ML_STATE_IDLE;
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    out->state = s_state;
    out->vpn_ip = s_vpn_ip;
    strncpy(out->vpn_ip_str, s_vpn_ip_str, sizeof(out->vpn_ip_str) - 1);
    xSemaphoreGive(s_lock);

    out->connected = microlink_is_connected(s_ml);
    out->auth_failed = (out->state == ML_STATE_AUTH_FAILED);
    out->peer_count = microlink_get_peer_count(s_ml);

    if (out->connected && target_ip != 0) {
        microlink_peer_info_t info;
        for (int i = 0; i < out->peer_count; i++) {
            if (microlink_get_peer_info(s_ml, i, &info) == ESP_OK && info.vpn_ip == target_ip) {
                out->target_direct = info.direct_path;
                break;
            }
        }
    }
}

uint32_t tailscale_link_resolve_host(const char *host) {
    if (!host || !host[0]) return 0;
    uint32_t ip = microlink_parse_ip(host);
    if (ip != 0) return ip;
    if (s_ml && microlink_is_connected(s_ml)) {
        return microlink_resolve(s_ml, host);
    }
    return 0;
}

microlink_t *tailscale_link_get_handle(void) {
    return s_ml;
}
