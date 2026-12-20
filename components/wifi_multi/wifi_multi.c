#include "wifi_multi.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "wifi_multi";

#define BIT_CONNECTED     BIT0
#define BIT_DISCONNECTED  BIT1

static app_credentials_t s_creds;
static wifi_multi_status_t s_status;
static SemaphoreHandle_t s_lock = NULL;
static EventGroupHandle_t s_ev = NULL;
static wifi_multi_event_cb_t s_cb = NULL;
static void *s_cb_ctx = NULL;
static int s_active_idx = 0;

static void notify_cb(void) {
    if (!s_cb) return;
    wifi_multi_status_t copy;
    wifi_multi_get_status(&copy);
    s_cb(&copy, s_cb_ctx);
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *d = (wifi_event_sta_disconnected_t *)data;
        ESP_LOGW(TAG, "Disconnected from '%s' (reason=%d)",
                 s_creds.wifi[s_active_idx].ssid, d->reason);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_status.connected = false;
        s_status.rssi = 0;
        s_status.ip_str[0] = '\0';
        xSemaphoreGive(s_lock);
        xEventGroupClearBits(s_ev, BIT_CONNECTED);
        xEventGroupSetBits(s_ev, BIT_DISCONNECTED);
        notify_cb();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        wifi_ap_record_t ap = {0};
        int8_t rssi = 0;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            rssi = ap.rssi;
        }
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_status.connected = true;
        strncpy(s_status.ssid, s_creds.wifi[s_active_idx].ssid, sizeof(s_status.ssid) - 1);
        s_status.rssi = rssi;
        snprintf(s_status.ip_str, sizeof(s_status.ip_str), IPSTR, IP2STR(&ev->ip_info.ip));
        s_status.connect_gen++;
        xSemaphoreGive(s_lock);
        ESP_LOGI(TAG, "Connected to '%s' (IP=%s, RSSI=%d dBm)",
                 s_status.ssid, s_status.ip_str, rssi);
        xEventGroupClearBits(s_ev, BIT_DISCONNECTED);
        xEventGroupSetBits(s_ev, BIT_CONNECTED);
        notify_cb();
    }
}

typedef struct {
    int cred_idx;
    int8_t rssi;
} candidate_t;

static int cmp_candidate(const void *a, const void *b) {
    const candidate_t *ca = (const candidate_t *)a;
    const candidate_t *cb = (const candidate_t *)b;
    if (cb->rssi != ca->rssi) return (int)cb->rssi - (int)ca->rssi; /* stronger first */
    return ca->cred_idx - cb->cred_idx;                              /* list order tie-break */
}

static int build_ranked_candidates(candidate_t *out, int max_out) {
    wifi_scan_config_t scan_cfg = {
        .show_hidden = false,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active = { .min = 100, .max = 250 },
    };
    if (esp_wifi_scan_start(&scan_cfg, true) != ESP_OK) {
        /* Fallback: try configured list in order */
        int n = s_creds.wifi_count < max_out ? s_creds.wifi_count : max_out;
        for (int i = 0; i < n; i++) {
            out[i].cred_idx = i;
            out[i].rssi = -99;
        }
        return n;
    }

    uint16_t ap_num = 0;
    esp_wifi_scan_get_ap_num(&ap_num);
    if (ap_num == 0) {
        esp_wifi_clear_ap_list();
        return 0;
    }
    if (ap_num > 32) ap_num = 32;

    wifi_ap_record_t *aps = calloc(ap_num, sizeof(wifi_ap_record_t));
    if (!aps) {
        esp_wifi_clear_ap_list();
        return 0;
    }
    esp_wifi_scan_get_ap_records(&ap_num, aps);

    int count = 0;
    for (int ci = 0; ci < s_creds.wifi_count && count < max_out; ci++) {
        int8_t best_rssi = -127;
        bool found = false;
        for (uint16_t ai = 0; ai < ap_num; ai++) {
            if (strcmp((const char *)aps[ai].ssid, s_creds.wifi[ci].ssid) == 0) {
                if (!found || aps[ai].rssi > best_rssi) {
                    best_rssi = aps[ai].rssi;
                    found = true;
                }
            }
        }
        if (found) {
            out[count].cred_idx = ci;
            out[count].rssi = best_rssi;
            count++;
        }
    }
    free(aps);

    if (count > 1) {
        qsort(out, (size_t)count, sizeof(candidate_t), cmp_candidate);
    }

    /* If none matched scan (e.g. hidden SSID), still attempt configured list in order */
    if (count == 0) {
        int n = s_creds.wifi_count < max_out ? s_creds.wifi_count : max_out;
        for (int i = 0; i < n; i++) {
            out[i].cred_idx = i;
            out[i].rssi = -100;
        }
        return n;
    }
    return count;
}

static bool attempt_connect(int cred_idx) {
    s_active_idx = cred_idx;
    const cred_wifi_entry_t *e = &s_creds.wifi[cred_idx];

    wifi_config_t cfg = {0};
    strncpy((char *)cfg.sta.ssid, e->ssid, sizeof(cfg.sta.ssid) - 1);
    strncpy((char *)cfg.sta.password, e->psk, sizeof(cfg.sta.password) - 1);
    cfg.sta.threshold.authmode = (e->psk[0] != '\0') ? WIFI_AUTH_WPA_WPA2_PSK : WIFI_AUTH_OPEN;
    cfg.sta.pmf_cfg.capable = true;
    cfg.sta.pmf_cfg.required = false;

    ESP_LOGI(TAG, "Trying Wi-Fi '%s'...", e->ssid);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    strncpy(s_status.ssid, e->ssid, sizeof(s_status.ssid) - 1);
    xSemaphoreGive(s_lock);

    xEventGroupClearBits(s_ev, BIT_CONNECTED | BIT_DISCONNECTED);
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    esp_wifi_connect();

    EventBits_t bits = xEventGroupWaitBits(
        s_ev, BIT_CONNECTED | BIT_DISCONNECTED, pdFALSE, pdFALSE, pdMS_TO_TICKS(12000));
    if (bits & BIT_CONNECTED) {
        return true;
    }
    esp_wifi_disconnect();
    vTaskDelay(pdMS_TO_TICKS(300));
    return false;
}

static void wifi_manager_task(void *arg) {
    (void)arg;
    while (1) {
        if (xEventGroupGetBits(s_ev) & BIT_CONNECTED) {
            /* Periodically refresh RSSI while connected */
            wifi_ap_record_t ap = {0};
            if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_status.rssi = ap.rssi;
                xSemaphoreGive(s_lock);
            }
            xEventGroupWaitBits(s_ev, BIT_DISCONNECTED, pdFALSE, pdTRUE, pdMS_TO_TICKS(3000));
            continue;
        }

        candidate_t cands[CRED_MAX_WIFI];
        int n = build_ranked_candidates(cands, CRED_MAX_WIFI);
        bool ok = false;
        for (int i = 0; i < n && !ok; i++) {
            ESP_LOGI(TAG, "Candidate #%d: '%s' (RSSI=%d dBm)",
                     i + 1, s_creds.wifi[cands[i].cred_idx].ssid, cands[i].rssi);
            for (int retry = 0; retry < 2 && !ok; retry++) {
                ok = attempt_connect(cands[i].cred_idx);
            }
        }
        if (!ok) {
            ESP_LOGW(TAG, "No configured Wi-Fi reachable; re-scanning in 4 s...");
            vTaskDelay(pdMS_TO_TICKS(4000));
        }
    }
}

esp_err_t wifi_multi_start(const app_credentials_t *creds,
                           wifi_multi_event_cb_t cb,
                           void *user_ctx) {
    if (!creds || creds->wifi_count <= 0) return ESP_ERR_INVALID_ARG;
    s_creds = *creds;
    s_cb = cb;
    s_cb_ctx = user_ctx;
    memset(&s_status, 0, sizeof(s_status));

    s_lock = xSemaphoreCreateMutex();
    s_ev = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    esp_err_t ev_err = esp_event_loop_create_default();
    if (ev_err != ESP_OK && ev_err != ESP_ERR_INVALID_STATE) {
        return ev_err;
    }
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    /* Disable modem power save for low-latency WireGuard/Tailscale traffic */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    xTaskCreatePinnedToCore(wifi_manager_task, "wifi_mgr", 4096, NULL, 5, NULL, 0);
    return ESP_OK;
}

void wifi_multi_get_status(wifi_multi_status_t *out) {
    if (!out) return;
    if (!s_lock) {
        memset(out, 0, sizeof(*out));
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_status;
    xSemaphoreGive(s_lock);
}

bool wifi_multi_wait_connected(uint32_t timeout_ms) {
    if (!s_ev) return false;
    EventBits_t bits = xEventGroupWaitBits(
        s_ev, BIT_CONNECTED, pdFALSE, pdTRUE,
        timeout_ms == 0 ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms));
    return (bits & BIT_CONNECTED) != 0;
}
