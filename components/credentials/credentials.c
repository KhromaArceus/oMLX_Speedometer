#include "credentials.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cJSON.h"
#include "esp_littlefs.h"
#include "esp_log.h"

static const char *TAG = "credentials";

#define CONFIG_MOUNT_PATH "/config"
#define CONFIG_FILE_PATH  "/config/credentials.json"
#define CONFIG_MAX_BYTES  8192

static void copy_str(char *dst, size_t dst_sz, const cJSON *obj, const char *key, const char *def) {
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(obj, key);
    const char *src = (cJSON_IsString(item) && item->valuestring) ? item->valuestring : def;
    if (!src) src = "";
    strncpy(dst, src, dst_sz - 1);
    dst[dst_sz - 1] = '\0';
}

esp_err_t credentials_load(app_credentials_t *out) {
    if (!out) return ESP_ERR_INVALID_ARG;
    memset(out, 0, sizeof(*out));

    /* Defaults */
    out->omlx_port = 8000;
    out->poll_active_ms = 500;
    out->poll_idle_ms = 1500;
    out->use_ookla_scale = true;
    out->max_decode_tps = 300.0f;
    out->max_prefill_tps = 3000.0f;

    esp_vfs_littlefs_conf_t conf = {
        .base_path = CONFIG_MOUNT_PATH,
        .partition_label = "config",
        .format_if_mount_failed = false,
        .dont_mount = false,
    };

    esp_err_t err = esp_vfs_littlefs_register(&conf);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "LittleFS 'config' partition not mounted (%s) — flash credentials via scripts/flash_config.py",
                 esp_err_to_name(err));
        return ESP_ERR_NOT_FOUND;
    }

    FILE *f = fopen(CONFIG_FILE_PATH, "rb");
    if (!f) {
        ESP_LOGW(TAG, "%s missing on config partition", CONFIG_FILE_PATH);
        esp_vfs_littlefs_unregister("config");
        return ESP_ERR_NOT_FOUND;
    }

    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0 || sz > CONFIG_MAX_BYTES) {
        ESP_LOGE(TAG, "Invalid credentials.json size: %ld", sz);
        fclose(f);
        esp_vfs_littlefs_unregister("config");
        return ESP_ERR_INVALID_SIZE;
    }

    char *buf = malloc((size_t)sz + 1);
    if (!buf) {
        fclose(f);
        esp_vfs_littlefs_unregister("config");
        return ESP_ERR_NO_MEM;
    }

    size_t read_bytes = fread(buf, 1, (size_t)sz, f);
    buf[read_bytes] = '\0';
    fclose(f);
    esp_vfs_littlefs_unregister("config");

    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) {
        ESP_LOGE(TAG, "Failed to parse credentials.json");
        return ESP_ERR_INVALID_STATE;
    }

    /* Wi-Fi multi-SSID list */
    const cJSON *wifi_arr = cJSON_GetObjectItemCaseSensitive(root, "wifi");
    if (cJSON_IsArray(wifi_arr)) {
        const cJSON *entry = NULL;
        cJSON_ArrayForEach(entry, wifi_arr) {
            if (out->wifi_count >= CRED_MAX_WIFI) break;
            if (!cJSON_IsObject(entry)) continue;
            cred_wifi_entry_t *dst = &out->wifi[out->wifi_count];
            copy_str(dst->ssid, sizeof(dst->ssid), entry, "ssid", "");
            copy_str(dst->psk, sizeof(dst->psk), entry, "psk", "");
            if (dst->ssid[0] != '\0') {
                out->wifi_count++;
            }
        }
    }

    /* Tailscale Cloud */
    const cJSON *ts = cJSON_GetObjectItemCaseSensitive(root, "tailscale");
    if (cJSON_IsObject(ts)) {
        copy_str(out->ts_auth_key, sizeof(out->ts_auth_key), ts, "auth_key", "");
        copy_str(out->ts_hostname, sizeof(out->ts_hostname), ts, "hostname", "omlx-speedometer");
    }

    /* oMLX Server */
    const cJSON *omlx = cJSON_GetObjectItemCaseSensitive(root, "omlx");
    if (cJSON_IsObject(omlx)) {
        copy_str(out->omlx_host, sizeof(out->omlx_host), omlx, "host", "");
        copy_str(out->omlx_api_key, sizeof(out->omlx_api_key), omlx, "api_key", "");

        const cJSON *port = cJSON_GetObjectItemCaseSensitive(omlx, "port");
        if (cJSON_IsNumber(port) && port->valueint > 0 && port->valueint <= 65535) {
            out->omlx_port = (uint16_t)port->valueint;
        }
        const cJSON *tls = cJSON_GetObjectItemCaseSensitive(omlx, "use_tls");
        if (cJSON_IsBool(tls)) {
            out->omlx_use_tls = cJSON_IsTrue(tls);
        }
        const cJSON *pa = cJSON_GetObjectItemCaseSensitive(omlx, "poll_active_ms");
        if (cJSON_IsNumber(pa) && pa->valueint >= 200) {
            out->poll_active_ms = (uint32_t)pa->valueint;
        }
        const cJSON *pi = cJSON_GetObjectItemCaseSensitive(omlx, "poll_idle_ms");
        if (cJSON_IsNumber(pi) && pi->valueint >= 500) {
            out->poll_idle_ms = (uint32_t)pi->valueint;
        }
        const cJSON *sm = cJSON_GetObjectItemCaseSensitive(omlx, "scale_mode");
        if (cJSON_IsString(sm) && sm->valuestring && strcmp(sm->valuestring, "linear_auto") == 0) {
            out->use_ookla_scale = false;
        }
        const cJSON *md = cJSON_GetObjectItemCaseSensitive(omlx, "max_decode_tps");
        if (cJSON_IsNumber(md) && md->valuedouble > 10.0) {
            out->max_decode_tps = (float)md->valuedouble;
        }
        const cJSON *mp = cJSON_GetObjectItemCaseSensitive(omlx, "max_prefill_tps");
        if (cJSON_IsNumber(mp) && mp->valuedouble > 100.0) {
            out->max_prefill_tps = (float)mp->valuedouble;
        }
    }

    cJSON_Delete(root);

    if (out->wifi_count == 0 || out->omlx_host[0] == '\0') {
        ESP_LOGE(TAG, "credentials.json missing required wifi[] or omlx.host");
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG, "Loaded credentials: %d Wi-Fi SSID(s), TS host '%s', oMLX %s:%u (key=%s)",
             out->wifi_count, out->ts_hostname, out->omlx_host, out->omlx_port,
             out->omlx_api_key[0] ? "set" : "empty");
    return ESP_OK;
}
