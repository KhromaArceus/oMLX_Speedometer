#include "omlx_client.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "cJSON.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "tailscale_link.h"
#include "wifi_multi.h"

static const char *TAG = "omlx_client";

#define HTTP_RX_BUF_SZ        32768
#define IDLE_HYSTERESIS_US    (3000LL * 1000LL)  /* 3 s hold-over before dropping to IDLE */
#define STATS_POLL_PERIOD_US  (10000LL * 1000LL) /* 10 s stats refresh */

static app_credentials_t s_creds;
static omlx_snapshot_t s_snap;
static SemaphoreHandle_t s_lock = NULL;
static microlink_tcp_socket_t *s_sock = NULL;
static uint32_t s_target_ip = 0;
static bool s_logged_activity_keys = false;
static bool s_logged_active_model = false;
static bool s_logged_stats_keys = false;

static void ensure_lock(void) {
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
    }
}

/* ============================================================================
 * Defensive JSON Helpers (handles field name variations across jundot/omlx versions)
 * ========================================================================== */

static bool json_get_num_any(const cJSON *obj, const char *const *keys, int count, double *out) {
    if (!cJSON_IsObject(obj)) return false;
    for (int i = 0; i < count; i++) {
        const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, keys[i]);
        if (cJSON_IsNumber(it)) {
            *out = it->valuedouble;
            return true;
        }
    }
    return false;
}

static const char *json_get_str_any(const cJSON *obj, const char *const *keys, int count) {
    if (!cJSON_IsObject(obj)) return NULL;
    for (int i = 0; i < count; i++) {
        const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, keys[i]);
        if (cJSON_IsString(it) && it->valuestring && it->valuestring[0]) {
            return it->valuestring;
        }
    }
    return NULL;
}

/* Trim path prefixes like "mlx-community/" or "/Users/.../" for clean display */
static void shorten_model_name(const char *raw, char *dst, size_t dst_sz) {
    if (!raw || !raw[0]) return;
    const char *slash = strrchr(raw, '/');
    const char *name = (slash && slash[1]) ? (slash + 1) : raw;
    strncpy(dst, name, dst_sz - 1);
    dst[dst_sz - 1] = '\0';
}

static void log_top_keys_once(const char *label, const cJSON *root, bool *flag) {
    if (*flag || !cJSON_IsObject(root)) return;
    *flag = true;
    char keys[256] = "";
    size_t pos = 0;
    const cJSON *child = NULL;
    cJSON_ArrayForEach(child, root) {
        if (!child->string) continue;
        int n = snprintf(keys + pos, sizeof(keys) - pos, "%s%s", pos ? ", " : "", child->string);
        if (n > 0 && pos + (size_t)n < sizeof(keys)) pos += (size_t)n;
    }
    ESP_LOGI(TAG, "%s JSON keys: [%s]", label, keys);
}

static void parse_activity_slot_arrays(const cJSON *container,
                                       float *gen_tps_sum, uint16_t *gen_slots,
                                       float *prefill_tps_sum, uint32_t *prefill_proc,
                                       uint32_t *prefill_tot, float *prefill_eta,
                                       uint16_t *queue_cnt) {
    static const char *const K_GEN_TPS[] = {"tokens_per_second", "generation_tps", "decode_tps", "tps", "speed"};
    static const char *const K_PF_TPS[]  = {"speed", "tokens_per_second", "prefill_tps", "tps"};
    static const char *const K_PROC[]    = {"processed", "processed_tokens", "prompt_tokens_processed"};
    static const char *const K_TOT[]     = {"total", "total_tokens", "prompt_tokens"};
    static const char *const K_ETA[]     = {"eta", "eta_seconds"};

    const cJSON *gen_arr = cJSON_GetObjectItemCaseSensitive(container, "generating");
    if (cJSON_IsArray(gen_arr)) {
        const cJSON *slot = NULL;
        cJSON_ArrayForEach(slot, gen_arr) {
            (*gen_slots)++;
            double v = 0;
            if (json_get_num_any(slot, K_GEN_TPS, 5, &v) && v > 0) {
                *gen_tps_sum += (float)v;
            }
        }
    }

    const cJSON *pf_arr = cJSON_GetObjectItemCaseSensitive(container, "prefilling");
    if (cJSON_IsArray(pf_arr)) {
        const cJSON *slot = NULL;
        cJSON_ArrayForEach(slot, pf_arr) {
            double v = 0;
            if (json_get_num_any(slot, K_PF_TPS, 4, &v) && v > 0) {
                *prefill_tps_sum += (float)v;
            }
            if (*prefill_tot == 0) {
                double p = 0, t = 0, e = 0;
                if (json_get_num_any(slot, K_PROC, 3, &p)) *prefill_proc = (uint32_t)p;
                if (json_get_num_any(slot, K_TOT, 3, &t))  *prefill_tot  = (uint32_t)t;
                if (json_get_num_any(slot, K_ETA, 2, &e))  *prefill_eta  = (float)e;
            }
        }
    }

    const cJSON *wait_arr = cJSON_GetObjectItemCaseSensitive(container, "waiting");
    if (cJSON_IsArray(wait_arr)) {
        *queue_cnt += (uint16_t)cJSON_GetArraySize(wait_arr);
    } else if (cJSON_IsNumber(wait_arr)) {
        *queue_cnt += (uint16_t)wait_arr->valueint;
    }
}

bool omlx_parse_activity_json(const char *json_str, omlx_snapshot_t *snap,
                              bool *is_gen, bool *is_prefill) {
    if (!json_str || !snap) return false;
    cJSON *root = cJSON_Parse(json_str);
    if (!root) return false;

    if (!s_logged_activity_keys) {
        ESP_LOGI(TAG, "Raw /admin/api/activity: %.512s", json_str);
    }
    log_top_keys_once("/admin/api/activity", root, &s_logged_activity_keys);

    float gen_tps = 0.0f;
    uint16_t gen_slots = 0;
    float pf_tps = 0.0f;
    uint32_t pf_proc = 0, pf_tot = 0;
    float pf_eta = 0.0f;
    uint16_t queue_cnt = 0;

    /* 1) Top-level slots if present */
    parse_activity_slot_arrays(root, &gen_tps, &gen_slots, &pf_tps,
                               &pf_proc, &pf_tot, &pf_eta, &queue_cnt);

    /* 2) Per-model slots inside active_models.models[] (jundot/omlx v0.x/1.x) or top-level array */
    static const char *const K_ID[]      = {"model_id", "id", "name", "model"};
    static const char *const K_MEM_GB[]  = {"model_memory_used_gb", "memory_used_gb", "memory_gb"};
    static const char *const K_MEM_B[]   = {"model_memory_used", "memory_used", "memory_bytes"};
    static const char *const K_MEM_MAX[] = {"model_memory_max", "total_memory_gb", "memory_limit_gb", "system_memory_gb"};

    const cJSON *am_obj = cJSON_GetObjectItemCaseSensitive(root, "active_models");
    const cJSON *models = NULL;

    if (cJSON_IsObject(am_obj)) {
        /* Read aggregate memory & queue directly from active_models object */
        double mem = 0;
        if (json_get_num_any(am_obj, K_MEM_B, 3, &mem) && mem >= 0) {
            snap->model_mem_gb = (mem > 1024.0 * 1024.0)
                                     ? (float)(mem / (1024.0 * 1024.0 * 1024.0))
                                     : (float)mem;
        }
        double mmax = 0;
        if (json_get_num_any(am_obj, K_MEM_MAX, 4, &mmax) && mmax > 0) {
            snap->total_mem_gb = (mmax > 1024.0 * 1024.0)
                                     ? (float)(mmax / (1024.0 * 1024.0 * 1024.0))
                                     : (float)mmax;
        }
        const cJSON *tw = cJSON_GetObjectItemCaseSensitive(am_obj, "total_waiting_requests");
        if (cJSON_IsNumber(tw) && tw->valueint > 0) {
            queue_cnt = (uint16_t)tw->valueint;
        }
        models = cJSON_GetObjectItemCaseSensitive(am_obj, "models");
    } else if (cJSON_IsArray(am_obj)) {
        models = am_obj;
    } else {
        models = cJSON_GetObjectItemCaseSensitive(root, "loaded_models");
        if (!models) models = cJSON_GetObjectItemCaseSensitive(root, "models");
    }

    bool picked_model = false;
    if (cJSON_IsArray(models)) {
        if (!s_logged_active_model && cJSON_GetArraySize(models) > 0) {
            s_logged_active_model = true;
            ESP_LOGI(TAG, "Raw active model JSON: %.512s", json_str);
        }
        const cJSON *m = NULL;
        cJSON_ArrayForEach(m, models) {
            if (!cJSON_IsObject(m)) continue;
            uint16_t prev_slots = gen_slots;
            float prev_pf = pf_tps;
            parse_activity_slot_arrays(m, &gen_tps, &gen_slots, &pf_tps,
                                       &pf_proc, &pf_tot, &pf_eta, &queue_cnt);

            bool this_active = (gen_slots > prev_slots) || (pf_tps > prev_pf);
            if (!picked_model || this_active) {
                const char *mid = json_get_str_any(m, K_ID, 4);
                if (mid) {
                    shorten_model_name(mid, snap->model_name, sizeof(snap->model_name));
                    picked_model = true;
                }
                double mem = 0;
                if (json_get_num_any(m, K_MEM_GB, 3, &mem) && mem > 0) {
                    snap->model_mem_gb = (float)mem;
                } else if (json_get_num_any(m, K_MEM_B, 3, &mem) && mem > 0) {
                    snap->model_mem_gb = (mem > 1024.0 * 1024.0)
                                             ? (float)(mem / (1024.0 * 1024.0 * 1024.0))
                                             : (float)mem;
                }
            }
        }
    }
    if (!picked_model) {
        snap->model_name[0] = '\0';
    }

    double sys_mem = 0;
    if (snap->total_mem_gb <= 0.0f && json_get_num_any(root, K_MEM_MAX, 4, &sys_mem) && sys_mem > 0) {
        snap->total_mem_gb = (sys_mem > 1024.0 * 1024.0)
                                 ? (float)(sys_mem / (1024.0 * 1024.0 * 1024.0))
                                 : (float)sys_mem;
    }

    snap->live_decode_tps = gen_tps;
    snap->live_prefill_tps = pf_tps;
    snap->active_gen_slots = gen_slots;
    snap->prefill_processed = pf_proc;
    snap->prefill_total = pf_tot;
    snap->prefill_eta_s = pf_eta;
    snap->queue_depth = queue_cnt;

    if (gen_tps > snap->session_peak_decode_tps) {
        snap->session_peak_decode_tps = gen_tps;
    }

    if (is_gen) *is_gen = (gen_slots > 0 || gen_tps > 0.1f);
    if (is_prefill) *is_prefill = (pf_tps > 0.1f || pf_tot > 0);

    cJSON_Delete(root);
    return true;
}

bool omlx_parse_stats_json(const char *json_str, bool is_alltime, omlx_snapshot_t *snap) {
    if (!json_str || !snap) return false;
    cJSON *root = cJSON_Parse(json_str);
    if (!root) return false;

    log_top_keys_once("/admin/api/stats", root, &s_logged_stats_keys);

    /* Some versions nest aggregates under "stats" or "summary" */
    const cJSON *obj = cJSON_GetObjectItemCaseSensitive(root, "stats");
    if (!cJSON_IsObject(obj)) obj = cJSON_GetObjectItemCaseSensitive(root, "summary");
    if (!cJSON_IsObject(obj)) obj = root;

    static const char *const K_AVG_DEC[] = {"avg_generation_tps", "generation_tps", "avg_decode_tps", "avg_tps"};
    static const char *const K_AVG_PF[]  = {"avg_prefill_tps", "prefill_tps"};
    static const char *const K_CACHE[]   = {"cache_efficiency", "cache_hit_rate", "kv_cache_hit_rate"};
    static const char *const K_REQS[]    = {"total_requests", "requests", "request_count"};
    static const char *const K_TOKS[]    = {"total_tokens_served", "total_tokens"};
    static const char *const K_PROMPT[]  = {"total_prompt_tokens", "prompt_tokens"};
    static const char *const K_COMP[]    = {"total_completion_tokens", "completion_tokens"};
    static const char *const K_UPTIME[]  = {"uptime_seconds", "uptime"};

    double v = 0;
    if (json_get_num_any(obj, K_AVG_DEC, 4, &v) || json_get_num_any(root, K_AVG_DEC, 4, &v)) {
        if (is_alltime) {
            snap->alltime_avg_decode_tps = (float)v;
        } else {
            snap->session_avg_decode_tps = (float)v;
        }
    }

    if (!is_alltime) {
        if (json_get_num_any(obj, K_AVG_PF, 2, &v) || json_get_num_any(root, K_AVG_PF, 2, &v)) {
            snap->session_avg_prefill_tps = (float)v;
        }
        if (json_get_num_any(obj, K_CACHE, 3, &v) || json_get_num_any(root, K_CACHE, 3, &v)) {
            snap->cache_hit_pct = (v <= 1.0 && v > 0.0) ? (float)(v * 100.0) : (float)v;
        }
        if (json_get_num_any(obj, K_REQS, 3, &v) || json_get_num_any(root, K_REQS, 3, &v)) {
            snap->session_requests = (uint32_t)v;
        }
        if (json_get_num_any(obj, K_TOKS, 2, &v) || json_get_num_any(root, K_TOKS, 2, &v)) {
            snap->session_total_tokens = (uint64_t)v;
        } else {
            double pt = 0, ct = 0;
            bool hp = json_get_num_any(obj, K_PROMPT, 2, &pt);
            bool hc = json_get_num_any(obj, K_COMP, 2, &ct);
            if (hp || hc) snap->session_total_tokens = (uint64_t)(pt + ct);
        }
        if (json_get_num_any(root, K_UPTIME, 2, &v) || json_get_num_any(obj, K_UPTIME, 2, &v)) {
            snap->uptime_seconds = (uint64_t)v;
        }
    }

    cJSON_Delete(root);
    return true;
}

/* ============================================================================
 * Compact HTTP/1.1 Keep-Alive Client over MicroLink WireGuard TCP
 * ========================================================================== */

static void close_tcp(void) {
    if (s_sock) {
        microlink_tcp_close(s_sock);
        s_sock = NULL;
    }
}

static bool ensure_tcp(void) {
    if (s_sock && microlink_tcp_is_connected(s_sock)) {
        return true;
    }
    close_tcp();

    microlink_t *ml = tailscale_link_get_handle();
    if (!ml || !microlink_is_connected(ml)) return false;

    if (s_target_ip == 0) {
        s_target_ip = tailscale_link_resolve_host(s_creds.omlx_host);
        if (s_target_ip == 0) {
            ESP_LOGW(TAG, "Cannot resolve oMLX host '%s' on tailnet yet", s_creds.omlx_host);
            return false;
        }
        char ip_str[16];
        microlink_ip_to_str(s_target_ip, ip_str);
        ESP_LOGI(TAG, "Resolved oMLX host '%s' -> %s:%u", s_creds.omlx_host, ip_str, s_creds.omlx_port);
    }

    s_sock = microlink_tcp_connect(ml, s_target_ip, s_creds.omlx_port, 10000);
    return (s_sock != NULL);
}

/* Decode HTTP chunked body in-place. Returns true if complete (terminating 0-chunk reached). */
static bool decode_chunked_inplace(char *body, size_t raw_len, size_t *out_len) {
    size_t r = 0, w = 0;
    while (r < raw_len) {
        char *crlf = strstr(body + r, "\r\n");
        if (!crlf) return false;
        unsigned long chunk_sz = strtoul(body + r, NULL, 16);
        r = (size_t)(crlf - body) + 2;
        if (chunk_sz == 0) {
            body[w] = '\0';
            *out_len = w;
            return true;
        }
        if (r + chunk_sz + 2 > raw_len) return false;
        memmove(body + w, body + r, chunk_sz);
        w += chunk_sz;
        r += chunk_sz + 2;
    }
    return false;
}

static bool header_contains_ci(const char *headers, size_t hdr_len, const char *needle) {
    size_t nlen = strlen(needle);
    if (nlen == 0 || hdr_len < nlen) return false;
    for (size_t i = 0; i + nlen <= hdr_len; i++) {
        if (strncasecmp(headers + i, needle, nlen) == 0) return true;
    }
    return false;
}

static int parse_content_length(const char *headers, size_t hdr_len) {
    const char *key = "content-length:";
    size_t klen = strlen(key);
    for (size_t i = 0; i + klen < hdr_len; i++) {
        if (strncasecmp(headers + i, key, klen) == 0) {
            return atoi(headers + i + klen);
        }
    }
    return -1;
}

/**
 * @brief Perform HTTP/1.1 GET over Tailscale TCP.
 * @return HTTP status code (e.g. 200, 401), or -1 on transport error.
 */
static int http_get_json(const char *path, char *rx_buf, size_t rx_cap, char **out_body) {
    *out_body = NULL;
    if (!ensure_tcp()) return -1;

    char req[512];
    int req_len;
    if (s_creds.omlx_api_key[0] != '\0') {
        req_len = snprintf(
            req, sizeof(req),
            "GET %s HTTP/1.1\r\n"
            "Host: %s:%u\r\n"
            "Authorization: Bearer %s\r\n"
            "Accept: application/json\r\n"
            "Connection: keep-alive\r\n\r\n",
            path, s_creds.omlx_host, s_creds.omlx_port, s_creds.omlx_api_key);
    } else {
        req_len = snprintf(
            req, sizeof(req),
            "GET %s HTTP/1.1\r\n"
            "Host: %s:%u\r\n"
            "Accept: application/json\r\n"
            "Connection: keep-alive\r\n\r\n",
            path, s_creds.omlx_host, s_creds.omlx_port);
    }
    if (req_len <= 0 || (size_t)req_len >= sizeof(req)) return -1;

    if (microlink_tcp_send(s_sock, req, (size_t)req_len) != ESP_OK) {
        close_tcp();
        return -1;
    }

    size_t total = 0;
    char *hdr_end = NULL;
    int content_len = -1;
    bool is_chunked = false;
    bool conn_close = false;
    int status_code = -1;

    int64_t deadline = esp_timer_get_time() + 4500LL * 1000LL;
    while (esp_timer_get_time() < deadline && total + 1 < rx_cap) {
        int n = microlink_tcp_recv(s_sock, rx_buf + total, rx_cap - 1 - total, 1500);
        if (n < 0) {
            close_tcp();
            break;
        }
        if (n == 0) {
            continue;
        }
        total += (size_t)n;
        rx_buf[total] = '\0';

        if (!hdr_end) {
            hdr_end = strstr(rx_buf, "\r\n\r\n");
            if (hdr_end) {
                size_t hdr_len = (size_t)(hdr_end - rx_buf);
                /* Parse status code from "HTTP/1.1 200 OK" */
                const char *sp = strchr(rx_buf, ' ');
                if (sp) status_code = atoi(sp + 1);
                content_len = parse_content_length(rx_buf, hdr_len);
                is_chunked = header_contains_ci(rx_buf, hdr_len, "transfer-encoding: chunked");
                conn_close = header_contains_ci(rx_buf, hdr_len, "connection: close");
            }
        }

        if (hdr_end) {
            char *body = hdr_end + 4;
            size_t body_len = total - (size_t)(body - rx_buf);
            if (content_len >= 0 && (int)body_len >= content_len) {
                body[content_len] = '\0';
                *out_body = body;
                if (conn_close) close_tcp();
                return status_code;
            }
            if (is_chunked) {
                size_t decoded_len = 0;
                if (decode_chunked_inplace(body, body_len, &decoded_len)) {
                    *out_body = body;
                    if (conn_close) close_tcp();
                    return status_code;
                }
            }
        }
    }

    if (hdr_end && content_len < 0 && !is_chunked && status_code > 0) {
        *out_body = hdr_end + 4;
        close_tcp();
        return status_code;
    }

    close_tcp();
    return -1;
}

/* ============================================================================
 * Core 0 Polling Task
 * ========================================================================== */

static void sync_conn_metadata(omlx_snapshot_t *snap) {
    wifi_multi_status_t ws;
    wifi_multi_get_status(&ws);
    snap->wifi_connected = ws.connected;
    strncpy(snap->wifi_ssid, ws.ssid, sizeof(snap->wifi_ssid) - 1);
    snap->wifi_rssi = ws.rssi;

    tailscale_status_t ts;
    tailscale_link_get_status(s_target_ip, &ts);
    snap->ts_connected = ts.connected;
    snap->ts_direct = ts.target_direct;
    strncpy(snap->ts_vpn_ip, ts.vpn_ip_str, sizeof(snap->ts_vpn_ip) - 1);
}

static void omlx_poll_task(void *arg) {
    (void)arg;
    char *rx_buf = heap_caps_malloc(HTTP_RX_BUF_SZ, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!rx_buf) rx_buf = malloc(HTTP_RX_BUF_SZ);
    if (!rx_buf) {
        ESP_LOGE(TAG, "Failed to allocate HTTP RX buffer");
        vTaskDelete(NULL);
        return;
    }

    uint32_t last_wifi_gen = 0;
    bool ts_started = false;
    bool have_ever_connected = false;
    bool was_active = false;
    int64_t last_active_us = 0;
    int64_t last_stats_us = 0;
    int consecutive_failures = 0;

    while (1) {
        wifi_multi_status_t ws;
        wifi_multi_get_status(&ws);

        if (!ws.connected) {
            close_tcp();
            xSemaphoreTake(s_lock, portMAX_DELAY);
            sync_conn_metadata(&s_snap);
            s_snap.state = have_ever_connected ? OMLX_UI_RECONNECTING : OMLX_UI_BOOT_WIFI;
            xSemaphoreGive(s_lock);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (!ts_started) {
            last_wifi_gen = ws.connect_gen;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            sync_conn_metadata(&s_snap);
            s_snap.state = OMLX_UI_BOOT_TAILSCALE;
            xSemaphoreGive(s_lock);
            if (tailscale_link_start(&s_creds) == ESP_OK) {
                ts_started = true;
            } else {
                vTaskDelay(pdMS_TO_TICKS(2000));
                continue;
            }
        } else if (ws.connect_gen != last_wifi_gen) {
            last_wifi_gen = ws.connect_gen;
            close_tcp();
            tailscale_link_rebind();
        }

        tailscale_status_t ts;
        tailscale_link_get_status(s_target_ip, &ts);
        if (ts.auth_failed) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            sync_conn_metadata(&s_snap);
            s_snap.state = OMLX_UI_TS_AUTH_ERROR;
            xSemaphoreGive(s_lock);
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        if (!ts.connected) {
            close_tcp();
            xSemaphoreTake(s_lock, portMAX_DELAY);
            sync_conn_metadata(&s_snap);
            s_snap.state = have_ever_connected ? OMLX_UI_RECONNECTING : OMLX_UI_BOOT_TAILSCALE;
            xSemaphoreGive(s_lock);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        /* Tailscale is connected — poll /admin/api/activity */
        if (!have_ever_connected) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            sync_conn_metadata(&s_snap);
            s_snap.state = OMLX_UI_CONNECTING;
            xSemaphoreGive(s_lock);
        }

        char *body = NULL;
        int status = http_get_json("/admin/api/activity", rx_buf, HTTP_RX_BUF_SZ, &body);
        int64_t now_us = esp_timer_get_time();

        if (status == 401 || status == 403) {
            ESP_LOGE(TAG, "oMLX returned HTTP %d — check main api_key in credentials.json", status);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            sync_conn_metadata(&s_snap);
            s_snap.state = OMLX_UI_AUTH_ERROR;
            xSemaphoreGive(s_lock);
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }

        if (status == 200 && body) {
            consecutive_failures = 0;
            have_ever_connected = true;

            omlx_snapshot_t work;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            work = s_snap;
            xSemaphoreGive(s_lock);

            bool is_gen = false, is_pf = false;
            omlx_parse_activity_json(body, &work, &is_gen, &is_pf);

            bool active_now = is_gen || is_pf;
            if (active_now) {
                last_active_us = now_us;
            }
            bool just_became_idle = (was_active && !active_now &&
                                     (now_us - last_active_us >= IDLE_HYSTERESIS_US));

            /* Refresh session + alltime stats every 10s, on first connect, or upon active->idle */
            if (last_stats_us == 0 || just_became_idle || (now_us - last_stats_us >= STATS_POLL_PERIOD_US)) {
                char *sbody = NULL;
                if (http_get_json("/admin/api/stats?scope=session", rx_buf, HTTP_RX_BUF_SZ, &sbody) == 200 && sbody) {
                    omlx_parse_stats_json(sbody, false, &work);
                }
                char *abody = NULL;
                if (http_get_json("/admin/api/stats?scope=alltime", rx_buf, HTTP_RX_BUF_SZ, &abody) == 200 && abody) {
                    omlx_parse_stats_json(abody, true, &work);
                }
                last_stats_us = now_us;
            }

            if (is_pf && !is_gen) {
                work.state = OMLX_UI_PREFILLING;
                was_active = true;
            } else if (is_gen) {
                work.state = OMLX_UI_GENERATING;
                was_active = true;
            } else if (was_active && (now_us - last_active_us < IDLE_HYSTERESIS_US)) {
                /* Keep previous active state during 3s hold-over window */
            } else {
                work.state = OMLX_UI_IDLE;
                was_active = false;
            }

            sync_conn_metadata(&work);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap = work;
            xSemaphoreGive(s_lock);

            uint32_t delay_ms = (work.state == OMLX_UI_IDLE)
                                    ? s_creds.poll_idle_ms
                                    : s_creds.poll_active_ms;
            vTaskDelay(pdMS_TO_TICKS(delay_ms));
        } else {
            consecutive_failures++;
            ESP_LOGW(TAG, "Activity poll failed (status=%d, fails=%d)", status, consecutive_failures);
            if (consecutive_failures >= 3) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                sync_conn_metadata(&s_snap);
                s_snap.state = OMLX_UI_RECONNECTING;
                xSemaphoreGive(s_lock);
            }
            uint32_t backoff = (consecutive_failures < 5) ? 1500 : 3000;
            vTaskDelay(pdMS_TO_TICKS(backoff));
        }
    }
}

esp_err_t omlx_client_start(const app_credentials_t *creds) {
    if (!creds) return ESP_ERR_INVALID_ARG;
    ensure_lock();
    s_creds = *creds;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    memset(&s_snap, 0, sizeof(s_snap));
    s_snap.state = OMLX_UI_BOOT_WIFI;
    s_snap.use_ookla_scale = creds->use_ookla_scale;
    strncpy(s_snap.omlx_host, creds->omlx_host, sizeof(s_snap.omlx_host) - 1);
    s_snap.omlx_port = creds->omlx_port;
    xSemaphoreGive(s_lock);

    xTaskCreatePinnedToCore(omlx_poll_task, "omlx_poll", 8192, NULL, 4, NULL, 0);
    return ESP_OK;
}

void omlx_client_init_setup_mode(void) {
    ensure_lock();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memset(&s_snap, 0, sizeof(s_snap));
    s_snap.state = OMLX_UI_SETUP_NEEDED;
    s_snap.use_ookla_scale = true;
    xSemaphoreGive(s_lock);
}

void omlx_client_get_snapshot(omlx_snapshot_t *out) {
    if (!out) return;
    if (!s_lock) {
        memset(out, 0, sizeof(*out));
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_snap;
    xSemaphoreGive(s_lock);
}
