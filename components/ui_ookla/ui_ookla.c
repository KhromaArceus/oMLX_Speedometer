#include "ui_ookla.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board_trgb_h583.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "omlx_client.h"

static const char *TAG = "ui_ookla";

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Approved 480x480 full-circle breathing-room geometry */
#define CX              240
#define ARC_CY          236
#define ARC_R           200
#define ARC_W           14
#define START_DEG       152
#define SWEEP_DEG       236
#define END_DEG         (START_DEG + SWEEP_DEG)
#define ARC_RANGE_MAX   1000

/* Colors */
#define COL_BG          lv_color_hex(0x0B1020)
#define COL_CARD        lv_color_hex(0x121A2D)
#define COL_CARD_BORDER lv_color_hex(0x23304A)
#define COL_TRACK       lv_color_hex(0x1B2438)
#define COL_TEXT_MAIN   lv_color_hex(0xF8FAFC)
#define COL_TEXT_MUTED  lv_color_hex(0x94A3B8)
#define COL_CYAN        lv_color_hex(0x00E5F0)
#define COL_MAGENTA     lv_color_hex(0xEC4899)
#define COL_PINK        lv_color_hex(0xFF2E93)
#define COL_AMBER       lv_color_hex(0xF59E0B)
#define COL_RED         lv_color_hex(0xEF4444)
#define COL_GREEN       lv_color_hex(0x22C55E)

/* Ookla piecewise scale stops */
static const float OOKLA_DECODE_TICKS[]  = {0, 10, 25, 50, 100, 150, 200, 300};
static const char *OOKLA_DECODE_LABELS[] = {"0", "10", "25", "50", "100", "150", "200", "300"};
#define NUM_DECODE_TICKS 8

static const float OOKLA_PREFILL_TICKS[]  = {0, 250, 500, 1000, 1500, 2000, 3000};
static const char *OOKLA_PREFILL_LABELS[] = {"0", "250", "500", "1k", "1.5k", "2k", "3k"};
#define NUM_PREFILL_TICKS 7

static esp_lcd_panel_handle_t s_panel = NULL;
static SemaphoreHandle_t s_vsync_sem = NULL;
static lv_display_t *s_disp = NULL;

/* Screens */
static lv_obj_t *s_scr_gauge = NULL;
static lv_obj_t *s_scr_details = NULL;
static int s_active_page = 0; /* 0 = gauge, 1 = details */
static int64_t s_page_cooldown_us = 0;

/* Brightness cycle (1-wire 16-step driver) */
static const uint8_t s_bl_levels[] = {16, 7, 2};
static const char *s_bl_names[]    = {"BRIGHTNESS 100%", "BRIGHTNESS 45%", "BRIGHTNESS 15%"};
static int s_bl_idx = 0;
static lv_obj_t *s_toast_lbl = NULL;
static int64_t s_toast_until_us = 0;

/* Gauge widgets */
static lv_obj_t *s_arc = NULL;
static lv_obj_t *s_tick_lines[8];
static lv_point_precise_t s_tick_pts[8][2];
static lv_obj_t *s_tick_labels[8];
static lv_obj_t *s_needle_line = NULL;
static lv_point_precise_t s_needle_pts[2];
static lv_obj_t *s_peak_line = NULL;
static lv_point_precise_t s_peak_pts[2];
static lv_obj_t *s_peak_lbl = NULL;

static lv_obj_t *s_conn_pill = NULL;
static lv_obj_t *s_conn_dot = NULL;
static lv_obj_t *s_conn_lbl = NULL;
static lv_obj_t *s_model_lbl = NULL;
static lv_obj_t *s_val_lbl = NULL;
static lv_obj_t *s_unit_lbl = NULL;
static lv_obj_t *s_badge_pill = NULL;
static lv_obj_t *s_badge_lbl = NULL;
static lv_obj_t *s_pf_bar = NULL;
static lv_obj_t *s_pf_lbl = NULL;

static lv_obj_t *s_foot_k[3];
static lv_obj_t *s_foot_v[3];
static lv_obj_t *s_dot_g0 = NULL;
static lv_obj_t *s_dot_g1 = NULL;

/* Details widgets */
static lv_obj_t *s_det_model_lbl = NULL;
static lv_obj_t *s_det_mem_lbl = NULL;
static lv_obj_t *s_det_mem_bar = NULL;
static lv_obj_t *s_det_tok_lbl = NULL;
static lv_obj_t *s_det_cache_lbl = NULL;
static lv_obj_t *s_det_pf_lbl = NULL;
static lv_obj_t *s_det_up_lbl = NULL;
static lv_obj_t *s_det_wifi_dot = NULL;
static lv_obj_t *s_det_wifi_lbl = NULL;
static lv_obj_t *s_det_ts_dot = NULL;
static lv_obj_t *s_det_ts_lbl = NULL;

/* Critically-damped spring & animation state */
static float s_disp_val = 0.0f;
static float s_vel_val = 0.0f;
static float s_disp_frac = 0.0f;
static float s_vel_frac = 0.0f;
static float s_cur_r = 120.0f, s_cur_g = 184.0f, s_cur_b = 200.0f;
static bool s_scale_is_prefill = false;
static float s_last_peak = 0.0f;
static float s_peak_flash = 0.0f;
static int64_t s_last_anim_us = 0;

/* Dirty-tracking caches so idle frames write ZERO bytes to PSRAM */
static int32_t s_prev_arc_val = -1;
static uint32_t s_prev_active_rgb = 0xFFFFFFFFU;
static int s_prev_needle_x0 = -999, s_prev_needle_y0 = -999;
static int s_prev_needle_x1 = -999, s_prev_needle_y1 = -999;
static bool s_prev_needle_hidden = false;
static bool s_prev_needle_idle = false;
static int s_prev_peak_x0 = -999, s_prev_peak_y0 = -999;
static bool s_prev_peak_hidden = true;
static bool s_prev_peak_flash = false;
static uint32_t s_prev_conn_dot_rgb = 0xFFFFFFFFU;
static uint32_t s_prev_val_rgb = 0xFFFFFFFFU;
static uint32_t s_prev_badge_txt_rgb = 0xFFFFFFFFU;
static int s_prev_pf_pct = -1;
static bool s_prev_pf_hidden = true;
static int s_prev_foot_mode = -1;
static int s_prev_det_mem_pct = -1;
static uint32_t s_prev_det_wifi_rgb = 0xFFFFFFFFU;
static uint32_t s_prev_det_ts_rgb = 0xFFFFFFFFU;

/* Touch gesture & debounce state */
static bool s_touch_down = false;
static bool s_long_press_fired = false;
static int64_t s_touch_down_us = 0;
static int64_t s_touch_last_seen_us = 0;
static int16_t s_touch_start_x = 0;
static int16_t s_touch_last_x = 0;

/* ============================================================================
 * Helpers
 * ========================================================================== */

static float clampf(float x, float lo, float hi) {
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static float deg_to_rad(float deg) {
    return deg * (float)(M_PI / 180.0);
}

static uint32_t pack_rgb(uint8_t r, uint8_t g, uint8_t b) {
    /* Quantize to RGB565 resolution so tiny sub-LSB floats don't re-dirty widgets */
    return (((uint32_t)(r & 0xF8U)) << 16) | (((uint32_t)(g & 0xFCU)) << 8) | (uint32_t)(b & 0xF8U);
}

static void set_label_if_changed(lv_obj_t *lbl, const char *text) {
    const char *cur = lv_label_get_text(lbl);
    if (!cur || strcmp(cur, text) != 0) {
        lv_label_set_text(lbl, text);
    }
}

static float value_to_frac(float val, const float *ticks, int count) {
    if (val <= ticks[0]) return 0.0f;
    int last = count - 1;
    if (val >= ticks[last]) return 1.0f;
    for (int i = 0; i < last; i++) {
        if (val >= ticks[i] && val <= ticks[i + 1]) {
            float seg = (val - ticks[i]) / (ticks[i + 1] - ticks[i]);
            return ((float)i + seg) / (float)last;
        }
    }
    return 0.0f;
}

static void format_compact_tokens(uint64_t toks, char *buf, size_t sz) {
    if (toks >= 1000000ULL) {
        snprintf(buf, sz, "%.2fM", (double)toks / 1000000.0);
    } else if (toks >= 1000ULL) {
        snprintf(buf, sz, "%.1fk", (double)toks / 1000.0);
    } else {
        snprintf(buf, sz, "%llu", (unsigned long long)toks);
    }
}

static void format_uptime(uint64_t secs, char *buf, size_t sz) {
    uint64_t days = secs / 86400ULL;
    uint64_t hrs  = (secs % 86400ULL) / 3600ULL;
    uint64_t mins = (secs % 3600ULL) / 60ULL;
    if (days > 0) {
        snprintf(buf, sz, "%llud %lluh", (unsigned long long)days, (unsigned long long)hrs);
    } else if (hrs > 0) {
        snprintf(buf, sz, "%lluh %llum", (unsigned long long)hrs, (unsigned long long)mins);
    } else {
        snprintf(buf, sz, "%llum", (unsigned long long)mins);
    }
}

static void format_tps_short(float tps, char *buf, size_t sz) {
    if (tps >= 1000.0f) {
        snprintf(buf, sz, "%.1fk", (double)tps / 1000.0);
    } else if (tps >= 100.0f) {
        snprintf(buf, sz, "%.0f", (double)tps);
    } else {
        snprintf(buf, sz, "%.1f", (double)tps);
    }
}

static void layout_ticks(bool prefill_mode) {
    s_scale_is_prefill = prefill_mode;
    const char *const *labels = prefill_mode ? OOKLA_PREFILL_LABELS : OOKLA_DECODE_LABELS;
    int count = prefill_mode ? NUM_PREFILL_TICKS : NUM_DECODE_TICKS;

    for (int i = 0; i < 8; i++) {
        if (i >= count) {
            lv_obj_add_flag(s_tick_lines[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_tick_labels[i], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        lv_obj_remove_flag(s_tick_lines[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_tick_labels[i], LV_OBJ_FLAG_HIDDEN);

        float frac = (float)i / (float)(count - 1);
        float a = deg_to_rad((float)START_DEG + frac * (float)SWEEP_DEG);
        float ca = cosf(a), sa = sinf(a);

        s_tick_pts[i][0].x = (lv_value_precise_t)(CX + ca * (ARC_R - 16));
        s_tick_pts[i][0].y = (lv_value_precise_t)(ARC_CY + sa * (ARC_R - 16));
        s_tick_pts[i][1].x = (lv_value_precise_t)(CX + ca * (ARC_R - 25));
        s_tick_pts[i][1].y = (lv_value_precise_t)(ARC_CY + sa * (ARC_R - 25));
        lv_line_set_points(s_tick_lines[i], s_tick_pts[i], 2);

        lv_label_set_text(s_tick_labels[i], labels[i]);
        lv_obj_update_layout(s_tick_labels[i]);
        int32_t lw = lv_obj_get_width(s_tick_labels[i]);
        int32_t lh = lv_obj_get_height(s_tick_labels[i]);
        int32_t lx = (int32_t)(CX + ca * (ARC_R - 44)) - lw / 2;
        int32_t ly = (int32_t)(ARC_CY + sa * (ARC_R - 44)) - lh / 2;
        lv_obj_set_pos(s_tick_labels[i], lx, ly);
    }
}

static void show_toast(const char *msg) {
    if (!s_toast_lbl) return;
    set_label_if_changed(s_toast_lbl, msg);
    lv_obj_remove_flag(s_toast_lbl, LV_OBJ_FLAG_HIDDEN);
    s_toast_until_us = esp_timer_get_time() + 1300LL * 1000LL;
}

static void switch_page(int target, bool slide_right) {
    int64_t now = esp_timer_get_time();
    if (now < s_page_cooldown_us) return;
    if (target == s_active_page) return;
    s_active_page = target;
    s_page_cooldown_us = now + 380000LL; /* block re-trigger during 280 ms slide */
    lv_obj_t *dst = (target == 0) ? s_scr_gauge : s_scr_details;
    lv_screen_load_anim_t anim = slide_right
                                     ? LV_SCR_LOAD_ANIM_MOVE_RIGHT
                                     : LV_SCR_LOAD_ANIM_MOVE_LEFT;
    ESP_LOGI(TAG, "Slide -> %s", target == 0 ? "GAUGE" : "DETAILS");
    lv_screen_load_anim(dst, anim, 280, 0, false);
}

/* ============================================================================
 * LVGL Bounce-Frame-Synced Flush & Debounced Touch Input
 * ========================================================================== */

static bool IRAM_ATTR vsync_cb(void *ctx) {
    (void)ctx;
    BaseType_t woken = pdFALSE;
    if (s_vsync_sem) {
        xSemaphoreGiveFromISR(s_vsync_sem, &woken);
    }
    return woken == pdTRUE;
}

static void lvgl_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map) {
    (void)area;
    if (lv_display_flush_is_last(disp)) {
        /* Clear any stale frame-done token so we wait for the ACTUAL next VSYNC flip */
        xSemaphoreTake(s_vsync_sem, 0);
        esp_lcd_panel_draw_bitmap(s_panel, 0, 0, BOARD_TFT_WIDTH, BOARD_TFT_HEIGHT, px_map);
        xSemaphoreTake(s_vsync_sem, pdMS_TO_TICKS(50));
    }
    lv_display_flush_ready(disp);
}

static void poll_touch_gestures(int64_t now) {
    board_touch_point_t pt;
    bool pressed = board_trgb_read_touch(&pt);

    if (pressed) {
        s_touch_last_seen_us = now;
        if (!s_touch_down) {
            s_touch_down = true;
            s_long_press_fired = false;
            s_touch_down_us = now;
            s_touch_start_x = (int16_t)pt.x;
            s_touch_last_x = (int16_t)pt.x;
            ESP_LOGI(TAG, "Touch down (%u, %u)", (unsigned)pt.x, (unsigned)pt.y);
        } else {
            s_touch_last_x = (int16_t)pt.x;
            if (!s_long_press_fired && (now - s_touch_down_us) > 650000LL &&
                abs(s_touch_last_x - s_touch_start_x) < 35) {
                s_long_press_fired = true;
                s_bl_idx = (s_bl_idx + 1) % 3;
                board_trgb_set_brightness(s_bl_levels[s_bl_idx]);
                show_toast(s_bl_names[s_bl_idx]);
                ESP_LOGI(TAG, "Long-press -> %s (step %u)", s_bl_names[s_bl_idx], s_bl_levels[s_bl_idx]);
            }
        }
    } else if (s_touch_down && (now - s_touch_last_seen_us) >= 60000LL) {
        /* Require 60 ms continuous release to reject capacitive contact bounce */
        s_touch_down = false;
        if (!s_long_press_fired) {
            int dx = s_touch_last_x - s_touch_start_x;
            ESP_LOGI(TAG, "Touch up (dx=%d, page=%d)", dx, s_active_page);
            if (dx < -45) {
                switch_page(1, false);
            } else if (dx > 45) {
                switch_page(0, true);
            } else {
                switch_page(s_active_page == 0 ? 1 : 0, s_active_page == 1);
            }
        }
    }
}

/* ============================================================================
 * Build Screen 1: Ookla Speedometer (480x480 full circle)
 * ========================================================================== */

static void build_gauge_screen(void) {
    s_scr_gauge = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr_gauge, COL_BG, 0);
    lv_obj_set_style_bg_opa(s_scr_gauge, LV_OPA_COVER, 0);
    lv_obj_clear_flag(s_scr_gauge, LV_OBJ_FLAG_SCROLLABLE);

    /* Outer slim horseshoe arc (R=200, 14px stroke, centered at 240, 236) */
    s_arc = lv_arc_create(s_scr_gauge);
    lv_obj_set_size(s_arc, (ARC_R + ARC_W / 2) * 2, (ARC_R + ARC_W / 2) * 2);
    lv_obj_set_pos(s_arc, CX - (ARC_R + ARC_W / 2), ARC_CY - (ARC_R + ARC_W / 2));
    lv_arc_set_bg_angles(s_arc, START_DEG, END_DEG);
    lv_arc_set_range(s_arc, 0, ARC_RANGE_MAX);
    lv_arc_set_value(s_arc, 0);
    lv_obj_remove_style(s_arc, NULL, LV_PART_KNOB);
    lv_obj_clear_flag(s_arc, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_set_style_arc_color(s_arc, COL_TRACK, LV_PART_MAIN);
    lv_obj_set_style_arc_width(s_arc, ARC_W, LV_PART_MAIN);
    lv_obj_set_style_arc_rounded(s_arc, true, LV_PART_MAIN);

    lv_obj_set_style_arc_color(s_arc, COL_CYAN, LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(s_arc, ARC_W, LV_PART_INDICATOR);
    lv_obj_set_style_arc_rounded(s_arc, true, LV_PART_INDICATOR);

    /* Tick marks + labels inside arc */
    for (int i = 0; i < 8; i++) {
        s_tick_lines[i] = lv_line_create(s_scr_gauge);
        lv_obj_set_style_line_color(s_tick_lines[i], lv_color_hex(0x475569), 0);
        lv_obj_set_style_line_width(s_tick_lines[i], 2, 0);
        lv_obj_set_style_line_rounded(s_tick_lines[i], true, 0);

        s_tick_labels[i] = lv_label_create(s_scr_gauge);
        lv_obj_set_style_text_color(s_tick_labels[i], COL_TEXT_MUTED, 0);
        lv_obj_set_style_text_font(s_tick_labels[i], &lv_font_montserrat_14, 0);
    }

    /* Peak outer tick marker + "PK" */
    s_peak_line = lv_line_create(s_scr_gauge);
    lv_obj_set_style_line_color(s_peak_line, lv_color_hex(0x67E8F9), 0);
    lv_obj_set_style_line_width(s_peak_line, 3, 0);
    lv_obj_set_style_line_rounded(s_peak_line, true, 0);
    lv_obj_add_flag(s_peak_line, LV_OBJ_FLAG_HIDDEN);

    s_peak_lbl = lv_label_create(s_scr_gauge);
    lv_label_set_text(s_peak_lbl, "PK");
    lv_obj_set_style_text_color(s_peak_lbl, lv_color_hex(0x7DD3FC), 0);
    lv_obj_set_style_text_font(s_peak_lbl, &lv_font_montserrat_12, 0);
    lv_obj_add_flag(s_peak_lbl, LV_OBJ_FLAG_HIDDEN);

    /* Perimeter pointer needle (r = 172..204, clear of center digits) */
    s_needle_line = lv_line_create(s_scr_gauge);
    lv_obj_set_style_line_color(s_needle_line, COL_TEXT_MAIN, 0);
    lv_obj_set_style_line_width(s_needle_line, 5, 0);
    lv_obj_set_style_line_rounded(s_needle_line, true, 0);

    layout_ticks(false);

    /* Row A: Compact connectivity pill [● WiFi | TS] at y=115 */
    s_conn_pill = lv_obj_create(s_scr_gauge);
    lv_obj_set_size(s_conn_pill, 108, 26);
    lv_obj_align(s_conn_pill, LV_ALIGN_TOP_MID, 0, 115);
    lv_obj_set_style_bg_color(s_conn_pill, lv_color_hex(0x131C30), 0);
    lv_obj_set_style_bg_opa(s_conn_pill, LV_OPA_90, 0);
    lv_obj_set_style_border_color(s_conn_pill, COL_CARD_BORDER, 0);
    lv_obj_set_style_border_width(s_conn_pill, 1, 0);
    lv_obj_set_style_radius(s_conn_pill, 13, 0);
    lv_obj_set_style_pad_all(s_conn_pill, 0, 0);
    lv_obj_clear_flag(s_conn_pill, LV_OBJ_FLAG_SCROLLABLE);

    s_conn_dot = lv_obj_create(s_conn_pill);
    lv_obj_set_size(s_conn_dot, 7, 7);
    lv_obj_align(s_conn_dot, LV_ALIGN_LEFT_MID, 14, 0);
    lv_obj_set_style_bg_color(s_conn_dot, COL_AMBER, 0);
    lv_obj_set_style_border_width(s_conn_dot, 0, 0);
    lv_obj_set_style_radius(s_conn_dot, LV_RADIUS_CIRCLE, 0);

    s_conn_lbl = lv_label_create(s_conn_pill);
    lv_label_set_text(s_conn_lbl, "WiFi | TS");
    lv_obj_set_style_text_color(s_conn_lbl, lv_color_hex(0xCBD5E1), 0);
    lv_obj_set_style_text_font(s_conn_lbl, &lv_font_montserrat_12, 0);
    lv_obj_align(s_conn_lbl, LV_ALIGN_LEFT_MID, 28, 0);

    /* Row B: Model name on its own spacious line (y=154) */
    s_model_lbl = lv_label_create(s_scr_gauge);
    lv_label_set_text(s_model_lbl, "oMLX | booting");
    lv_label_set_long_mode(s_model_lbl, LV_LABEL_LONG_DOT);
    lv_obj_set_width(s_model_lbl, 240);
    lv_obj_set_style_text_align(s_model_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(s_model_lbl, COL_TEXT_MUTED, 0);
    lv_obj_set_style_text_font(s_model_lbl, &lv_font_montserrat_16, 0);
    lv_obj_align(s_model_lbl, LV_ALIGN_TOP_MID, 0, 154);

    /* Row C: Hero speed readout (y=198) */
    s_val_lbl = lv_label_create(s_scr_gauge);
    lv_label_set_text(s_val_lbl, "--");
    lv_obj_set_style_text_color(s_val_lbl, COL_TEXT_MAIN, 0);
    lv_obj_set_style_text_font(s_val_lbl, &lv_font_montserrat_48, 0);
    lv_obj_align(s_val_lbl, LV_ALIGN_TOP_MID, 0, 198);

    s_unit_lbl = lv_label_create(s_scr_gauge);
    lv_label_set_text(s_unit_lbl, "tok/s");
    lv_obj_set_style_text_color(s_unit_lbl, COL_TEXT_MUTED, 0);
    lv_obj_set_style_text_font(s_unit_lbl, &lv_font_montserrat_16, 0);
    lv_obj_align(s_unit_lbl, LV_ALIGN_TOP_MID, 0, 258);

    /* Row D: Status badge pill (y=290) */
    s_badge_pill = lv_obj_create(s_scr_gauge);
    lv_obj_set_size(s_badge_pill, LV_SIZE_CONTENT, 26);
    lv_obj_align(s_badge_pill, LV_ALIGN_TOP_MID, 0, 290);
    lv_obj_set_style_bg_color(s_badge_pill, lv_color_hex(0x132638), 0);
    lv_obj_set_style_bg_opa(s_badge_pill, LV_OPA_80, 0);
    lv_obj_set_style_border_color(s_badge_pill, COL_CYAN, 0);
    lv_obj_set_style_border_width(s_badge_pill, 1, 0);
    lv_obj_set_style_radius(s_badge_pill, 13, 0);
    lv_obj_set_style_pad_hor(s_badge_pill, 14, 0);
    lv_obj_set_style_pad_ver(s_badge_pill, 4, 0);
    lv_obj_clear_flag(s_badge_pill, LV_OBJ_FLAG_SCROLLABLE);

    s_badge_lbl = lv_label_create(s_badge_pill);
    lv_label_set_text(s_badge_lbl, "CONNECTING");
    lv_obj_set_style_text_color(s_badge_lbl, COL_CYAN, 0);
    lv_obj_set_style_text_font(s_badge_lbl, &lv_font_montserrat_12, 0);
    lv_obj_center(s_badge_lbl);

    /* Prefill progress bar + ETA caption */
    s_pf_bar = lv_bar_create(s_scr_gauge);
    lv_obj_set_size(s_pf_bar, 168, 6);
    lv_obj_align(s_pf_bar, LV_ALIGN_TOP_MID, 0, 326);
    lv_bar_set_range(s_pf_bar, 0, 100);
    lv_bar_set_value(s_pf_bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_pf_bar, COL_TRACK, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_pf_bar, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_radius(s_pf_bar, 3, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_pf_bar, COL_PINK, LV_PART_INDICATOR);
    lv_obj_set_style_radius(s_pf_bar, 3, LV_PART_INDICATOR);
    lv_obj_add_flag(s_pf_bar, LV_OBJ_FLAG_HIDDEN);

    s_pf_lbl = lv_label_create(s_scr_gauge);
    lv_label_set_text(s_pf_lbl, "");
    lv_obj_set_style_text_color(s_pf_lbl, COL_TEXT_MUTED, 0);
    lv_obj_set_style_text_font(s_pf_lbl, &lv_font_montserrat_12, 0);
    lv_obj_align(s_pf_lbl, LV_ALIGN_TOP_MID, 0, 336);
    lv_obj_add_flag(s_pf_lbl, LV_OBJ_FLAG_HIDDEN);

    /* Generous 3-column bottom metrics at y=376..415 */
    const int x_offs[3] = {-98, 0, 98};
    for (int i = 0; i < 3; i++) {
        s_foot_k[i] = lv_label_create(s_scr_gauge);
        lv_label_set_text(s_foot_k[i], i == 0 ? "AVG" : (i == 1 ? "PEAK" : "CACHE"));
        lv_obj_set_style_text_color(s_foot_k[i], COL_TEXT_MUTED, 0);
        lv_obj_set_style_text_font(s_foot_k[i], &lv_font_montserrat_12, 0);
        lv_obj_align(s_foot_k[i], LV_ALIGN_TOP_MID, x_offs[i], 376);

        s_foot_v[i] = lv_label_create(s_scr_gauge);
        lv_label_set_text(s_foot_v[i], "--");
        lv_obj_set_style_text_color(s_foot_v[i], COL_TEXT_MAIN, 0);
        lv_obj_set_style_text_font(s_foot_v[i], &lv_font_montserrat_20, 0);
        lv_obj_align(s_foot_v[i], LV_ALIGN_TOP_MID, x_offs[i], 393);

        if (i < 2) {
            lv_obj_t *div = lv_obj_create(s_scr_gauge);
            lv_obj_set_size(div, 1, 30);
            lv_obj_align(div, LV_ALIGN_TOP_MID, x_offs[i] + 49, 381);
            lv_obj_set_style_bg_color(div, COL_CARD_BORDER, 0);
            lv_obj_set_style_border_width(div, 0, 0);
        }
    }

    /* Page dots at y=442 */
    s_dot_g0 = lv_obj_create(s_scr_gauge);
    lv_obj_set_size(s_dot_g0, 8, 8);
    lv_obj_align(s_dot_g0, LV_ALIGN_TOP_MID, -9, 442);
    lv_obj_set_style_bg_color(s_dot_g0, COL_CYAN, 0);
    lv_obj_set_style_border_width(s_dot_g0, 0, 0);
    lv_obj_set_style_radius(s_dot_g0, LV_RADIUS_CIRCLE, 0);

    s_dot_g1 = lv_obj_create(s_scr_gauge);
    lv_obj_set_size(s_dot_g1, 8, 8);
    lv_obj_align(s_dot_g1, LV_ALIGN_TOP_MID, 9, 442);
    lv_obj_set_style_bg_color(s_dot_g1, lv_color_hex(0x334155), 0);
    lv_obj_set_style_border_width(s_dot_g1, 0, 0);
    lv_obj_set_style_radius(s_dot_g1, LV_RADIUS_CIRCLE, 0);
}

/* ============================================================================
 * Build Screen 2: oMLX | DETAILS
 * ========================================================================== */

static lv_obj_t *make_card(lv_obj_t *parent, int x, int y, int w, int h) {
    lv_obj_t *c = lv_obj_create(parent);
    lv_obj_set_pos(c, x, y);
    lv_obj_set_size(c, w, h);
    lv_obj_set_style_bg_color(c, COL_CARD, 0);
    lv_obj_set_style_bg_opa(c, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(c, COL_CARD_BORDER, 0);
    lv_obj_set_style_border_width(c, 1, 0);
    lv_obj_set_style_radius(c, 14, 0);
    lv_obj_set_style_pad_all(c, 0, 0);
    lv_obj_clear_flag(c, LV_OBJ_FLAG_SCROLLABLE);
    return c;
}

static lv_obj_t *make_stat_tile(lv_obj_t *parent, int x, int y, const char *title, lv_color_t val_col) {
    lv_obj_t *card = make_card(parent, x, y, 152, 68);
    lv_obj_t *k = lv_label_create(card);
    lv_label_set_text(k, title);
    lv_obj_set_style_text_color(k, COL_TEXT_MUTED, 0);
    lv_obj_set_style_text_font(k, &lv_font_montserrat_12, 0);
    lv_obj_set_pos(k, 14, 11);

    lv_obj_t *v = lv_label_create(card);
    lv_label_set_text(v, "--");
    lv_obj_set_style_text_color(v, val_col, 0);
    lv_obj_set_style_text_font(v, &lv_font_montserrat_20, 0);
    lv_obj_set_pos(v, 14, 32);
    return v;
}

static void build_details_screen(void) {
    s_scr_details = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr_details, COL_BG, 0);
    lv_obj_set_style_bg_opa(s_scr_details, LV_OPA_COVER, 0);
    lv_obj_clear_flag(s_scr_details, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *hdr = lv_label_create(s_scr_details);
    lv_label_set_text(hdr, "oMLX  |  DETAILS");
    lv_obj_set_style_text_color(hdr, COL_CYAN, 0);
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_14, 0);
    lv_obj_align(hdr, LV_ALIGN_TOP_MID, 0, 62);

    /* Card 1: Loaded model + memory bar */
    lv_obj_t *c1 = make_card(s_scr_details, 80, 102, 320, 78);
    s_det_model_lbl = lv_label_create(c1);
    lv_label_set_text(s_det_model_lbl, "No model loaded");
    lv_label_set_long_mode(s_det_model_lbl, LV_LABEL_LONG_DOT);
    lv_obj_set_width(s_det_model_lbl, 185);
    lv_obj_set_style_text_color(s_det_model_lbl, COL_TEXT_MAIN, 0);
    lv_obj_set_style_text_font(s_det_model_lbl, &lv_font_montserrat_16, 0);
    lv_obj_set_pos(s_det_model_lbl, 16, 16);

    s_det_mem_lbl = lv_label_create(c1);
    lv_label_set_text(s_det_mem_lbl, "-- GB");
    lv_obj_set_style_text_color(s_det_mem_lbl, COL_TEXT_MUTED, 0);
    lv_obj_set_style_text_font(s_det_mem_lbl, &lv_font_montserrat_14, 0);
    lv_obj_align(s_det_mem_lbl, LV_ALIGN_TOP_RIGHT, -16, 18);

    s_det_mem_bar = lv_bar_create(c1);
    lv_obj_set_size(s_det_mem_bar, 288, 9);
    lv_obj_set_pos(s_det_mem_bar, 16, 52);
    lv_bar_set_range(s_det_mem_bar, 0, 100);
    lv_bar_set_value(s_det_mem_bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_det_mem_bar, COL_TRACK, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_det_mem_bar, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_radius(s_det_mem_bar, 4, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_det_mem_bar, COL_CYAN, LV_PART_INDICATOR);
    lv_obj_set_style_radius(s_det_mem_bar, 4, LV_PART_INDICATOR);

    /* 2x2 Telemetry Grid */
    s_det_tok_lbl   = make_stat_tile(s_scr_details, 80,  194, "SESSION TOK", COL_TEXT_MAIN);
    s_det_cache_lbl = make_stat_tile(s_scr_details, 248, 194, "CACHE HIT",   COL_CYAN);
    s_det_pf_lbl    = make_stat_tile(s_scr_details, 80,  276, "AVG PREFILL", COL_MAGENTA);
    s_det_up_lbl    = make_stat_tile(s_scr_details, 248, 276, "UPTIME",      COL_TEXT_MAIN);

    /* Connection Strip */
    lv_obj_t *c3 = make_card(s_scr_details, 96, 360, 288, 62);
    s_det_wifi_dot = lv_obj_create(c3);
    lv_obj_set_size(s_det_wifi_dot, 8, 8);
    lv_obj_set_pos(s_det_wifi_dot, 16, 15);
    lv_obj_set_style_bg_color(s_det_wifi_dot, COL_AMBER, 0);
    lv_obj_set_style_border_width(s_det_wifi_dot, 0, 0);
    lv_obj_set_style_radius(s_det_wifi_dot, LV_RADIUS_CIRCLE, 0);

    s_det_wifi_lbl = lv_label_create(c3);
    lv_label_set_text(s_det_wifi_lbl, "Wi-Fi: scanning...");
    lv_label_set_long_mode(s_det_wifi_lbl, LV_LABEL_LONG_DOT);
    lv_obj_set_width(s_det_wifi_lbl, 246);
    lv_obj_set_style_text_color(s_det_wifi_lbl, lv_color_hex(0xE2E8F0), 0);
    lv_obj_set_style_text_font(s_det_wifi_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_pos(s_det_wifi_lbl, 32, 11);

    s_det_ts_dot = lv_obj_create(c3);
    lv_obj_set_size(s_det_ts_dot, 8, 8);
    lv_obj_set_pos(s_det_ts_dot, 16, 39);
    lv_obj_set_style_bg_color(s_det_ts_dot, COL_AMBER, 0);
    lv_obj_set_style_border_width(s_det_ts_dot, 0, 0);
    lv_obj_set_style_radius(s_det_ts_dot, LV_RADIUS_CIRCLE, 0);

    s_det_ts_lbl = lv_label_create(c3);
    lv_label_set_text(s_det_ts_lbl, "TS: waiting...");
    lv_label_set_long_mode(s_det_ts_lbl, LV_LABEL_LONG_DOT);
    lv_obj_set_width(s_det_ts_lbl, 246);
    lv_obj_set_style_text_color(s_det_ts_lbl, lv_color_hex(0xE2E8F0), 0);
    lv_obj_set_style_text_font(s_det_ts_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_pos(s_det_ts_lbl, 32, 35);

    /* Page dots at y=442 */
    lv_obj_t *d0 = lv_obj_create(s_scr_details);
    lv_obj_set_size(d0, 8, 8);
    lv_obj_align(d0, LV_ALIGN_TOP_MID, -9, 442);
    lv_obj_set_style_bg_color(d0, lv_color_hex(0x334155), 0);
    lv_obj_set_style_border_width(d0, 0, 0);
    lv_obj_set_style_radius(d0, LV_RADIUS_CIRCLE, 0);

    lv_obj_t *d1 = lv_obj_create(s_scr_details);
    lv_obj_set_size(d1, 8, 8);
    lv_obj_align(d1, LV_ALIGN_TOP_MID, 9, 442);
    lv_obj_set_style_bg_color(d1, COL_CYAN, 0);
    lv_obj_set_style_border_width(d1, 0, 0);
    lv_obj_set_style_radius(d1, LV_RADIUS_CIRCLE, 0);

    /* Global brightness toast on top layer */
    s_toast_lbl = lv_label_create(lv_layer_top());
    lv_label_set_text(s_toast_lbl, "");
    lv_obj_set_style_bg_color(s_toast_lbl, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_bg_opa(s_toast_lbl, LV_OPA_90, 0);
    lv_obj_set_style_text_color(s_toast_lbl, COL_TEXT_MAIN, 0);
    lv_obj_set_style_text_font(s_toast_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_pad_hor(s_toast_lbl, 14, 0);
    lv_obj_set_style_pad_ver(s_toast_lbl, 6, 0);
    lv_obj_set_style_radius(s_toast_lbl, 12, 0);
    lv_obj_align(s_toast_lbl, LV_ALIGN_TOP_MID, 0, 62);
    lv_obj_add_flag(s_toast_lbl, LV_OBJ_FLAG_HIDDEN);
}

/* ============================================================================
 * Dirty-Checked 60 FPS Animation + Data Refresh Step
 * ========================================================================== */

static void update_ui_from_snapshot(const omlx_snapshot_t *snap, int64_t now_us) {
    float dt = (s_last_anim_us > 0) ? (float)(now_us - s_last_anim_us) / 1000000.0f : 0.016f;
    if (dt > 0.05f) dt = 0.05f;
    if (dt < 0.001f) dt = 0.001f;
    s_last_anim_us = now_us;

    if (s_toast_until_us > 0 && now_us >= s_toast_until_us) {
        s_toast_until_us = 0;
        lv_obj_add_flag(s_toast_lbl, LV_OBJ_FLAG_HIDDEN);
    }

    bool is_pf   = (snap->state == OMLX_UI_PREFILLING);
    bool is_gen  = (snap->state == OMLX_UI_GENERATING);
    bool is_idle = (snap->state == OMLX_UI_IDLE);
    bool is_warn = (snap->state == OMLX_UI_RECONNECTING || snap->state == OMLX_UI_BOOT_WIFI ||
                    snap->state == OMLX_UI_BOOT_TAILSCALE || snap->state == OMLX_UI_CONNECTING ||
                    snap->state == OMLX_UI_SETUP_NEEDED);
    bool is_err  = (snap->state == OMLX_UI_AUTH_ERROR || snap->state == OMLX_UI_TS_AUTH_ERROR);

    if (is_pf != s_scale_is_prefill) {
        layout_ticks(is_pf);
    }

    float target_val = 0.0f;
    if (is_pf) {
        target_val = snap->live_prefill_tps;
    } else if (is_gen) {
        target_val = snap->live_decode_tps;
    } else if (is_idle) {
        target_val = snap->session_avg_decode_tps > 0.0f
                         ? snap->session_avg_decode_tps
                         : snap->alltime_avg_decode_tps;
    }

    const float *ticks = is_pf ? OOKLA_PREFILL_TICKS : OOKLA_DECODE_TICKS;
    int tcount = is_pf ? NUM_PREFILL_TICKS : NUM_DECODE_TICKS;
    float target_frac = value_to_frac(target_val, ticks, tcount);

    /* Critically-damped spring with snap-to-target deadband when settled */
    const float omega = 9.0f;
    if (fabsf(target_val - s_disp_val) < 0.03f && fabsf(s_vel_val) < 0.05f) {
        s_disp_val = target_val;
        s_vel_val = 0.0f;
    } else {
        float acc_v = (target_val - s_disp_val) * omega * omega - 2.0f * omega * s_vel_val;
        s_vel_val += acc_v * dt;
        s_disp_val = fmaxf(0.0f, s_disp_val + s_vel_val * dt);
    }

    if (fabsf(target_frac - s_disp_frac) < 0.0005f && fabsf(s_vel_frac) < 0.001f) {
        s_disp_frac = target_frac;
        s_vel_frac = 0.0f;
    } else {
        float acc_f = (target_frac - s_disp_frac) * omega * omega - 2.0f * omega * s_vel_frac;
        s_vel_frac += acc_f * dt;
        s_disp_frac = clampf(s_disp_frac + s_vel_frac * dt, 0.0f, 1.0f);
    }

    /* Smooth RGB color morph with snap deadband */
    float tr = 120.0f, tg = 184.0f, tb = 200.0f;
    if (is_gen) {
        tr = 0.0f; tg = 232.0f; tb = 236.0f;
    } else if (is_pf) {
        tr = 236.0f; tg = 64.0f; tb = 152.0f;
    } else if (is_err) {
        tr = 239.0f; tg = 68.0f; tb = 68.0f;
    } else if (is_warn) {
        tr = 245.0f; tg = 158.0f; tb = 11.0f;
    }
    if (fabsf(tr - s_cur_r) < 1.0f && fabsf(tg - s_cur_g) < 1.0f && fabsf(tb - s_cur_b) < 1.0f) {
        s_cur_r = tr; s_cur_g = tg; s_cur_b = tb;
    } else {
        float morph = 1.0f - expf(-dt * 6.5f);
        s_cur_r += (tr - s_cur_r) * morph;
        s_cur_g += (tg - s_cur_g) * morph;
        s_cur_b += (tb - s_cur_b) * morph;
    }

    uint8_t cr = (uint8_t)s_cur_r, cg = (uint8_t)s_cur_g, cb = (uint8_t)s_cur_b;
    lv_color_t active_col = lv_color_make(cr, cg, cb);
    uint32_t active_rgb = pack_rgb(cr, cg, cb);

    /* Update arc ONLY when integer value or quantized RGB565 color changed */
    int32_t arc_val = (int32_t)(s_disp_frac * (float)ARC_RANGE_MAX + 0.5f);
    if (arc_val != s_prev_arc_val) {
        s_prev_arc_val = arc_val;
        lv_arc_set_value(s_arc, arc_val);
    }
    if (active_rgb != s_prev_active_rgb) {
        s_prev_active_rgb = active_rgb;
        lv_obj_set_style_arc_color(s_arc, active_col, LV_PART_INDICATOR);
        lv_obj_set_style_border_color(s_badge_pill, active_col, 0);
        lv_obj_set_style_bg_color(s_dot_g0, active_col, 0);
    }

    /* Update needle ONLY when visibility/coords/idle style changed */
    bool hide_needle = (is_warn || is_err);
    if (hide_needle != s_prev_needle_hidden) {
        s_prev_needle_hidden = hide_needle;
        if (hide_needle) lv_obj_add_flag(s_needle_line, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_remove_flag(s_needle_line, LV_OBJ_FLAG_HIDDEN);
    }
    if (!hide_needle) {
        float na = deg_to_rad((float)START_DEG + s_disp_frac * (float)SWEEP_DEG);
        float ca = cosf(na), sa = sinf(na);
        int x0 = (int)(CX + ca * (ARC_R - 28) + 0.5f);
        int y0 = (int)(ARC_CY + sa * (ARC_R - 28) + 0.5f);
        int x1 = (int)(CX + ca * (ARC_R + 4) + 0.5f);
        int y1 = (int)(ARC_CY + sa * (ARC_R + 4) + 0.5f);
        if (x0 != s_prev_needle_x0 || y0 != s_prev_needle_y0 ||
            x1 != s_prev_needle_x1 || y1 != s_prev_needle_y1) {
            s_prev_needle_x0 = x0; s_prev_needle_y0 = y0;
            s_prev_needle_x1 = x1; s_prev_needle_y1 = y1;
            s_needle_pts[0].x = x0; s_needle_pts[0].y = y0;
            s_needle_pts[1].x = x1; s_needle_pts[1].y = y1;
            lv_line_set_points(s_needle_line, s_needle_pts, 2);
        }
        if (is_idle != s_prev_needle_idle) {
            s_prev_needle_idle = is_idle;
            lv_obj_set_style_line_color(s_needle_line, is_idle ? lv_color_hex(0xCBD5E1) : COL_TEXT_MAIN, 0);
        }
    }

    /* Peak marker ONLY when changed */
    bool show_peak = (!is_pf && !is_warn && !is_err && snap->session_peak_decode_tps > 1.0f);
    if (!show_peak) {
        if (!s_prev_peak_hidden) {
            s_prev_peak_hidden = true;
            lv_obj_add_flag(s_peak_line, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_peak_lbl, LV_OBJ_FLAG_HIDDEN);
        }
    } else {
        if (snap->session_peak_decode_tps > s_last_peak + 0.5f) {
            s_last_peak = snap->session_peak_decode_tps;
            s_peak_flash = 1.0f;
        }
        if (s_peak_flash > 0.0f) {
            s_peak_flash = fmaxf(0.0f, s_peak_flash - dt * 1.6f);
        }
        bool flash_on = (s_peak_flash > 0.2f);
        float pf = value_to_frac(snap->session_peak_decode_tps, OOKLA_DECODE_TICKS, NUM_DECODE_TICKS);
        float pa = deg_to_rad((float)START_DEG + pf * (float)SWEEP_DEG);
        float ca = cosf(pa), sa = sinf(pa);
        int px0 = (int)(CX + ca * (ARC_R - 11) + 0.5f);
        int py0 = (int)(ARC_CY + sa * (ARC_R - 11) + 0.5f);
        if (s_prev_peak_hidden || px0 != s_prev_peak_x0 || py0 != s_prev_peak_y0) {
            s_prev_peak_x0 = px0; s_prev_peak_y0 = py0;
            s_peak_pts[0].x = px0;
            s_peak_pts[0].y = py0;
            s_peak_pts[1].x = (int)(CX + ca * (ARC_R + 11) + 0.5f);
            s_peak_pts[1].y = (int)(ARC_CY + sa * (ARC_R + 11) + 0.5f);
            lv_line_set_points(s_peak_line, s_peak_pts, 2);
            lv_obj_set_pos(s_peak_lbl, (int32_t)(CX + ca * (ARC_R + 23)) - 9,
                           (int32_t)(ARC_CY + sa * (ARC_R + 23)) - 7);
        }
        if (s_prev_peak_hidden) {
            s_prev_peak_hidden = false;
            lv_obj_remove_flag(s_peak_line, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_peak_lbl, LV_OBJ_FLAG_HIDDEN);
        }
        if (flash_on != s_prev_peak_flash) {
            s_prev_peak_flash = flash_on;
            lv_obj_set_style_line_color(s_peak_line, flash_on ? COL_TEXT_MAIN : lv_color_hex(0x67E8F9), 0);
        }
    }

    /* Connectivity dot */
    uint32_t conn_rgb = (snap->wifi_connected && snap->ts_connected)
                            ? 0x22C55EU
                            : (is_err ? 0xEF4444U : 0xF59E0BU);
    if (conn_rgb != s_prev_conn_dot_rgb) {
        s_prev_conn_dot_rgb = conn_rgb;
        lv_obj_set_style_bg_color(s_conn_dot, lv_color_hex(conn_rgb), 0);
    }

    /* Model / status line */
    if (snap->state == OMLX_UI_SETUP_NEEDED) {
        set_label_if_changed(s_model_lbl, "Flash config/credentials.json");
    } else if (snap->state == OMLX_UI_BOOT_WIFI) {
        set_label_if_changed(s_model_lbl, "Scanning Wi-Fi...");
    } else if (snap->state == OMLX_UI_BOOT_TAILSCALE) {
        set_label_if_changed(s_model_lbl, "Joining Tailscale...");
    } else if (snap->state == OMLX_UI_CONNECTING) {
        set_label_if_changed(s_model_lbl, "Connecting oMLX...");
    } else if (snap->state == OMLX_UI_RECONNECTING) {
        set_label_if_changed(s_model_lbl, "oMLX | reconnecting");
    } else if (snap->state == OMLX_UI_AUTH_ERROR) {
        set_label_if_changed(s_model_lbl, "Check oMLX api_key");
    } else if (snap->state == OMLX_UI_TS_AUTH_ERROR) {
        set_label_if_changed(s_model_lbl, "Check Tailscale auth_key");
    } else if (snap->model_name[0] != '\0') {
        set_label_if_changed(s_model_lbl, snap->model_name);
    } else {
        set_label_if_changed(s_model_lbl, "oMLX | ready");
    }

    /* Center numeric readout + unit */
    char buf[80];
    uint32_t val_rgb = 0xF8FAFCU;
    if (is_warn || is_err) {
        set_label_if_changed(s_val_lbl, "--");
        val_rgb = is_err ? 0xEF4444U : 0xF59E0BU;
        set_label_if_changed(s_unit_lbl, "tok/s");
    } else if (is_pf) {
        snprintf(buf, sizeof(buf), "%.0f", (double)s_disp_val);
        set_label_if_changed(s_val_lbl, buf);
        set_label_if_changed(s_unit_lbl, "tok/s");
    } else {
        snprintf(buf, sizeof(buf), "%.1f", (double)s_disp_val);
        set_label_if_changed(s_val_lbl, buf);
        set_label_if_changed(s_unit_lbl, is_idle ? "AVG tok/s" : "tok/s");
    }
    if (val_rgb != s_prev_val_rgb) {
        s_prev_val_rgb = val_rgb;
        lv_obj_set_style_text_color(s_val_lbl, lv_color_hex(val_rgb), 0);
    }

    /* Status badge pill */
    if (is_gen) {
        if (snap->active_gen_slots > 1) {
            snprintf(buf, sizeof(buf), "GENERATING  x%u", (unsigned)snap->active_gen_slots);
            set_label_if_changed(s_badge_lbl, buf);
        } else {
            set_label_if_changed(s_badge_lbl, "GENERATING");
        }
    } else if (is_pf) {
        set_label_if_changed(s_badge_lbl, "PREFILLING");
    } else if (is_idle) {
        set_label_if_changed(s_badge_lbl, "IDLE | SESSION");
    } else if (snap->state == OMLX_UI_AUTH_ERROR) {
        set_label_if_changed(s_badge_lbl, "AUTH 401");
    } else if (snap->state == OMLX_UI_TS_AUTH_ERROR) {
        set_label_if_changed(s_badge_lbl, "TS AUTH ERR");
    } else if (snap->state == OMLX_UI_SETUP_NEEDED) {
        set_label_if_changed(s_badge_lbl, "SETUP NEEDED");
    } else {
        set_label_if_changed(s_badge_lbl, "CONNECTING");
    }
    uint32_t badge_txt_rgb = is_idle ? 0xCBD5E1U : active_rgb;
    if (badge_txt_rgb != s_prev_badge_txt_rgb) {
        s_prev_badge_txt_rgb = badge_txt_rgb;
        lv_obj_set_style_text_color(s_badge_lbl, is_idle ? lv_color_hex(0xCBD5E1) : active_col, 0);
    }

    /* Prefill ETA bar */
    bool show_pf = (is_pf && snap->prefill_total > 0);
    if (show_pf) {
        int pct = (int)((100ULL * snap->prefill_processed) / snap->prefill_total);
        if (pct > 100) pct = 100;
        if (pct != s_prev_pf_pct) {
            s_prev_pf_pct = pct;
            lv_bar_set_value(s_pf_bar, pct, LV_ANIM_OFF);
        }
        snprintf(buf, sizeof(buf), "%.1fk / %.1fk  ETA %.1fs",
                 (double)snap->prefill_processed / 1000.0,
                 (double)snap->prefill_total / 1000.0,
                 (double)snap->prefill_eta_s);
        set_label_if_changed(s_pf_lbl, buf);
        if (s_prev_pf_hidden) {
            s_prev_pf_hidden = false;
            lv_obj_remove_flag(s_pf_bar, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_pf_lbl, LV_OBJ_FLAG_HIDDEN);
        }
    } else if (!s_prev_pf_hidden) {
        s_prev_pf_hidden = true;
        lv_obj_add_flag(s_pf_bar, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_pf_lbl, LV_OBJ_FLAG_HIDDEN);
    }

    /* Footer 3 columns */
    int foot_mode = is_idle ? 0 : (is_pf ? 1 : 2);
    if (foot_mode != s_prev_foot_mode) {
        s_prev_foot_mode = foot_mode;
        if (foot_mode == 0) {
            set_label_if_changed(s_foot_k[0], "ALL-TIME");
            set_label_if_changed(s_foot_k[1], "PEAK");
            set_label_if_changed(s_foot_k[2], "REQ");
            lv_obj_set_style_text_color(s_foot_k[0], COL_TEXT_MUTED, 0);
            lv_obj_set_style_text_color(s_foot_k[1], COL_CYAN, 0);
            lv_obj_set_style_text_color(s_foot_k[2], COL_TEXT_MUTED, 0);
        } else if (foot_mode == 1) {
            set_label_if_changed(s_foot_k[0], "AVG DEC");
            set_label_if_changed(s_foot_k[1], "CACHE");
            set_label_if_changed(s_foot_k[2], "QUEUE");
            lv_obj_set_style_text_color(s_foot_k[0], COL_CYAN, 0);
            lv_obj_set_style_text_color(s_foot_k[1], COL_TEXT_MUTED, 0);
            lv_obj_set_style_text_color(s_foot_k[2], COL_TEXT_MUTED, 0);
        } else {
            set_label_if_changed(s_foot_k[0], "AVG");
            set_label_if_changed(s_foot_k[1], "PREFILL");
            set_label_if_changed(s_foot_k[2], "CACHE");
            lv_obj_set_style_text_color(s_foot_k[0], COL_TEXT_MUTED, 0);
            lv_obj_set_style_text_color(s_foot_k[1], COL_MAGENTA, 0);
            lv_obj_set_style_text_color(s_foot_k[2], COL_TEXT_MUTED, 0);
        }
    }

    char v0[16], v1[16], v2[16];
    if (foot_mode == 0) {
        format_tps_short(snap->alltime_avg_decode_tps, v0, sizeof(v0));
        if (snap->session_peak_decode_tps > 0.1f) {
            format_tps_short(snap->session_peak_decode_tps, v1, sizeof(v1));
        } else {
            snprintf(v1, sizeof(v1), "--");
        }
        snprintf(v2, sizeof(v2), "%lu", (unsigned long)snap->session_requests);
    } else if (foot_mode == 1) {
        format_tps_short(snap->session_avg_decode_tps, v0, sizeof(v0));
        snprintf(v1, sizeof(v1), "%.0f%%", (double)snap->cache_hit_pct);
        snprintf(v2, sizeof(v2), "%u", (unsigned)snap->queue_depth);
    } else {
        format_tps_short(snap->session_avg_decode_tps, v0, sizeof(v0));
        format_tps_short(snap->session_avg_prefill_tps, v1, sizeof(v1));
        snprintf(v2, sizeof(v2), "%.0f%%", (double)snap->cache_hit_pct);
    }
    set_label_if_changed(s_foot_v[0], v0);
    set_label_if_changed(s_foot_v[1], v1);
    set_label_if_changed(s_foot_v[2], v2);

    /* Details page updates (all dirty-checked) */
    set_label_if_changed(s_det_model_lbl, snap->model_name[0] ? snap->model_name : "No model loaded");
    int mem_pct = 0;
    if (snap->total_mem_gb > 0.1f) {
        snprintf(buf, sizeof(buf), "%.1f / %.0f GB", (double)snap->model_mem_gb, (double)snap->total_mem_gb);
        mem_pct = (int)clampf((snap->model_mem_gb / snap->total_mem_gb) * 100.0f, 0.0f, 100.0f);
    } else if (snap->model_mem_gb > 0.05f) {
        snprintf(buf, sizeof(buf), "%.1f GB", (double)snap->model_mem_gb);
        mem_pct = 50;
    } else {
        snprintf(buf, sizeof(buf), "-- GB");
        mem_pct = 0;
    }
    set_label_if_changed(s_det_mem_lbl, buf);
    if (mem_pct != s_prev_det_mem_pct) {
        s_prev_det_mem_pct = mem_pct;
        lv_bar_set_value(s_det_mem_bar, mem_pct, LV_ANIM_OFF);
    }

    format_compact_tokens(snap->session_total_tokens, buf, sizeof(buf));
    set_label_if_changed(s_det_tok_lbl, buf);

    snprintf(buf, sizeof(buf), "%.1f%%", (double)snap->cache_hit_pct);
    set_label_if_changed(s_det_cache_lbl, buf);

    format_tps_short(snap->session_avg_prefill_tps, buf, sizeof(buf));
    set_label_if_changed(s_det_pf_lbl, buf);

    format_uptime(snap->uptime_seconds, buf, sizeof(buf));
    set_label_if_changed(s_det_up_lbl, buf);

    uint32_t w_rgb = snap->wifi_connected ? 0x22C55EU : 0xF59E0BU;
    if (w_rgb != s_prev_det_wifi_rgb) {
        s_prev_det_wifi_rgb = w_rgb;
        lv_obj_set_style_bg_color(s_det_wifi_dot, lv_color_hex(w_rgb), 0);
    }
    if (snap->wifi_connected) {
        snprintf(buf, sizeof(buf), "Wi-Fi: %s  %d dBm", snap->wifi_ssid, (int)snap->wifi_rssi);
    } else {
        snprintf(buf, sizeof(buf), "Wi-Fi: %s", snap->wifi_ssid[0] ? snap->wifi_ssid : "scanning...");
    }
    set_label_if_changed(s_det_wifi_lbl, buf);

    uint32_t t_rgb = snap->ts_connected ? 0x22C55EU : (is_err ? 0xEF4444U : 0xF59E0BU);
    if (t_rgb != s_prev_det_ts_rgb) {
        s_prev_det_ts_rgb = t_rgb;
        lv_obj_set_style_bg_color(s_det_ts_dot, lv_color_hex(t_rgb), 0);
    }
    if (snap->ts_connected && snap->ts_vpn_ip[0]) {
        snprintf(buf, sizeof(buf), "TS: %s  %s", snap->ts_vpn_ip, snap->ts_direct ? "direct" : "DERP");
    } else if (snap->state == OMLX_UI_TS_AUTH_ERROR) {
        snprintf(buf, sizeof(buf), "TS: auth key invalid");
    } else {
        snprintf(buf, sizeof(buf), "TS: connecting...");
    }
    set_label_if_changed(s_det_ts_lbl, buf);
}

/* ============================================================================
 * Core 1 LVGL Render Loop
 * ========================================================================== */

static uint32_t lv_tick_cb(void) {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static void ui_task(void *arg) {
    (void)arg;
    lv_init();
    lv_tick_set_cb(lv_tick_cb);

    void *fb0 = NULL, *fb1 = NULL;
    ESP_ERROR_CHECK(board_trgb_get_framebuffers(&fb0, &fb1));
    ESP_LOGI(TAG, "LVGL double PSRAM FBs: fb0=%p fb1=%p", fb0, fb1);

    s_disp = lv_display_create(BOARD_TFT_WIDTH, BOARD_TFT_HEIGHT);
    lv_display_set_color_format(s_disp, LV_COLOR_FORMAT_RGB565);
    lv_display_set_buffers(s_disp, fb0, fb1,
                           BOARD_TFT_WIDTH * BOARD_TFT_HEIGHT * sizeof(uint16_t),
                           LV_DISPLAY_RENDER_MODE_DIRECT);
    lv_display_set_flush_cb(s_disp, lvgl_flush_cb);

    build_gauge_screen();
    build_details_screen();
    lv_screen_load(s_scr_gauge);

    lv_timer_handler();
    board_trgb_set_brightness(s_bl_levels[s_bl_idx]);
    ESP_LOGI(TAG, "Ookla UI active on Core 1 (touch=%s)", board_trgb_get_touch_name());

    omlx_snapshot_t snap;
    int64_t last_log_us = esp_timer_get_time();
    uint32_t loop_cnt = 0;

    while (1) {
        int64_t now_us = esp_timer_get_time();
        poll_touch_gestures(now_us);
        omlx_client_get_snapshot(&snap);
        update_ui_from_snapshot(&snap, now_us);

        lv_timer_handler();
        loop_cnt++;

        if (now_us - last_log_us >= 30000000LL) {
            float hz = (float)loop_cnt / ((float)(now_us - last_log_us) / 1000000.0f);
            ESP_LOGI(TAG, "UI %.1f Hz | SRAM free=%u (min=%u) | PSRAM free=%u",
                     (double)hz,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
            loop_cnt = 0;
            last_log_us = now_us;
        }

        vTaskDelay(pdMS_TO_TICKS(16));
    }
}

esp_err_t ui_ookla_start(esp_lcd_panel_handle_t panel) {
    if (!panel) return ESP_ERR_INVALID_ARG;
    s_panel = panel;
    s_vsync_sem = xSemaphoreCreateBinary();
    board_trgb_register_vsync_cb(vsync_cb, NULL);

    BaseType_t ok = xTaskCreatePinnedToCore(ui_task, "ui_ookla", 12288, NULL, 5, NULL, 1);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}
