#include "board_trgb_h583.h"
#include "credentials.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "omlx_client.h"
#include "ui_ookla.h"
#include "wifi_multi.h"

static const char *TAG = "app_main";

void app_main(void) {
    ESP_LOGI(TAG, "=== oMLX Speedometer (LilyGo T-RGB H583) ===");
    ESP_LOGI(TAG, "Heap boot: internal=%u bytes, PSRAM=%u bytes",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    /* 1) Initialize NVS (Wi-Fi calibration + MicroLink persisted Tailscale keys) */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* 2) Bring up XL9555, ST7701S 480x480 RGB panel, touch auto-detect, and backlight */
    esp_lcd_panel_handle_t panel = NULL;
    ESP_ERROR_CHECK(board_trgb_init(0, &panel));

    /* 3) Load Option A credentials from dedicated LittleFS 'config' partition */
    app_credentials_t creds;
    esp_err_t cred_err = credentials_load(&creds);
    if (cred_err == ESP_OK) {
        ESP_ERROR_CHECK(omlx_client_start(&creds));
        ESP_ERROR_CHECK(wifi_multi_start(&creds, NULL, NULL));
    } else {
        ESP_LOGW(TAG, "No credentials.json on 'config' partition — starting UI in SETUP NEEDED mode.");
        ESP_LOGW(TAG, "Copy config/credentials.example.json -> config/credentials.json and run:");
        ESP_LOGW(TAG, "  python3 scripts/flash_config.py");
        omlx_client_init_setup_mode();
    }

    /* 4) Launch Core 1 LVGL 9 Ookla Speedometer UI */
    ESP_ERROR_CHECK(ui_ookla_start(panel));
}
