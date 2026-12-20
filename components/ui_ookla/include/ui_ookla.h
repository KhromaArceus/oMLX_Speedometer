#pragma once

#include "esp_err.h"
#include "esp_lcd_panel_ops.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize LVGL 9 on the LilyGo T-RGB 480x480 double-buffered RGB panel,
 *        build the Ookla Speedometer + Details screens, bind capacitive touch,
 *        and start the Core 1 60 fps UI task.
 */
esp_err_t ui_ookla_start(esp_lcd_panel_handle_t panel);

#ifdef __cplusplus
}
#endif
