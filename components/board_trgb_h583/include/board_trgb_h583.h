#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_lcd_panel_ops.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BOARD_TFT_WIDTH   480
#define BOARD_TFT_HEIGHT  480

typedef enum {
    BOARD_TOUCH_NONE = 0,
    BOARD_TOUCH_FT3267,
    BOARD_TOUCH_CST820,
    BOARD_TOUCH_GT911,
} board_touch_type_t;

typedef struct {
    bool pressed;
    uint16_t x;
    uint16_t y;
} board_touch_point_t;

/**
 * @brief Initialize XL9555 expander, power enable, touch auto-detect,
 *        ST7701S 3-wire SPI init, RGB565 parallel panel, and backlight.
 *
 * @param pclk_hz Pixel clock in Hz (0 = default 16 MHz).
 * @param out_panel Receives initialized esp_lcd_panel_handle_t.
 */
esp_err_t board_trgb_init(uint32_t pclk_hz, esp_lcd_panel_handle_t *out_panel);

/**
 * @brief Set 1-wire backlight brightness (0 = off, 1..16 = min..max).
 */
void board_trgb_set_brightness(uint8_t level);

uint8_t board_trgb_get_brightness(void);

/**
 * @brief Read current touch state from the auto-detected touch IC.
 */
bool board_trgb_read_touch(board_touch_point_t *point);

board_touch_type_t board_trgb_get_touch_type(void);
const char *board_trgb_get_touch_name(void);

/**
 * @brief Retrieve the two PSRAM framebuffers owned by the RGB panel driver.
 */
esp_err_t board_trgb_get_framebuffers(void **fb0, void **fb1);

/**
 * @brief Register a VSYNC callback invoked from ISR when a frame finishes.
 */
typedef bool (*board_vsync_cb_t)(void *user_ctx);
esp_err_t board_trgb_register_vsync_cb(board_vsync_cb_t cb, void *user_ctx);

#ifdef __cplusplus
}
#endif
