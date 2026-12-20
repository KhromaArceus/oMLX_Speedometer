#include "board_trgb_h583.h"

#include <string.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "board_trgb";

/* Verified pinout from Xinyuan-LilyGO/LilyGo-T-RGB (utilities.h + LilyGo_RGBPanel.cpp) */
#define PIN_TFT_BL        46
#define PIN_TFT_HSYNC     47
#define PIN_TFT_VSYNC     41
#define PIN_TFT_DE        45
#define PIN_TFT_PCLK      42

#define PIN_TFT_DATA1     21
#define PIN_TFT_DATA2     18
#define PIN_TFT_DATA3     17
#define PIN_TFT_DATA4     16
#define PIN_TFT_DATA5     15
#define PIN_TFT_DATA6     14
#define PIN_TFT_DATA7     13
#define PIN_TFT_DATA8     12
#define PIN_TFT_DATA9     11
#define PIN_TFT_DATA10    10
#define PIN_TFT_DATA11    9
#define PIN_TFT_DATA13    7
#define PIN_TFT_DATA14    6
#define PIN_TFT_DATA15    5
#define PIN_TFT_DATA16    3
#define PIN_TFT_DATA17    2

#define PIN_I2C_SDA       8
#define PIN_I2C_SCL       48
#define PIN_TOUCH_IRQ     1

/* XL9555 expander address & Port 0 bit positions */
#define XL9555_ADDR       0x20
#define XL9555_REG_OUT0   0x02
#define XL9555_REG_CFG0   0x06

#define XL_BIT_TP_RST     (1U << 1)
#define XL_BIT_PWR_EN     (1U << 2)
#define XL_BIT_LCD_CS     (1U << 3)
#define XL_BIT_LCD_MOSI   (1U << 4)
#define XL_BIT_LCD_SCLK   (1U << 5)
#define XL_BIT_LCD_RST    (1U << 6)
#define XL_BIT_SD_CS      (1U << 7)

/* Touch I2C addresses */
#define ADDR_CST820       0x15
#define ADDR_FT3267       0x38
#define ADDR_GT911        0x5D

/* 12 MHz PCLK gives ~40.3 Hz with wide PSRAM DMA margin alongside Wi-Fi + WireGuard */
#define DEFAULT_PCLK_HZ   (12 * 1000 * 1000)

typedef struct {
    uint8_t cmd;
    uint8_t data[16];
    uint8_t databytes; /* bits 0..4 = len, bit 7 = 120ms delay, 0xFF = end */
} st7701_cmd_t;

/* Exact 2.1" ST7701S init sequence from LilyGo-T-RGB/src/RGBPanelInit.h */
static const st7701_cmd_t s_st7701_2_1_init[] = {
    {0xFF, {0x77, 0x01, 0x00, 0x00, 0x10}, 0x05},
    {0xC0, {0x3B, 0x00}, 0x02},
    {0xC1, {0x0B, 0x02}, 0x02},
    {0xC2, {0x07, 0x02}, 0x02},
    {0xCC, {0x10}, 0x01},
    {0xCD, {0x08}, 0x01},
    {0xB0, {0x00, 0x11, 0x16, 0x0E, 0x11, 0x06, 0x05, 0x09, 0x08, 0x21, 0x06, 0x13, 0x10, 0x29, 0x31, 0x18}, 0x10},
    {0xB1, {0x00, 0x11, 0x16, 0x0E, 0x11, 0x07, 0x05, 0x09, 0x09, 0x21, 0x05, 0x13, 0x11, 0x2A, 0x31, 0x18}, 0x10},
    {0xFF, {0x77, 0x01, 0x00, 0x00, 0x11}, 0x05},
    {0xB0, {0x6D}, 0x01},
    {0xB1, {0x37}, 0x01},
    {0xB2, {0x81}, 0x01},
    {0xB3, {0x80}, 0x01},
    {0xB5, {0x43}, 0x01},
    {0xB7, {0x85}, 0x01},
    {0xB8, {0x20}, 0x01},
    {0xC1, {0x78}, 0x01},
    {0xC2, {0x78}, 0x01},
    {0xC3, {0x8C}, 0x01},
    {0xD0, {0x88}, 0x01},
    {0xE0, {0x00, 0x00, 0x02}, 0x03},
    {0xE1, {0x03, 0xA0, 0x00, 0x00, 0x04, 0xA0, 0x00, 0x00, 0x00, 0x20, 0x20}, 0x0B},
    {0xE2, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 0x0D},
    {0xE3, {0x00, 0x00, 0x11, 0x00}, 0x04},
    {0xE4, {0x22, 0x00}, 0x02},
    {0xE5, {0x05, 0xEC, 0xA0, 0xA0, 0x07, 0xEE, 0xA0, 0xA0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 0x10},
    {0xE6, {0x00, 0x00, 0x11, 0x00}, 0x04},
    {0xE7, {0x22, 0x00}, 0x02},
    {0xE8, {0x06, 0xED, 0xA0, 0xA0, 0x08, 0xEF, 0xA0, 0xA0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 0x10},
    {0xEB, {0x00, 0x00, 0x40, 0x40, 0x00, 0x00, 0x00}, 0x07},
    {0xED, {0xFF, 0xFF, 0xFF, 0xBA, 0x0A, 0xBF, 0x45, 0xFF, 0xFF, 0x54, 0xFB, 0xA0, 0xAB, 0xFF, 0xFF, 0xFF}, 0x10},
    {0xEF, {0x10, 0x0D, 0x04, 0x08, 0x3F, 0x1F}, 0x06},
    {0xFF, {0x77, 0x01, 0x00, 0x00, 0x13}, 0x05},
    {0xEF, {0x08}, 0x01},
    {0xFF, {0x77, 0x01, 0x00, 0x00, 0x00}, 0x05},
    {0x36, {0x08}, 0x01},
    {0x3A, {0x66}, 0x01},
    {0x11, {0x00}, 0x80},
    {0x29, {0x00}, 0x80},
    {0x00, {0x00}, 0xFF},
};

static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_xl_dev = NULL;
static i2c_master_dev_handle_t s_touch_dev = NULL;
static esp_lcd_panel_handle_t s_panel = NULL;

static uint8_t s_xl_out0 = 0xFF;
static uint8_t s_brightness = 0;
static board_touch_type_t s_touch_type = BOARD_TOUCH_NONE;
static board_vsync_cb_t s_vsync_cb = NULL;
static void *s_vsync_ctx = NULL;
static portMUX_TYPE s_bl_mux = portMUX_INITIALIZER_UNLOCKED;

static esp_err_t xl_write_reg(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_xl_dev, buf, sizeof(buf), 100);
}

static esp_err_t xl_set_bits(uint8_t mask, bool high) {
    if (high) {
        s_xl_out0 |= mask;
    } else {
        s_xl_out0 &= (uint8_t)~mask;
    }
    return xl_write_reg(XL9555_REG_OUT0, s_xl_out0);
}

static void xl_spi_transfer9(uint16_t word9) {
    /* CS low */
    s_xl_out0 &= (uint8_t)~XL_BIT_LCD_CS;
    xl_write_reg(XL9555_REG_OUT0, s_xl_out0);

    for (int bit = 8; bit >= 0; bit--) {
        if ((word9 >> bit) & 1U) {
            s_xl_out0 |= XL_BIT_LCD_MOSI;
        } else {
            s_xl_out0 &= (uint8_t)~XL_BIT_LCD_MOSI;
        }
        s_xl_out0 &= (uint8_t)~XL_BIT_LCD_SCLK;
        xl_write_reg(XL9555_REG_OUT0, s_xl_out0);

        s_xl_out0 |= XL_BIT_LCD_SCLK;
        xl_write_reg(XL9555_REG_OUT0, s_xl_out0);
    }

    /* CS high */
    s_xl_out0 |= XL_BIT_LCD_CS;
    xl_write_reg(XL9555_REG_OUT0, s_xl_out0);
}

static void st7701_run_init_sequence(void) {
    /* Hardware reset via XL9555 IO6 */
    xl_set_bits(XL_BIT_LCD_RST, false);
    vTaskDelay(pdMS_TO_TICKS(20));
    xl_set_bits(XL_BIT_LCD_RST, true);
    vTaskDelay(pdMS_TO_TICKS(20));

    /* Idle SPI high */
    s_xl_out0 |= (XL_BIT_LCD_CS | XL_BIT_LCD_SCLK | XL_BIT_LCD_MOSI);
    xl_write_reg(XL9555_REG_OUT0, s_xl_out0);

    for (size_t i = 0; s_st7701_2_1_init[i].databytes != 0xFF; i++) {
        const st7701_cmd_t *c = &s_st7701_2_1_init[i];
        xl_spi_transfer9((uint16_t)c->cmd); /* bit 8 = 0 -> command */
        uint8_t len = c->databytes & 0x1F;
        for (uint8_t j = 0; j < len; j++) {
            xl_spi_transfer9((uint16_t)c->data[j] | 0x100U); /* bit 8 = 1 -> data */
        }
        if (c->databytes & 0x80) {
            vTaskDelay(pdMS_TO_TICKS(120));
        }
    }
}

static bool IRAM_ATTR on_rgb_vsync(esp_lcd_panel_handle_t panel,
                                   const esp_lcd_rgb_panel_event_data_t *edata,
                                   void *user_ctx) {
    (void)panel;
    (void)edata;
    (void)user_ctx;
    if (s_vsync_cb) {
        return s_vsync_cb(s_vsync_ctx);
    }
    return false;
}

static void init_touch_auto(void) {
    gpio_config_t irq_cfg = {
        .pin_bit_mask = 1ULL << PIN_TOUCH_IRQ,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&irq_cfg);

    /* Pulse touch reset on XL9555 IO1 */
    xl_set_bits(XL_BIT_TP_RST, false);
    vTaskDelay(pdMS_TO_TICKS(15));
    xl_set_bits(XL_BIT_TP_RST, true);
    vTaskDelay(pdMS_TO_TICKS(80));

    struct {
        uint8_t addr;
        board_touch_type_t type;
        const char *name;
    } candidates[] = {
        {ADDR_FT3267, BOARD_TOUCH_FT3267, "FT3267"},
        {ADDR_CST820, BOARD_TOUCH_CST820, "CST820"},
        {ADDR_GT911,  BOARD_TOUCH_GT911,  "GT911"},
    };

    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
        if (i2c_master_probe(s_i2c_bus, candidates[i].addr, 50) == ESP_OK) {
            i2c_device_config_t dev_cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = candidates[i].addr,
                .scl_speed_hz = 400000,
            };
            if (i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_touch_dev) == ESP_OK) {
                s_touch_type = candidates[i].type;
                ESP_LOGI(TAG, "Detected touch controller: %s (0x%02X)",
                         candidates[i].name, candidates[i].addr);
                if (s_touch_type == BOARD_TOUCH_FT3267) {
                    /* Set FT3267 interrupt mode = polling/trigger (reg 0xA4 = 0x00) */
                    uint8_t mode_cmd[2] = {0xA4, 0x00};
                    i2c_master_transmit(s_touch_dev, mode_cmd, sizeof(mode_cmd), 50);
                }
                return;
            }
        }
    }

    ESP_LOGW(TAG, "No touch controller detected on I2C bus (checked FT3267/CST820/GT911)");
}

esp_err_t board_trgb_init(uint32_t pclk_hz, esp_lcd_panel_handle_t *out_panel) {
    /* 1) Backlight pin off during init */
    gpio_config_t bl_cfg = {
        .pin_bit_mask = 1ULL << PIN_TFT_BL,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&bl_cfg));
    gpio_set_level(PIN_TFT_BL, 0);
    s_brightness = 0;

    /* 2) Shared I2C master bus */
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_i2c_bus));

    /* Probe XL9555 */
    esp_err_t err = i2c_master_probe(s_i2c_bus, XL9555_ADDR, 100);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "XL9555 I/O expander not found at 0x%02X: %s",
                 XL9555_ADDR, esp_err_to_name(err));
        return err;
    }

    /* Fast 1 MHz device handle for brisk ST7701S 9-bit bit-bang init */
    i2c_device_config_t xl_fast_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = XL9555_ADDR,
        .scl_speed_hz = 1000000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_i2c_bus, &xl_fast_cfg, &s_xl_dev));

    /* Configure Port 0 bits 1..7 as outputs (0 = output, 1 = input) */
    s_xl_out0 = (XL_BIT_PWR_EN | XL_BIT_LCD_CS | XL_BIT_LCD_SCLK |
                 XL_BIT_LCD_MOSI | XL_BIT_LCD_RST | XL_BIT_TP_RST | XL_BIT_SD_CS);
    ESP_ERROR_CHECK(xl_write_reg(XL9555_REG_OUT0, s_xl_out0));
    ESP_ERROR_CHECK(xl_write_reg(XL9555_REG_CFG0, 0x01)); /* IO0 input, IO1..IO7 output */
    vTaskDelay(pdMS_TO_TICKS(10));

    /* 3) Initialize ST7701S registers via 9-bit SPI over XL9555 */
    ESP_LOGI(TAG, "Initializing ST7701S via XL9555 3-wire SPI...");
    st7701_run_init_sequence();

    /* Step XL9555 back down to 400 kHz for shared-bus coexistence with touch */
    ESP_ERROR_CHECK(i2c_master_bus_rm_device(s_xl_dev));
    i2c_device_config_t xl_std_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = XL9555_ADDR,
        .scl_speed_hz = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_i2c_bus, &xl_std_cfg, &s_xl_dev));

    /* 4) Auto-detect capacitive touch IC (FT3267 / CST820 / GT911) */
    init_touch_auto();

    /* 5) Create 16-bit RGB565 parallel panel with double PSRAM FB + SRAM bounce buffer */
    uint32_t clk = (pclk_hz > 0) ? pclk_hz : DEFAULT_PCLK_HZ;
    esp_lcd_rgb_panel_config_t panel_cfg = {
        .clk_src = LCD_CLK_SRC_PLL160M,
        .timings = {
            .pclk_hz = clk,
            .h_res = BOARD_TFT_WIDTH,
            .v_res = BOARD_TFT_HEIGHT,
            .hsync_pulse_width = 1,
            .hsync_back_porch = 30,
            .hsync_front_porch = 50,
            .vsync_pulse_width = 1,
            .vsync_back_porch = 30,
            .vsync_front_porch = 20,
            .flags = {
                .pclk_active_neg = 1,
            },
        },
        .data_width = 16,
        .bits_per_pixel = 16,
        .num_fbs = 2,
        .bounce_buffer_size_px = BOARD_TFT_WIDTH * 20,
        .sram_trans_align = 4,
        .psram_trans_align = 64,
        .hsync_gpio_num = PIN_TFT_HSYNC,
        .vsync_gpio_num = PIN_TFT_VSYNC,
        .de_gpio_num = PIN_TFT_DE,
        .pclk_gpio_num = PIN_TFT_PCLK,
        .disp_gpio_num = GPIO_NUM_NC,
        .data_gpio_nums = {
            PIN_TFT_DATA13, PIN_TFT_DATA14, PIN_TFT_DATA15, PIN_TFT_DATA16, PIN_TFT_DATA17,
            PIN_TFT_DATA6,  PIN_TFT_DATA7,  PIN_TFT_DATA8,  PIN_TFT_DATA9,  PIN_TFT_DATA10, PIN_TFT_DATA11,
            PIN_TFT_DATA1,  PIN_TFT_DATA2,  PIN_TFT_DATA3,  PIN_TFT_DATA4,  PIN_TFT_DATA5,
        },
        .flags = {
            .fb_in_psram = 1,
        },
    };

    ESP_ERROR_CHECK(esp_lcd_new_rgb_panel(&panel_cfg, &s_panel));

    /* When bounce_buffer_size_px > 0, ESP-IDF signals frame completion on on_bounce_frame_finish */
    esp_lcd_rgb_panel_event_callbacks_t cbs = {
        .on_bounce_frame_finish = on_rgb_vsync,
    };
    ESP_ERROR_CHECK(esp_lcd_rgb_panel_register_event_callbacks(s_panel, &cbs, NULL));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));

    ESP_LOGI(TAG, "RGB panel initialized (%dx%d @ %lu Hz PCLK, 2 PSRAM FBs, 20-line bounce buf)",
             BOARD_TFT_WIDTH, BOARD_TFT_HEIGHT, (unsigned long)clk);

    if (out_panel) {
        *out_panel = s_panel;
    }
    return ESP_OK;
}

void board_trgb_set_brightness(uint8_t level) {
    const uint8_t steps = 16;
    if (level > steps) {
        level = steps;
    }
    if (s_brightness == level) {
        return;
    }
    if (level == 0) {
        gpio_set_level(PIN_TFT_BL, 0);
        vTaskDelay(pdMS_TO_TICKS(4));
        s_brightness = 0;
        return;
    }

    portENTER_CRITICAL(&s_bl_mux);
    if (s_brightness == 0) {
        gpio_set_level(PIN_TFT_BL, 1);
        s_brightness = steps;
        esp_rom_delay_us(35);
    }
    int from = steps - s_brightness;
    int to = steps - level;
    int num = (steps + to - from) % steps;
    for (int i = 0; i < num; i++) {
        gpio_set_level(PIN_TFT_BL, 0);
        esp_rom_delay_us(2);
        gpio_set_level(PIN_TFT_BL, 1);
        esp_rom_delay_us(2);
    }
    s_brightness = level;
    portEXIT_CRITICAL(&s_bl_mux);
}

uint8_t board_trgb_get_brightness(void) {
    return s_brightness;
}

static int s_touch_err_cnt = 0;
static int64_t s_last_touch_poll_us = 0;
static board_touch_point_t s_last_touch_pt = {0};

static void touch_recover_if_needed(void) {
    s_touch_err_cnt++;
    if (s_touch_err_cnt >= 5) {
        s_touch_err_cnt = 0;
        ESP_LOGW(TAG, "Touch I2C errors — resetting I2C bus and touch IC");
        i2c_master_bus_reset(s_i2c_bus);
        xl_set_bits(XL_BIT_TP_RST, false);
        vTaskDelay(pdMS_TO_TICKS(10));
        xl_set_bits(XL_BIT_TP_RST, true);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

bool board_trgb_read_touch(board_touch_point_t *point) {
    if (!point) return false;
    point->pressed = false;
    point->x = 0;
    point->y = 0;
    if (!s_touch_dev || s_touch_type == BOARD_TOUCH_NONE) {
        return false;
    }

    /* Throttle I2C touch polling to ~33 Hz (every 30 ms) to keep bus calm */
    int64_t now = esp_timer_get_time();
    if ((now - s_last_touch_poll_us) < 30000LL) {
        *point = s_last_touch_pt;
        return point->pressed;
    }
    s_last_touch_poll_us = now;

    if (s_touch_type == BOARD_TOUCH_FT3267) {
        uint8_t reg = 0x02;
        uint8_t buf[5] = {0};
        if (i2c_master_transmit_receive(s_touch_dev, &reg, 1, buf, sizeof(buf), 20) != ESP_OK) {
            touch_recover_if_needed();
            s_last_touch_pt.pressed = false;
            return false;
        }
        s_touch_err_cnt = 0;
        uint8_t count = buf[0] & 0x0F;
        if (count == 0 || count > 2) {
            s_last_touch_pt.pressed = false;
            return false;
        }
        uint16_t x = (uint16_t)(((buf[1] & 0x0F) << 8) | buf[2]);
        uint16_t y = (uint16_t)(((buf[3] & 0x0F) << 8) | buf[4]);
        if (x < BOARD_TFT_WIDTH && y < BOARD_TFT_HEIGHT) {
            point->pressed = true;
            point->x = x;
            point->y = y;
            s_last_touch_pt = *point;
            return true;
        }
        s_last_touch_pt.pressed = false;
        return false;
    }

    if (s_touch_type == BOARD_TOUCH_CST820) {
        uint8_t reg = 0x02;
        uint8_t buf[5] = {0};
        if (i2c_master_transmit_receive(s_touch_dev, &reg, 1, buf, sizeof(buf), 20) != ESP_OK) {
            return false;
        }
        if (buf[0] == 0) {
            return false;
        }
        uint16_t x = (uint16_t)(((buf[1] & 0x0F) << 8) | buf[2]);
        uint16_t y = (uint16_t)(((buf[3] & 0x0F) << 8) | buf[4]);
        if (x < BOARD_TFT_WIDTH && y < BOARD_TFT_HEIGHT) {
            point->pressed = true;
            point->x = x;
            point->y = y;
            return true;
        }
        return false;
    }

    if (s_touch_type == BOARD_TOUCH_GT911) {
        uint8_t status_reg[2] = {0x81, 0x4E};
        uint8_t status = 0;
        if (i2c_master_transmit_receive(s_touch_dev, status_reg, 2, &status, 1, 20) != ESP_OK) {
            return false;
        }
        if ((status & 0x80) == 0) {
            return false;
        }
        uint8_t count = status & 0x0F;
        uint8_t pt_reg[2] = {0x81, 0x50};
        uint8_t pt[4] = {0};
        bool ok = false;
        if (count > 0 && i2c_master_transmit_receive(s_touch_dev, pt_reg, 2, pt, 4, 20) == ESP_OK) {
            uint16_t x = (uint16_t)(pt[0] | (pt[1] << 8));
            uint16_t y = (uint16_t)(pt[2] | (pt[3] << 8));
            if (x < BOARD_TFT_WIDTH && y < BOARD_TFT_HEIGHT) {
                point->pressed = true;
                point->x = x;
                point->y = y;
                ok = true;
            }
        }
        uint8_t clear[3] = {0x81, 0x4E, 0x00};
        i2c_master_transmit(s_touch_dev, clear, 3, 20);
        return ok;
    }

    return false;
}

board_touch_type_t board_trgb_get_touch_type(void) {
    return s_touch_type;
}

const char *board_trgb_get_touch_name(void) {
    switch (s_touch_type) {
    case BOARD_TOUCH_FT3267: return "FT3267";
    case BOARD_TOUCH_CST820: return "CST820";
    case BOARD_TOUCH_GT911:  return "GT911";
    default:                 return "NONE";
    }
}

esp_err_t board_trgb_get_framebuffers(void **fb0, void **fb1) {
    if (!s_panel) return ESP_ERR_INVALID_STATE;
    return esp_lcd_rgb_panel_get_frame_buffer(s_panel, 2, fb0, fb1);
}

esp_err_t board_trgb_register_vsync_cb(board_vsync_cb_t cb, void *user_ctx) {
    s_vsync_cb = cb;
    s_vsync_ctx = user_ctx;
    return ESP_OK;
}
