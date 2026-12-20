idf_component_register(
    SRCS "ui_ookla.c"
    INCLUDE_DIRS "include"
    REQUIRES lvgl__lvgl board_trgb_h583 omlx_client esp_timer
)
