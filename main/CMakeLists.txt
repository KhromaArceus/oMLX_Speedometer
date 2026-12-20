idf_component_register(
    SRCS "app_main.c"
    INCLUDE_DIRS "."
    REQUIRES nvs_flash board_trgb_h583 credentials wifi_multi tailscale_link omlx_client ui_ookla
)
