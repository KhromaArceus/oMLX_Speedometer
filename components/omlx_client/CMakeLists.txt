idf_component_register(
    SRCS "omlx_client.c"
    INCLUDE_DIRS "include"
    REQUIRES json esp_timer credentials wifi_multi tailscale_link
)
