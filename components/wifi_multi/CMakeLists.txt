idf_component_register(
    SRCS "wifi_multi.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_wifi esp_event esp_netif credentials
)
