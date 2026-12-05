idf_component_register(
    SRCS "nerd_s3_valve_node.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_eth
        esp_event
        esp_netif
        esp_http_server
        esp_timer
        driver
)
