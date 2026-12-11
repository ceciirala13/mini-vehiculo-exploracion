idf_component_register(SRCS "r1_link.c"
                       INCLUDE_DIRS "."
                       REQUIRES r1_protocol
                       PRIV_REQUIRES esp_wifi esp_netif esp_event nvs_flash log)
