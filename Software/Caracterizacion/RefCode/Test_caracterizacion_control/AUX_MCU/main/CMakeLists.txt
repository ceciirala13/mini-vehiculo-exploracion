idf_component_register(SRCS "main.c" "cart.c" "actuators.c" "fc_inputs.c" "link_aux.c"
                    INCLUDE_DIRS "."
                    REQUIRES drv8825 l298n r1_protocol r1_link esp_timer nvs_flash esp_driver_gpio esp_driver_ledc)
