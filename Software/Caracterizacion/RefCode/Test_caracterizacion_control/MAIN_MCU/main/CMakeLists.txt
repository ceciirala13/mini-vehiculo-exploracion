idf_component_register(SRCS "main.c" "dc_joints.c" "elbow.c" "fc_main.c" "link_main.c" "params.c"
                    INCLUDE_DIRS "."
                    REQUIRES r1_protocol r1_link drv8825 drv8874 encoder pid nvs_flash esp_driver_gpio esp_driver_ledc)
