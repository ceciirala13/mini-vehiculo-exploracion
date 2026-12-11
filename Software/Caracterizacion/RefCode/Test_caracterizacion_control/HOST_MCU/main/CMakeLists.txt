idf_component_register(SRCS "main.c" "pc_serial.c" "host_link.c" "host_cmd.c"
                    INCLUDE_DIRS "."
                    REQUIRES r1_protocol r1_link esp_driver_usb_serial_jtag)
