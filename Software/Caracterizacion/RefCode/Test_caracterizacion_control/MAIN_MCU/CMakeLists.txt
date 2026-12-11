# MAIN MCU (ESP32-S3 #1): base, hombro y codo
cmake_minimum_required(VERSION 3.16)
# Componentes compartidos con AUX y HOST (r1_protocol, drv8825)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../common/components")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(main_mcu)
