# AUX MCU (ESP32): carrito, herramienta, bomba y finales de carrera
cmake_minimum_required(VERSION 3.16)
# Componentes compartidos con MAIN y HOST (r1_protocol, drv8825)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../common/components")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(aux_mcu)
