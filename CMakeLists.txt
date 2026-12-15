cmake_minimum_required(VERSION 3.22)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Compilacion minima: incluye solo los componentes requeridos por main y sus dependencias
idf_build_set_property(MINIMAL_BUILD ON)
project(esp32c3_mpu6500_mouse)
