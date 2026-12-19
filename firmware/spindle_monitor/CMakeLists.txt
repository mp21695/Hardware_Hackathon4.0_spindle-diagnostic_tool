cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
set(COMPONENTS main esp_driver_i2c esp_driver_ledc esp_driver_usb_serial_jtag)
project(spindle_monitor)

# Public platform SDK dependencies; keep the generated main shim untouched.
idf_component_get_property(spindle_main main COMPONENT_LIB)
idf_component_get_property(spindle_i2c esp_driver_i2c COMPONENT_LIB)
idf_component_get_property(spindle_ledc esp_driver_ledc COMPONENT_LIB)
idf_component_get_property(spindle_usb esp_driver_usb_serial_jtag COMPONENT_LIB)
target_link_libraries(${spindle_main} PUBLIC ${spindle_i2c} ${spindle_ledc} ${spindle_usb})
