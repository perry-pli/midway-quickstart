# For more information about build system see
# https://docs.espressif.com/projects/esp-idf/en/latest/api-guides/build-system.html
# The following five lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.5)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
set(EXTRA_COMPONENT_DIRS
   "components"
 )
 set(
   COMPONENTS
   "main esptool_py timer logger vl53l i2c spi esp32encoder"
   CACHE STRING
   "List of components to include"
   )
  
project(ESP32_MIDWAY_LOCAL)