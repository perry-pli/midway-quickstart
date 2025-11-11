idf_component_register(SRCS "main.cpp"
                    INCLUDE_DIRS "." "../components/eigen/include"
                    REQUIRES Motor TCS34725 VL53L0X ESP32Encoder driver esp_system esp_event nvs_flash)
