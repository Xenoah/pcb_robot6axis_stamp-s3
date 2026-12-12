idf_component_register(SRCS "app_main.cpp" "board.cpp" "pwm_driver.cpp" "oled.cpp" "oled_pixels.cpp" "network.cpp" "ble.cpp"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_gpio esp_driver_i2c esp_driver_ledc esp_driver_mcpwm esp_wifi esp_event esp_netif
                                esp_http_server nvs_flash json app_update esp_timer esp_system bt lwip bootloader_support motion
                       EMBED_FILES "pendant.html"
                       LDFRAGMENTS "pwm_iram.lf")
target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
