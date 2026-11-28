idf_component_register(
    SRCS         "main.cpp" "radar_engine.cpp" "ui.cpp" "kbd.cpp"
    INCLUDE_DIRS "."
    REQUIRES     esp_rtl_sdr esp_driver_gpio nvs_flash esp_timer app_update esp_partition esp_app_format bootloader_support
)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -Wno-missing-field-initializers -Wno-format-truncation)
