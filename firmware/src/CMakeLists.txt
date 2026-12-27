idf_component_register(SRCS "main.c" "link.c" "radio_c3.c" "afhds2a.c"
    REQUIRES esp_phy esp_wifi esp_event nvs_flash esp_timer esp_driver_gpio esp_driver_usb_serial_jtag esp_hw_support hal)
set_source_files_properties("afhds2a.c" PROPERTIES COMPILE_OPTIONS "-O3")
# Bricht den Bau ab, falls Programm oder Daten in den Mitschnittspeicher ragen.
target_link_options(${COMPONENT_LIB} INTERFACE "-T${CMAKE_CURRENT_LIST_DIR}/sram_guard.ld")
