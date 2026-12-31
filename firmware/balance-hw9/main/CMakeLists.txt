if(H9_PASSIVE_ONLY)
    set(hw9_sources "passive.c")
else()
    set(hw9_sources "main.c" "controller.c" "experiment.c" "archive.c" "flash_log.c")
endif()
idf_component_register(SRCS ${hw9_sources}
    INCLUDE_DIRS "." "../../balance/main" "../../balance-offline/main"
    REQUIRES p4_devices esp_timer esp_driver_gpio esp_hw_support esp_partition spi_flash esp_app_format)

# Integer settings only. A pulse requires an explicitly selected amplitude.
foreach(key H9_SINE_MM_S H9_PULSE_MRAD_S H9_WIDTH_MS H9_GAP_MS H9_CENTER_TEST)
    if(DEFINED ${key})
        if(NOT "${${key}}" MATCHES "^(0|[1-9][0-9]*)$")
            message(FATAL_ERROR "Invalid ${key} (use unsigned decimal integers)")
        endif()
        target_compile_definitions(${COMPONENT_LIB} PRIVATE ${key}=${${key}})
    endif()
endforeach()
