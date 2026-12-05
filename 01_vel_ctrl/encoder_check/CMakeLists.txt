add_executable(encoder_check
    encoder_check.c
)

target_include_directories(encoder_check PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(encoder_check
    pico_stdlib
    hardware_gpio
    hardware_timer
    hardware_sync
)

pico_enable_stdio_uart(encoder_check 0)
pico_enable_stdio_usb(encoder_check 1)

pico_add_extra_outputs(encoder_check)
