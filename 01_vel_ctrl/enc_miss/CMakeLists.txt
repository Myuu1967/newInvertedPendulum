add_executable(enc_miss
    enc_miss.c
)

target_include_directories(enc_miss PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(enc_miss
    pico_stdlib
    hardware_gpio
    hardware_pwm
    hardware_timer
    hardware_sync
)

pico_enable_stdio_uart(enc_miss 0)
pico_enable_stdio_usb(enc_miss 1)

pico_add_extra_outputs(enc_miss)
