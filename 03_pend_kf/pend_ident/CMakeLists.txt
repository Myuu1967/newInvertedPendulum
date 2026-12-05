add_executable(pend_ident
    pend_ident.c
)

target_include_directories(pend_ident PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(pend_ident
    pico_stdlib
    hardware_i2c
    hardware_pwm
    hardware_sync
)

# 2ms毎の出力は UART 115200bps では送りきれないため USB のみ（COM9）
pico_enable_stdio_uart(pend_ident 0)
pico_enable_stdio_usb(pend_ident 1)

pico_add_extra_outputs(pend_ident)
