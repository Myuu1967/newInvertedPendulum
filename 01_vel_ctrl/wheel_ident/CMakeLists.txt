add_executable(wheel_ident
    wheel_ident.c
)

target_include_directories(wheel_ident PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(wheel_ident
    pico_stdlib
    hardware_gpio
    hardware_pwm
    hardware_timer
    hardware_sync
)

# 1ms毎の記録は約15kB/sで UART(115200bps≒11.5kB/s) に収まらないため USB のみ
pico_enable_stdio_uart(wheel_ident 0)
pico_enable_stdio_usb(wheel_ident 1)

pico_add_extra_outputs(wheel_ident)
