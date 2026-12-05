add_executable(vel_ctrl
    vel_ctrl.c
)

target_include_directories(vel_ctrl PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(vel_ctrl
    pico_stdlib
    hardware_pwm
    hardware_timer
)

pico_enable_stdio_uart(vel_ctrl 0)
pico_enable_stdio_usb(vel_ctrl 1)

pico_add_extra_outputs(vel_ctrl)
