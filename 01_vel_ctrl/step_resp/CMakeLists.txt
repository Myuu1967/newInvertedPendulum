add_executable(step_resp
    step_resp.c
)

target_include_directories(step_resp PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(step_resp
    pico_stdlib
    hardware_pwm
    hardware_adc
    hardware_timer
)

pico_enable_stdio_uart(step_resp 0)
pico_enable_stdio_usb(step_resp 1)

pico_add_extra_outputs(step_resp)
