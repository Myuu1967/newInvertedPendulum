# Pend_2026 の imu.c / encoder.c をそのまま使う（センサの符号を本番と同じにするため）
set(PEND_DIR ${CMAKE_CURRENT_LIST_DIR}/../Pend_2026)

add_executable(gimbal
    gimbal.c
    ${PEND_DIR}/imu.c
    ${PEND_DIR}/encoder.c
)

target_include_directories(gimbal PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${PEND_DIR}
)

target_link_libraries(gimbal
    pico_stdlib
    hardware_uart
    hardware_pwm
    hardware_adc
    hardware_i2c
    hardware_timer
    hardware_sync
    m
)

# 相補フィルタを時定数で指定（IMU 2ms でも 10ms と同じ時定数: 2ms→α≈0.996, 10ms→0.98）
target_compile_definitions(gimbal PRIVATE COMP_TAU=0.49f)

# 10ms 毎に出力するので USB(COM9) のみ
pico_enable_stdio_uart(gimbal 0)
pico_enable_stdio_usb(gimbal 1)

pico_add_extra_outputs(gimbal)
