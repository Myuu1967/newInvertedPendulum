add_executable(Pend_2026_Upper
    main.c
    imu.c
    encoder.c
    motor.c
    kf.c
)

target_include_directories(Pend_2026_Upper PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

# 制御周期 [us]（移動平均・差分の点数は config.h で時間から計算）、相補フィルタの時定数 [s]（10ms で α=0.98 と同じ、1ms で 0.998）
#   2026-10-12 Step C: 10000 → 1000（IMU も毎周期読む。フィルタの時間幅 70ms・差分 50ms は同じ）
#   2026-10-18 正弦波で周波数応答を測るため 10000 に戻す（1ms・pd_ma70 は 6.5Hz の振動が続き測定の邪魔になる）
#   2026-10-18 点検（A・B・C1）完了後、1000 に戻す（ユーザー指示。基準は 1ms）
target_compile_definitions(Pend_2026_Upper PRIVATE
    CTRL_PERIOD_US=1000
    COMP_TAU=0.49f
)

target_link_libraries(Pend_2026_Upper
    pico_stdlib
    hardware_uart
    hardware_pwm
    hardware_adc
    hardware_i2c
    hardware_timer
    hardware_sync
    pico_multicore
    pico_cyw43_arch_lwip_poll   # Pico W: 無線チップ（LED・Wi-Fi）は core1 で初期化し、core1 のループの cyw43_arch_poll() だけで動かす
    m
)

pico_enable_stdio_uart(Pend_2026_Upper 0)
pico_enable_stdio_usb(Pend_2026_Upper 1)

pico_add_extra_outputs(Pend_2026_Upper)
