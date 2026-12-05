#pragma once

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "pico/binary_info.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/adc.h"
#include "hardware/i2c.h"
#include "hardware/timer.h"
#include "hardware/sync.h"

// UART
#define UART_ID     uart1
#define BAUD_RATE   115200
#define UART_TX_PIN 8
#define UART_RX_PIN 9

// Math constants
#define PI    3.1415926f
#define ONE_G 16383

// Motor driver pins (BD6212HFP)
#define MotorR_FIN 12
#define MotorR_RIN 13
#define MotorL_FIN 14
#define MotorL_RIN 15

// Rotary encoder pins
#define rotary_encorder_phaseA 16
#define rotary_encorder_phaseB 17

// Fall detection threshold [degree] from balance point
#define FALL_THRESHOLD 30.0f
// Motor voltage limit [V] (PWM_MAX ≈ 4.7V 相当)
#define V_LIMIT 4.6f

// PWM resolution (10-bit: 0–1023)
#define PWM_MAX           1023
// Voltage → PWM: pwm_value = volts * PWM_VOLT_SCALE_* + PWM_VOLT_OFFSET_*
// 不感帯補償: V_dead = (PWM_dead + |calib_offset|) / scale
//   キャリブレーション: CCW slope=215.1 intercept=-34.8 / CW slope=210.9 intercept=-45.3
//   R_CCW: (170+34.8)/215.1=0.95V  R_CW: (80+45.3)/210.9=0.59V
//   L_CCW: (80+34.8)/215.1=0.53V   L_CW: (80+45.3)/210.9=0.59V
#define PWM_VOLT_SCALE_CCW      215.1f   // CCW方向 実測キャリブレーション
#define PWM_VOLT_SCALE_CW       210.9f   // CW方向  実測キャリブレーション
// 不感帯補償オフセット: 実測不感帯（旧 R170/80, L80/80）をそのまま足すと V=0 をまたぐ段差で振動する
//   （vel_ctrl で確定）→ vel_ctrl の基準値 15/10 に縮小。左は未検証だが不感帯が右とほぼ同じなので同値
#define PWM_VOLT_OFFSET_R_CCW    15.0f   // 右 CCW(FIN側)
#define PWM_VOLT_OFFSET_R_CW     10.0f   // 右 CW (RIN側)
#define PWM_VOLT_OFFSET_L_CCW    15.0f   // 左 CCW
#define PWM_VOLT_OFFSET_L_CW     10.0f   // 左 CW

// Encoder: degrees per count  (CCW=正, CW=負)
#define ENC_DEG_PER_CNT  (0.9f)
#define WHEEL_R          (0.028f)   // タイヤの半径 [m]（倒立振子_newモタドラ_慣性重心.xlsx）
// Encoder polling period [us] (enc_miss: 290rpmで200usは取りこぼし、100us以下は0 → 余裕4倍)
#define ENC_PERIOD_US    50
// 制御周期 [us]。Pend_2026 は CMakeLists.txt で指定。test_codes（gimbal / sign_check）は未指定 → 10000 で従来どおり
#ifndef CTRL_PERIOD_US
#define CTRL_PERIOD_US 10000
#endif
// 時間 [ms] → 制御周期のサンプル数（四捨五入）。移動平均・差分の幅を時間で決める
#define MS_TO_N(ms) (((ms) * 1000 + CTRL_PERIOD_US / 2) / CTRL_PERIOD_US)

// Wheel angular velocity: differentiation window 50ms
#define W_DOT_DIFF_N      MS_TO_N(50)
#define W_ANGLE_DOT_DT    (W_DOT_DIFF_N * (CTRL_PERIOD_US * 1.0e-6f))

// Sensor sanity-check limits (absolute, used in calibration functions only)
#define P_ANGLE_LIMIT     500.0f
#define W_ANGLE_LIMIT     100000.0f
#define W_ANGLE_DOT_LIMIT 20000.0f

// Spike rejection: max deviation from current moving average (control loop)
#define P_ANGLE_SPIKE     25.0f   // [deg]   — I2C bit-error causes ~90–180° jump
#define P_ANGLE_DOT_SPIKE 300.0f  // [deg/s] — gyro glitch exceeds this easily

// Moving average window size  (全て実測比較で 10ms×MA7 = 70ms 採用)。点数は 70ms ÷ 制御周期（10ms なら 7、1ms なら 70）
//   ※ gimbal は IMU を 2ms で読むが CTRL_PERIOD_US 未指定なので 7 点（14ms）のまま
#define W_ANGLE_MA_SIZE       MS_TO_N(70)   // W_angle用     (ラグ30ms)
#define P_ANGLE_MA_SIZE       MS_TO_N(70)   // P_angle用     (ラグ30ms)
#define P_ANGLE_DOT_MA_SIZE   MS_TO_N(70)   // P_angle_dot用 (ラグ30ms)
#define W_DOT_MA_SIZE         MS_TO_N(70)   // W_angle_dot用 (ラグ55ms: 差分25ms+MA30ms)

// Buttons and LEDs
#define BUTTON_BLACK 18
#define BUTTON_BLUE  19
#define LED_YELLOW   20
#define LED_BLUE     21
#define LED_RED      22
#define LED_25       25
