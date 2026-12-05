#pragma once

#include <stdint.h>
#include "config.h"

// Calibration offsets
extern float acc_Y_offset;
extern float acc_Z_offset;
extern float gyro_X_offset;

// Raw sensor data (acceleration used in Calibration)
extern int16_t acceleration[3];
extern int16_t gyro[3];

// Pendulum angle and angular velocity (deg, deg/s)
extern float P_angle;
extern float P_angle_dot;
extern float P_angle_ave;
extern float P_angle_dot_ave;
extern int   pd_ma_n;   // P_angle_dot の移動平均の点数（1〜P_ANGLE_DOT_MA_SIZE、初期 7 = 従来どおり）
extern float P_accel_angle, P_gyro_rate;   // 加速度の角度・ジャイロ（フィルタの前）[deg, deg/s]

// Complementary filter coefficient (tune if needed)
#define COMP_ALPHA 0.98f
// COMP_TAU [s] をビルドで定義すると α = τ/(τ+dt) を毎回計算（読み取り周期を変えるとき用。Pend_2026 は CMakeLists.txt で 0.49s）

extern uint32_t t_end_imu;
// imu_update の点検用の回数（累計）: I2C 失敗, スパイクの置き換え P/Pd, 生の値が前回と同じ gyro/accel
extern volatile uint32_t imu_n_err, imu_n_spk_p, imu_n_spk_pd, imu_n_same_g, imu_n_same_a;

void mpu6050_reset(void);
float get_P_angle(void);      // accel only (used in Calibration)
float get_P_angle_dot(void);  // gyro only  (used in Calibration)
void  imu_update(void);       // both sensors + complementary filter (use in control)
void Calibration(void);
void imu_init(void);
