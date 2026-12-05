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

// Complementary filter coefficient (tune if needed)
#define COMP_ALPHA 0.98f
// COMP_TAU [s] をビルドで定義すると α = τ/(τ+dt) を毎回計算（読み取り周期を変える test_codes 用、Pend_2026 では未定義）

extern uint32_t t_end_imu;

void mpu6050_reset(void);
float get_P_angle(void);      // accel only (used in Calibration)
float get_P_angle_dot(void);  // gyro only  (used in Calibration)
void  imu_update(void);       // both sensors + complementary filter (use in control)
void Calibration(void);
void imu_init(void);
