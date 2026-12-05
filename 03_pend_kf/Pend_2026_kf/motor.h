#pragma once

#include "config.h"

typedef enum {
    MOTOR_STOP = 0,
    MOTOR_CCW  = 1,
    MOTOR_CW   = 2,
} MotorMode;

// Motor state
extern MotorMode Motor_Mode;
extern uint  pwm1_slice_num, pwm2_slice_num, pwm3_slice_num, pwm4_slice_num;
extern float volts;
extern int   pwm_value, pwm_value2;

// Control parameters
extern float balance;   // USB の bal=X で変更可
extern float k_gain;    // K 全体の倍率。USB の kg=X で変更可
extern float l_ccw, l_cw;   // 左モーターの電圧の倍率（向き別）。USB の lccw=X / lcw=X で変更可
extern volatile int kf_ctrl;   // 制御に使う状態 0: 今の処理 / 1: 全体 KF。USB の kf=X で変更可
extern float K[4];
extern float deg2rad, rad2deg;

// Timer handles
extern float feedback_rate;
extern struct repeating_timer timer_control;
extern struct repeating_timer timer_standing;
extern bool cancelled_control;
extern bool cancelled_standing;

extern uint32_t t_end_control;

// Shared state
extern int  cnt_main;
extern bool control_ready;
extern bool ctrl_running;

bool Control_Pendulum(struct repeating_timer* t);   // 10ms タイマー: ctrl_tick を立てるだけ
void Control_Step(void);                             // メインループで imu_update() の直後に呼ぶ
extern volatile bool     ctrl_tick;      // 制御周期のフラグ（タイマーが立て、メインループが下ろす）
extern volatile uint32_t ctrl_overrun;   // フラグの取りこぼし回数（メインループが周期内に終わらなかった）
extern volatile uint32_t ctrl_tick_us;   // フラグを立てた時刻 [us]（メインループが拾うまでの待ちの計測用）
// 正弦波の加算（周波数応答の測定用、motor.c）
extern volatile float inj_amp;     // 振幅 [V]
extern volatile float inj_req_f;   // core1 → core0 の要求（周波数 [Hz]、負は要求なし）
extern volatile int   inj_req_sw;  // core1 → core0 の要求（1 掃引開始 / 0 停止、負は要求なし）
extern float inj_freq, inj_v;      // 今の周波数 [Hz]・足した値 [V]
bool checkStanding(struct repeating_timer* t);
void motor_pwm_init(void);
