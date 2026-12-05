#include "motor.h"
#include "imu.h"
#include "encoder.h"
#include "kf.h"

// Motor state
MotorMode Motor_Mode = MOTOR_STOP;
uint  pwm1_slice_num, pwm2_slice_num, pwm3_slice_num, pwm4_slice_num;
float volts;
int   pwm_value = 0, pwm_value2 = 0;

// Control parameters
// 釣り合い角 [deg]（CCW=正）。USB の bal=X で変更可
//   旧 5.7°: 吊り下げ安定平衡点84.3°から導出 (90°-84.3°=5.7°)
//   2026-10-12 床で手で釣り合わせると旧設定の表示 P≈+5° → 10.7°（キャリブ時の寝かせ方でずれる可能性）
//   2026-10-12 床で倒立させながら bal= で詰めて 8.8°
//   2026-10-21 9.0°（ユーザー指示）
//   2026-10-22 10.6°（ケーブル付きの値。Pico W でケーブルをなくしたら見直す）
float balance = 10.6f;
// LQR（linearAnalysis.py, 実測パラメータ, Q=diag[100,1,10,1], R=50）: P_angle, P_angle_dot, W_angle, W_angle_dot
// 符号は sign_check で実機確認済み（前に傾くと前に進む向き）。旧 {120, 60, 1, 1.5} は K の符号が逆だが、当時は PWM の設定なども逆だったので全体では正しかった（ユーザー 2026-10-24）
// 2026-10-18 制御周期 1ms の離散 LQR（ZOH、Q·T・R·T）に変更（ユーザー指示）。連続設計 {−37.0, −4.85, −0.316, −0.617} との差 約1%
// 2026-10-18 R=10 → 50 に（極を遅く: 最速 −18.9 → −12.1。共振入りモデルで 6.6Hz の極が −4.3 と減衰、ユーザー指示）。R=10 は {−36.666, −4.806, −0.3121, −0.6108}
float K[4]    = { -26.386f, -3.398f, -0.1401f, -0.4182f };
// K 全体の倍率。USB の kg=X で変更可
//   2026-10-12 机の上で 5.3Hz の振動。シミュ（低速同定モーター −1.8ω+73V）では ×0.8 以下で安定
//   2026-10-22 1.0（pend_config.txt に合わせる。床で 1.1 との差はほぼなし）
float k_gain  = 1.0f;
// 左モーターの電圧の倍率（向き別）。USB の lccw=X / lcw=X で変更可。左右の車輪の動きの差を合わせる
//   2026-10-21 左が前に出て右へ進む傾向（ユーザー観察）
//   2026-10-22 0.6/0.8（pend_config.txt に合わせる）
float l_ccw   = 0.6f;
float l_cw    = 0.8f;
// 制御に使う状態。USB の kf=X で変更可
//   0: 今の処理（相補フィルタ・移動平均 MA70）  1: 全体 KF の x̂k|k（2026-10-23 Step C）
//   2026-10-23 初期値 0 → 1（kf=1 で 1.2Hz の揺れが消え P σ 約 1/2〜1/3、ユーザー判断）
volatile int kf_ctrl = 1;
float deg2rad = PI / 180.0f;
float rad2deg = 180.0f / PI;

// Timers
float feedback_rate = 0.01f;
struct repeating_timer timer_control;
struct repeating_timer timer_standing;
bool cancelled_control;
bool cancelled_standing;

// Shared state
int  cnt_main     = 0;
bool control_ready = false;
bool ctrl_running  = false;   // 転倒で false（保持）→ main で青ボタン1秒長押しで再開

// Internal timing
static uint32_t t_start_control;
uint32_t t_end_control;

// FIN=RIN=MAX: BD6212HFP brake mode
static void apply_brake(void) {
    pwm_set_chan_level(pwm1_slice_num, PWM_CHAN_A, PWM_MAX);
    pwm_set_chan_level(pwm2_slice_num, PWM_CHAN_B, PWM_MAX);
    pwm_set_chan_level(pwm3_slice_num, PWM_CHAN_A, PWM_MAX);
    pwm_set_chan_level(pwm4_slice_num, PWM_CHAN_B, PWM_MAX);
}

//=========================================================
// Control timer callback (10ms): フラグを立てるだけ
//   メインループが ctrl_tick を見て imu_update() → Control_Step() の順に実行（IMU と制御を同期）
//   前のフラグが未処理のまま次が来たら ctrl_overrun を数える
//=========================================================
volatile bool     ctrl_tick    = false;
volatile uint32_t ctrl_overrun = 0;
volatile uint32_t ctrl_tick_us = 0;

bool Control_Pendulum(struct repeating_timer* t) {
    if (ctrl_tick) ctrl_overrun++;
    ctrl_tick_us = time_us_32();
    ctrl_tick = true;
    return true;
}

//=========================================================
// 正弦波の加算（周波数応答の測定用）: volts に inj_amp·sin(2π·inj_freq·t) を足す
//   inj_f=X で周波数を固定、sweep=1 で SWEEP_F を各 SWEEP_SEC 秒ずつ順に（終わったら 0）。転倒で止める
//=========================================================
static const float SWEEP_F[] = { 3.0f, 5.0f, 8.0f, 10.0f, 12.0f, 15.0f };
#define SWEEP_NUM ((int)(sizeof(SWEEP_F) / sizeof(SWEEP_F[0])))
#define SWEEP_SEC 4
volatile float inj_amp   = 0.0f;   // 振幅 [V]（USB の inj_a=X）
volatile float inj_req_f = -1.0f;  // core1 からの要求: 周波数 [Hz]（0 で止める、負は要求なし）
volatile int   inj_req_sw = -1;    // core1 からの要求: 1 で掃引開始、0 で止める（負は要求なし）
float inj_freq = 0.0f;             // 今の周波数 [Hz]（0 = 入れていない）
float inj_v    = 0.0f;             // 今の周期に足した値 [V]
static float inj_phase = 0.0f;
static int   sweep_i   = -1;       // 掃引中の番号（−1 = 掃引していない）
static int   sweep_n   = 0;

static void inj_set(float f) {
    inj_freq  = f;
    inj_phase = 0.0f;
}

static float inj_update(void) {
    if (inj_req_sw >= 0) {
        sweep_i = inj_req_sw ? 0 : -1;
        sweep_n = 0;
        inj_set(inj_req_sw ? SWEEP_F[0] : 0.0f);
        inj_req_sw = -1;
    }
    if (inj_req_f >= 0.0f) {
        sweep_i = -1;
        inj_set(inj_req_f);
        inj_req_f = -1.0f;
    }
    if (sweep_i >= 0 && ++sweep_n >= MS_TO_N(SWEEP_SEC * 1000)) {
        sweep_n = 0;
        if (++sweep_i >= SWEEP_NUM) sweep_i = -1;
        inj_set(sweep_i >= 0 ? SWEEP_F[sweep_i] : 0.0f);
    }
    if (inj_freq <= 0.0f) return 0.0f;
    inj_phase += 2.0f * PI * inj_freq * (CTRL_PERIOD_US * 1.0e-6f);
    if (inj_phase >= 2.0f * PI) inj_phase -= 2.0f * PI;
    return inj_amp * sinf(inj_phase);
}

//=========================================================
// Main control step (main loop から 10ms 毎、imu_update() の直後に呼ぶ)
//=========================================================
void Control_Step(void) {
    uint32_t status = save_and_disable_interrupts();

    t_start_control = time_us_32();

    // imu_update() was called just before — P_angle_ave is up to date
    W_angle     = get_W_angle();
    W_angle_dot = get_W_angle_dot();

    // Fall detection: stop motors if tilt exceeds threshold（停止は保持、再開は青ボタン）
    if (fabsf(P_angle_ave - balance) > FALL_THRESHOLD) ctrl_running = false;
    if (!ctrl_running) {
        volts = 0.0f;
        sweep_i = -1;
        inj_set(0.0f);
        inj_v = 0.0f;
        Motor_Mode = MOTOR_STOP;
        apply_brake();
        gpio_put(LED_RED,  1);   // LED_BLUE は停止中 main が再開ボタン表示に使う
        t_end_control = time_us_32() - t_start_control;
        restore_interrupts(status);
        return;
    }

    if (kf_ctrl) {   // kf_update() を直前に呼んである（kf_x は今の周期の観測まで反映）[rad, rad/s]
        volts = (-k_gain) * (K[0] * kf_x[0] + K[1] * kf_x[2] + K[2] * kf_x[1] + K[3] * kf_x[3]);
    } else {
        volts = (-k_gain) * (K[0] * (P_angle_ave - balance) + K[1] * P_angle_dot_ave
                + K[2] * W_angle_ave + K[3] * W_angle_dot_ave) * deg2rad;
    }
    inj_v  = inj_update();
    volts += inj_v;
    if (volts >  V_LIMIT) volts =  V_LIMIT;
    if (volts < -V_LIMIT) volts = -V_LIMIT;

    if (volts > 0.0f) {
        Motor_Mode = MOTOR_CCW;
    } else if (volts < 0.0f) {
        Motor_Mode = MOTOR_CW;
        volts = -volts;
    } else {
        Motor_Mode = MOTOR_STOP;
    }

    float scale    = (Motor_Mode == MOTOR_CW) ? PWM_VOLT_SCALE_CW    : PWM_VOLT_SCALE_CCW;
    float offset_R = (Motor_Mode == MOTOR_CW) ? PWM_VOLT_OFFSET_R_CW : PWM_VOLT_OFFSET_R_CCW;
    float offset_L = (Motor_Mode == MOTOR_CW) ? PWM_VOLT_OFFSET_L_CW : PWM_VOLT_OFFSET_L_CCW;
    pwm_value  = (int)(volts * scale + offset_R);   // 右モーター
    float l_gain   = (Motor_Mode == MOTOR_CW) ? l_cw : l_ccw;
    pwm_value2 = (int)(volts * l_gain * scale + offset_L);   // 左モーター
    if (pwm_value  > PWM_MAX) pwm_value  = PWM_MAX;
    if (pwm_value2 > PWM_MAX) pwm_value2 = PWM_MAX;

    if (Motor_Mode == MOTOR_CCW) {          // CCW: FIN=PWM, RIN=0
        gpio_put(LED_BLUE, 1);
        gpio_put(LED_RED,  0);
        pwm_set_chan_level(pwm1_slice_num, PWM_CHAN_A, pwm_value);
        pwm_set_chan_level(pwm2_slice_num, PWM_CHAN_B, 0);
        pwm_set_chan_level(pwm3_slice_num, PWM_CHAN_A, pwm_value2);
        pwm_set_chan_level(pwm4_slice_num, PWM_CHAN_B, 0);
    } else if (Motor_Mode == MOTOR_CW) {   // CW: FIN=0, RIN=PWM
        gpio_put(LED_BLUE, 0);
        gpio_put(LED_RED,  1);
        pwm_set_chan_level(pwm1_slice_num, PWM_CHAN_A, 0);
        pwm_set_chan_level(pwm2_slice_num, PWM_CHAN_B, pwm_value);
        pwm_set_chan_level(pwm3_slice_num, PWM_CHAN_A, 0);
        pwm_set_chan_level(pwm4_slice_num, PWM_CHAN_B, pwm_value2);
    } else {                               // STOP: FIN=RIN=1 -> brake (BD6212HFP)
        gpio_put(LED_BLUE, 0);
        gpio_put(LED_RED,  0);
        apply_brake();
    }

    cnt_main = (cnt_main + 1) % MS_TO_N(1000);          // LED25 を 1 秒周期で点滅
    gpio_put(LED_25, cnt_main >= MS_TO_N(500) ? 1 : 0);

    t_end_control = time_us_32() - t_start_control;

    restore_interrupts(status);
}

//=========================================================
// Standing check callback (1ms timer)
//=========================================================
bool checkStanding(struct repeating_timer* t) {
    // P_angle_ave: 32-bit float, ARM atomic read — no interrupt lock needed
    if ((P_angle_ave > balance - 0.5f) && (P_angle_ave < balance + 0.5f))
        gpio_put(LED_YELLOW, 1);
    else
        gpio_put(LED_YELLOW, 0);
    return true;
}

//=========================================================
// PWM initialization for motor driver (BD6212HFP)
// Initial state: both FIN/RIN = MAX -> brake
//=========================================================
void motor_pwm_init(void) {
    gpio_set_function(MotorR_FIN, GPIO_FUNC_PWM);
    gpio_set_function(MotorR_RIN, GPIO_FUNC_PWM);
    pwm1_slice_num = pwm_gpio_to_slice_num(MotorR_FIN);
    pwm2_slice_num = pwm_gpio_to_slice_num(MotorR_RIN);
    pwm_set_clkdiv(pwm1_slice_num, 12.1875f);
    pwm_set_wrap(pwm1_slice_num, PWM_MAX);
    pwm_set_clkdiv(pwm2_slice_num, 12.1875f);
    pwm_set_wrap(pwm2_slice_num, PWM_MAX);
    pwm_set_chan_level(pwm1_slice_num, PWM_CHAN_A, PWM_MAX);
    pwm_set_chan_level(pwm2_slice_num, PWM_CHAN_B, PWM_MAX);
    pwm_set_enabled(pwm1_slice_num, true);
    pwm_set_enabled(pwm2_slice_num, true);

    gpio_set_function(MotorL_FIN, GPIO_FUNC_PWM);
    gpio_set_function(MotorL_RIN, GPIO_FUNC_PWM);
    pwm3_slice_num = pwm_gpio_to_slice_num(MotorL_FIN);
    pwm4_slice_num = pwm_gpio_to_slice_num(MotorL_RIN);
    pwm_set_clkdiv(pwm3_slice_num, 12.1875f);
    pwm_set_wrap(pwm3_slice_num, PWM_MAX);
    pwm_set_clkdiv(pwm4_slice_num, 12.1875f);
    pwm_set_wrap(pwm4_slice_num, PWM_MAX);
    pwm_set_chan_level(pwm3_slice_num, PWM_CHAN_A, PWM_MAX);
    pwm_set_chan_level(pwm4_slice_num, PWM_CHAN_B, PWM_MAX);
    pwm_set_enabled(pwm3_slice_num, true);
    pwm_set_enabled(pwm4_slice_num, true);
}
