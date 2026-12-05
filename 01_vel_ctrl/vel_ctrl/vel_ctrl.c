// vel_ctrl.c
// 車輪速度PI制御テスト (右モーターのみ)
//
// シリアルコマンド (USB CDC, PCからはCOMポート):
//   数値\n        → omega_ref [rad/s] を設定
//   kp=X\n       → Kp を設定
//   ki=X\n       → Ki を設定
//   vlimit=X\n   → 電圧リミット [V] を設定
//   off_ccw=X\n  → 不感帯補償オフセット CCW [PWM count] を設定
//   off_cw=X\n   → 不感帯補償オフセット CW  [PWM count] を設定
//   profile=X\n  → 0: 一定値ステップ / 1: 矩形波軌道 / 2: 三角波軌道 / 3: 繰り返し（撮影用）
//   prof_amp=X\n → 軌道の振幅 [rad/s] (0 < X <= OMEGA_MAX)
//   obs_p=X\n    → 速度オブザーバの極 [rad/s] (5〜500、停止中のみ)
//   fb=X\n       → 制御に使う速度 0: ω（50ms差分+MA70） / 1: ω̂（2状態） / 2: ω̂3（3状態KF）（停止中のみ）。ログには全部を出力
//   sf_v=X\n     → 静止摩擦補償の電圧 [V] (0〜1、0で無効)
//   sf_n=X\n     → 静止摩擦補償を切るまでの移動量 [count] (1〜400)
//   aw=X\n       → ワインドアップ対策 1:有効（バックカリキュレーション） 0:無効
//   aw_kt=X\n    → バックカリキュレーションのゲイン Kt [1/s] (0〜100、初期値1.0)
//   kf_qc=X\n    → オブザーバのゲインを定常カルマンゲインにする（プロセスノイズ強度 qc [rad²/s³]、停止中のみ）
//                  0 で極配置（obs_p）に戻す。obs_p=X を送っても極配置に戻る
//   kf3_qc=X\n   → 3状態KF（θ, ω, d）の加速度ノイズ強度 qc [rad²/s³]（停止中のみ、初期値1）
//   kf3_qd=X\n   → 3状態KF の外乱ノイズ強度 qd [V²/s]（停止中のみ、初期値0.1）
//                  3状態KF は常に計算（ログ7・8列目 omega_hat3, d_hat）。fb=2 のとき制御に使う
//   stall_d=X\n  → 安全停止の外乱しきい値 [V]（0で無効、初期値1.5）。|d̂| > X かつ |ω̂3| < OBS_WS が
//                  STALL_MS 続いたらモーター停止（ストール: 電源断・拘束）。#STALL を出力し赤LED点灯
// vel_ctrl.py 起動時に vel_ctrl_config.txt の値を自動送信
//
// 目標軌道モード: 青ボタンで開始し、PROF_SEG_MS×4 経過で自動停止(ブレーキ)
//   停止後も END_LOG_MS（0.5s）はブレーキのまま記録を続ける（ω_ref=0, V=0 として出力）
//   1 (矩形波): PROF_SEG_MS ごとに 0 → +prof_amp → 0 → -prof_amp [rad/s] と切り替え
//   2 (三角波): 0 → +prof_amp → 0 → -prof_amp → 0 の各点を PROF_SEG_MS 間隔で直線補間
//   3 (繰り返し): +prof_amp (REP_RUN_MS) → 0 (REP_REST_MS) → -prof_amp → 0 を止めるまで繰り返す（自動停止なし）
//
// GP25 onboard LED: 500ms点滅でWatchdog代わり（フリーズ確認用）
//
// 制御は1msタイマー割り込み(ctrl_cb)で実行。ログは LOG_DIV 周期ごとに間引いて
// リングバッファ経由でメインループからprintf（出力は従来どおり10ms毎）
// エンコーダ読み取り 50us（enc_miss で取りこぼし0を確認した100us以下）
// 角速度: 従来(10ms周期: 5サンプル差分50ms + MA7)と同じ時間幅を1msで再現
//         50ms差分 + 70点MA（遅れ約60ms）。カウント整数で計算し誤差の蓄積なし

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/timer.h"
#include "hardware/sync.h"

// ピン定義
#define MotorR_FIN    12
#define MotorR_RIN    13
#define MotorL_FIN    14
#define MotorL_RIN    15
#define BUTTON_BLUE   19
#define LED_YELLOW    20
#define LED_BLUE      21
#define LED_RED       22
#define LED_ONBOARD   25   // GP25 onboard LED
#define ENC_A         16
#define ENC_B         17

// PWM
#define PWM_MAX              1023
#define PWM_VOLT_SCALE_CCW   215.1f
#define PWM_VOLT_SCALE_CW    210.9f

// エンコーダ・角速度
#define ENC_PERIOD_US    50
#define ENC_RAD_PER_CNT  (0.9f * 3.14159265f / 180.0f)
#define DIFF_N           50      // 差分幅 50サンプル = 50ms
#define ANG_BUF          (DIFF_N + 1)
#define W_DOT_MA_SIZE    70      // MA 70点 = 70ms
#define OMEGA_SCALE      (ENC_RAD_PER_CNT / (DIFF_N * CTRL_DT * W_DOT_MA_SIZE))

// 固定パラメータ
#define CTRL_PERIOD_US 1000
#define CTRL_PERIOD_MS 1
#define CTRL_DT    0.001f
#define OMEGA_MAX  27.0f
#define LOG_DIV    10            // ログ出力は 10 周期 (10ms) 毎

// PI制御パラメータ: シリアルコマンドまたはvel_ctrl_config.txtで変更可能
static volatile float kp      = 0.100f;
static volatile float ki      = 1.000f;
static volatile float v_limit = 3.0f;
static volatile float off_ccw = 170.0f;   // 不感帯補償オフセット R_CCW [PWM count]
static volatile float off_cw  =  80.0f;   // 不感帯補償オフセット R_CW  [PWM count]

static volatile bool g_stop_cmd  = false;  // "stop" シリアルコマンドフラグ

// ---- エンコーダ ----
static volatile int encoder_value = 0;
static int enc_code = 0;
static const int enc_table[16] = { 0,1,-1,0,-1,0,0,1,1,0,0,-1,0,-1,1,0 };
static struct repeating_timer timer_enc;

static bool encoder_cb(struct repeating_timer *t) {
    uint32_t st = save_and_disable_interrupts();
    int a = gpio_get(ENC_A), b = gpio_get(ENC_B);
    enc_code = ((enc_code << 2) | ((b << 1) | a)) & 0xf;
    encoder_value += enc_table[enc_code];
    restore_interrupts(st);
    return true;
}

// ---- 角速度バッファ（カウント整数で保持） ----
static int ah[ANG_BUF];            // エンコーダカウント履歴
static int aidx = 0, hist_cnt = 0;
static int wd_buf[W_DOT_MA_SIZE];  // DIFF_N 差分 [count]
static int wd_sum = 0, wd_idx = 0;

static void reset_omega_buf(void) {
    for (int i = 0; i < ANG_BUF;       i++) ah[i]     = 0;
    for (int i = 0; i < W_DOT_MA_SIZE; i++) wd_buf[i] = 0;
    aidx = 0; hist_cnt = 0; wd_sum = 0; wd_idx = 0;
}

static float get_omega(int cnt) {
    ah[aidx] = cnt;
    aidx = (aidx + 1) % ANG_BUF;
    if (hist_cnt < ANG_BUF) hist_cnt++;
    int raw = 0;
    if (hist_cnt >= ANG_BUF) {
        int cur  = ah[(aidx - 1 + ANG_BUF) % ANG_BUF];
        int prev = ah[aidx];
        raw = cur - prev;
    }
    wd_sum -= wd_buf[wd_idx];
    wd_buf[wd_idx] = raw;
    wd_sum += raw;
    wd_idx = (wd_idx + 1) % W_DOT_MA_SIZE;
    return (float)wd_sum * OMEGA_SCALE;
}

// ---- モーター ----
static uint slice_R;
static uint slice_L_FIN, slice_L_RIN;

static void motor_init(void) {
    gpio_set_function(MotorR_FIN, GPIO_FUNC_PWM);
    gpio_set_function(MotorR_RIN, GPIO_FUNC_PWM);
    slice_R = pwm_gpio_to_slice_num(MotorR_FIN);
    pwm_set_wrap(slice_R, PWM_MAX);
    pwm_set_chan_level(slice_R, PWM_CHAN_A, 0);
    pwm_set_chan_level(slice_R, PWM_CHAN_B, 0);
    pwm_set_enabled(slice_R, true);

    // 左モーター: ブレーキ (FIN=RIN=MAX)
    gpio_set_function(MotorL_FIN, GPIO_FUNC_PWM);
    gpio_set_function(MotorL_RIN, GPIO_FUNC_PWM);
    slice_L_FIN = pwm_gpio_to_slice_num(MotorL_FIN);
    slice_L_RIN = pwm_gpio_to_slice_num(MotorL_RIN);
    pwm_set_wrap(slice_L_FIN, PWM_MAX);
    pwm_set_wrap(slice_L_RIN, PWM_MAX);
    pwm_set_chan_level(slice_L_FIN, PWM_CHAN_A, PWM_MAX);
    pwm_set_chan_level(slice_L_RIN, PWM_CHAN_B, PWM_MAX);
    pwm_set_enabled(slice_L_FIN, true);
    pwm_set_enabled(slice_L_RIN, true);
}

// 戻り値: 実際に出した PWM を電圧換算した値 V_eff（オフセット込み、ブレーキ時 0）
static float motor_set_R(float V) {
    if (V > 0.0f) {
        int pwm = (int)(V * PWM_VOLT_SCALE_CCW + off_ccw);
        if (pwm > PWM_MAX) pwm = PWM_MAX;
        pwm_set_chan_level(slice_R, PWM_CHAN_A, (uint16_t)pwm);
        pwm_set_chan_level(slice_R, PWM_CHAN_B, 0);
        return (float)pwm / PWM_VOLT_SCALE_CCW;
    } else if (V < 0.0f) {
        int pwm = (int)((-V) * PWM_VOLT_SCALE_CW + off_cw);
        if (pwm > PWM_MAX) pwm = PWM_MAX;
        pwm_set_chan_level(slice_R, PWM_CHAN_A, 0);
        pwm_set_chan_level(slice_R, PWM_CHAN_B, (uint16_t)pwm);
        return -(float)pwm / PWM_VOLT_SCALE_CW;
    } else {
        pwm_set_chan_level(slice_R, PWM_CHAN_A, PWM_MAX);
        pwm_set_chan_level(slice_R, PWM_CHAN_B, PWM_MAX);
        return 0.0f;
    }
}

// ---- 速度オブザーバ（2状態＋摩擦補償）: 並行計算してログに出すだけ、制御には未使用 ----
// モデル（wheel_ident, 低速域・空転）: θ̇ = ω, ω̇ = −a ω + b (V_eff − Vf·sgn ω)
// 現在推定型: x⁻ = Ad x̂ + Bd u,  x̂ = x⁻ + L (θ_enc − θ⁻)
//   摩擦補償（Karnopp型の静止摩擦）:
//     |ω̂| ≥ ω_s             → u = V_eff − Vf·sgn(ω̂)
//     |ω̂| < ω_s, |V_eff| ≤ Vf → 張り付き: ω⁻ = 0, θ⁻ = θ̂
//     |ω̂| < ω_s, |V_eff| > Vf → u = V_eff − Vf·sgn(V_eff)
//   （旧: u = V_eff − Vf·sat(ω̂/ω_s) は停止中に ω̂ が 0.22rad/s で釣り合った）
//   L は (I − L C) Ad の極を z = exp(−p T)（重根）に置いて計算（observer_design.py と同じ）
#define OBS_A    1.8f      // 1/τ
#define OBS_B    73.0f     // K/τ
#define OBS_VF   0.30f     // クーロン摩擦 [V]
#define OBS_WS   0.5f      // 静止摩擦を判定する速度幅 [rad/s]
static volatile float obs_p = 50.0f;   // オブザーバ極 [rad/s]（シリアル obs_p=X）
static volatile int   fb_sel = 0;      // 制御に使う速度 0: ω / 1: ω̂ / 2: ω̂3（シリアル fb=X）
static float obs_a12, obs_a22, obs_b1, obs_b2, obs_l1, obs_l2;
static float obs_th = 0.0f, obs_w = 0.0f, obs_u = 0.0f;
static bool  obs_stick = true;

static void obs_design(float p) {
    obs_a22 = expf(-OBS_A * CTRL_DT);
    obs_a12 = (1.0f - obs_a22) / OBS_A;
    obs_b2  = OBS_B * obs_a12;
    obs_b1  = OBS_B / OBS_A * (CTRL_DT - obs_a12);
    // L = φ(Ad) O⁻¹ [0 1]ᵀ,  φ(Ad) = Ad² − 2z Ad + z² I,  O = [C Ad; C Ad²]
    float z   = expf(-p * CTRL_DT);
    float p11 = 1.0f - 2.0f * z + z * z;
    float p12 = obs_a12 * (1.0f + obs_a22) - 2.0f * z * obs_a12;
    float p22 = obs_a22 * obs_a22 - 2.0f * z * obs_a22 + z * z;
    float v1  = -1.0f / obs_a22;
    float v2  = 1.0f / (obs_a12 * obs_a22);
    obs_l1 = p11 * v1 + p12 * v2;
    obs_l2 = p22 * v2;
}

// 定常（時不変）カルマンゲイン: L を極配置の代わりにノイズ強度から決める（kf_design.py と同じ式）
//   観測ノイズ R = q²/12（0.9° 量子化）、プロセスノイズ: ω̇ に白色加速度（強度 qc [rad²/s³]）
//   Qd = qc [[T³/3, T²/2], [T²/2, T]]
//   リカッチ漸化式を収束まで回す: P⁻ = A P Aᵀ + Qd, S = P⁻₀₀ + R, L = P⁻[:,0]/S, P = P⁻ − L P⁻[0,:]
//   停止中のコマンド処理でのみ実行（double で数千回、約1秒以内）
static volatile float kf_qc = 0.0f;   // 0: 極配置（obs_p）、>0: 定常カルマン（シリアル kf_qc=X）

static int kf_design(double qc) {
    obs_design(obs_p);                // Ad, Bd を設定（L は下で上書き）
    const double T  = CTRL_DT;
    const double q  = ENC_RAD_PER_CNT;
    const double Rn = q * q / 12.0;
    const double a12 = obs_a12, a22 = obs_a22;
    const double q11 = qc * T * T * T / 3.0, q12 = qc * T * T / 2.0, q22 = qc * T;
    double p11 = 1e-3, p12 = 0.0, p22 = 1.0;
    double l1 = 0.0, l2 = 0.0;
    int it;
    for (it = 0; it < 50000; it++) {
        // P⁻ = A P Aᵀ + Q,  A = [[1, a12], [0, a22]]
        double m11 = p11 + 2.0 * a12 * p12 + a12 * a12 * p22 + q11;
        double m12 = a22 * (p12 + a12 * p22) + q12;
        double m22 = a22 * a22 * p22 + q22;
        double S   = m11 + Rn;
        double n1  = m11 / S, n2 = m12 / S;
        p11 = m11 - n1 * m11;
        p12 = m12 - n1 * m12;
        p22 = m22 - n2 * m12;
        double d = fabs(n1 - l1) + fabs(n2 - l2) / 100.0;
        l1 = n1; l2 = n2;
        if (it > 100 && d < 1e-12) break;
    }
    obs_l1 = (float)l1;
    obs_l2 = (float)l2;
    return it;
}

static void obs_reset(int cnt) {
    obs_th = (float)cnt * ENC_RAD_PER_CNT;
    obs_w  = 0.0f;
    obs_u  = 0.0f;
    obs_stick = true;
}

static float obs_update(int cnt) {
    float y = (float)cnt * ENC_RAD_PER_CNT;
    float thm, wm;
    if (obs_stick) {
        thm = obs_th;
        wm  = 0.0f;
    } else {
        thm = obs_th + obs_a12 * obs_w + obs_b1 * obs_u;
        wm  = obs_a22 * obs_w + obs_b2 * obs_u;
    }
    float e = y - thm;
    obs_th = thm + obs_l1 * e;
    obs_w  = wm  + obs_l2 * e;
    return obs_w;
}

// 次周期の入力: 今回出した V_eff から摩擦分を差し引く（Karnopp型）
static void obs_set_input(float v_eff) {
    if (fabsf(obs_w) >= OBS_WS) {
        obs_stick = false;
        obs_u = v_eff - (obs_w > 0.0f ? OBS_VF : -OBS_VF);
    } else if (fabsf(v_eff) <= OBS_VF) {
        obs_stick = true;
        obs_u = 0.0f;
    } else {
        obs_stick = false;
        obs_u = v_eff - (v_eff > 0.0f ? OBS_VF : -OBS_VF);
    }
}

// ---- 3状態 定常カルマンフィルタ（θ, ω, d）: 並行計算してログに出すだけ、制御には未使用 ----
// モデル: ω̇ = −a ω + b (u + d),  ḋ = w_d（入力外乱 [V] のランダムウォーク）。kf3_design.py と同じ
//   d がモデルずれ・摩擦誤差・ストール（エンコーダ停止）を吸収する。張り付き判定は V_eff + d̂ で行う
//   Qd: ω̇ に白色加速度 qc [rad²/s³]、ḋ に白色ノイズ qd [V²/s]。a を無視した近似式（Van Loan 厳密解と L が 0.1% 以内で一致）
//   基準 qc=1, qd=0.1 → L=[0.1282, 8.794, 2.059]（kf3_design.py）
static volatile float kf3_qc = 1.0f;   // シリアル kf3_qc=X（停止中のみ）
static volatile float kf3_qd = 0.1f;   // シリアル kf3_qd=X（停止中のみ）
static float k3_l1, k3_l2, k3_l3;
static float k3_th = 0.0f, k3_w = 0.0f, k3_d = 0.0f, k3_u = 0.0f;
static bool  k3_stick = true;

static int kf3_design(double qc, double qd) {
    const double T   = CTRL_DT;
    const double b   = OBS_B;
    const double a22 = exp(-(double)OBS_A * T);
    const double a12 = (1.0 - a22) / OBS_A;
    const double b1  = b / OBS_A * (T - a12), b2 = b * a12;
    const double A[3][3] = { { 1.0, a12, b1 }, { 0.0, a22, b2 }, { 0.0, 0.0, 1.0 } };
    const double T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
    const double Q[3][3] = {
        { qc * T3 / 3.0 + qd * b * b * T5 / 20.0, qc * T2 / 2.0 + qd * b * b * T4 / 8.0, qd * b * T3 / 6.0 },
        { qc * T2 / 2.0 + qd * b * b * T4 / 8.0,  qc * T + qd * b * b * T3 / 3.0,        qd * b * T2 / 2.0 },
        { qd * b * T3 / 6.0,                      qd * b * T2 / 2.0,                     qd * T } };
    const double q  = ENC_RAD_PER_CNT;
    const double Rn = q * q / 12.0;
    double P[3][3] = { { 1e-3, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 } };
    double l[3] = { 0.0, 0.0, 0.0 };
    int it;
    for (it = 0; it < 50000; it++) {
        // P⁻ = A P Aᵀ + Q
        double AP[3][3], M[3][3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                AP[i][j] = A[i][0] * P[0][j] + A[i][1] * P[1][j] + A[i][2] * P[2][j];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                M[i][j] = AP[i][0] * A[j][0] + AP[i][1] * A[j][1] + AP[i][2] * A[j][2] + Q[i][j];
        double S = M[0][0] + Rn;
        double n[3] = { M[0][0] / S, M[1][0] / S, M[2][0] / S };
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                P[i][j] = M[i][j] - n[i] * M[0][j];
        double d = fabs(n[0] - l[0]) + (fabs(n[1] - l[1]) + fabs(n[2] - l[2])) / 100.0;
        l[0] = n[0]; l[1] = n[1]; l[2] = n[2];
        if (it > 100 && d < 1e-12) break;
    }
    k3_l1 = (float)l[0];
    k3_l2 = (float)l[1];
    k3_l3 = (float)l[2];
    return it;
}

static void kf3_reset(int cnt) {
    k3_th = (float)cnt * ENC_RAD_PER_CNT;
    k3_w  = 0.0f;
    k3_d  = 0.0f;
    k3_u  = 0.0f;
    k3_stick = true;
}

static float kf3_update(int cnt) {
    float y = (float)cnt * ENC_RAD_PER_CNT;
    float thm, wm;
    if (k3_stick) {
        thm = k3_th;
        wm  = 0.0f;
    } else {
        float ue = k3_u + k3_d;
        thm = k3_th + obs_a12 * k3_w + obs_b1 * ue;
        wm  = obs_a22 * k3_w + obs_b2 * ue;
    }
    float e = y - thm;
    k3_th = thm + k3_l1 * e;
    k3_w  = wm  + k3_l2 * e;
    k3_d  = k3_d + k3_l3 * e;
    return k3_w;
}

// 次周期の入力（Karnopp型）。張り付き判定は外乱込みの駆動電圧 V_eff + d̂
static void kf3_set_input(float v_eff) {
    float vd = v_eff + k3_d;
    if (fabsf(k3_w) >= OBS_WS) {
        k3_stick = false;
        k3_u = v_eff - (k3_w > 0.0f ? OBS_VF : -OBS_VF);
    } else if (fabsf(vd) <= OBS_VF) {
        k3_stick = true;
        k3_u = 0.0f;
    } else {
        k3_stick = false;
        k3_u = v_eff - (vd > 0.0f ? OBS_VF : -OBS_VF);
    }
}

// ---- 制御 (1msタイマー割り込み) ----
typedef struct { uint32_t t_ms; float omega_ref, omega, V, omega_hat, v_sf, omega_hat3, d_hat; } LogSample;
#define LOG_BUF 64
static LogSample log_buf[LOG_BUF];
static volatile uint32_t log_head = 0, log_tail = 0;   // head: ISR書込, tail: main読出
static volatile uint32_t log_drop = 0;

// 目標軌道 (0 → +AMP → 0 → -AMP → 0、PROF_SEG_MS 間隔)
#define PROF_SEG_MS  5000
#define END_LOG_MS   500     // 軌道終了（ブレーキ）後も記録を続ける時間 [ms]
#define PROF_NONE    0
#define PROF_SQUARE  1
#define PROF_TRI     2
#define PROF_REPEAT  3
#define REP_RUN_MS   2000    // 繰り返しモード: 回転の時間
#define REP_REST_MS  1000    // 繰り返しモード: 停止の時間
static const float prof_pts[5] = { 0.0f, 1.0f, 0.0f, -1.0f, 0.0f };   // 振幅で正規化した形
static volatile float prof_amp = 5.0f;   // 軌道の振幅 [rad/s]

static float prof_ref(uint32_t t_ms, int mode) {
    if (mode == PROF_REPEAT) {
        uint32_t ph = (t_ms - 1) % (2 * (REP_RUN_MS + REP_REST_MS));
        if (ph < REP_RUN_MS) return prof_amp;
        if (ph < REP_RUN_MS + REP_REST_MS) return 0.0f;
        if (ph < 2 * REP_RUN_MS + REP_REST_MS) return -prof_amp;
        return 0.0f;
    }
    if (mode == PROF_SQUARE) {
        uint32_t i = (t_ms - 1) / PROF_SEG_MS;
        return prof_amp * prof_pts[i < 4 ? i : 4];
    }
    uint32_t k = t_ms / PROF_SEG_MS;
    if (k >= 4) return prof_amp * prof_pts[4];
    float frac = (float)(t_ms % PROF_SEG_MS) / PROF_SEG_MS;
    return prof_amp * (prof_pts[k] + (prof_pts[k + 1] - prof_pts[k]) * frac);
}

static volatile bool  g_running   = false;
static volatile int   g_profile   = PROF_NONE;   // 目標軌道モード
static volatile bool  g_prof_done = false;   // 軌道終了 (ISR→main通知)
static volatile float g_omega_ref = 0.0f;
static float          v_integ     = 0.0f;
static uint32_t       ctrl_tick   = 0;
static struct repeating_timer timer_ctrl;

// ---- 静止摩擦補償（動き出し時だけ一時的に足す電圧） ----
// オブザーバが張り付き（停止）と判定し、かつ ω_ref ≠ 0 で |ω_ref| が減っていない（0から離れる向き
// または一定、符号反転も含む）とき sf_v·sgn(ω_ref) を PI 出力に足す。
// 張り付いた位置から ω_ref の向きに sf_n カウント進んだら切る。再び張り付いたら再度入れる。sf_v=0 で無効
// （|ω_ref| が0へ減少中は入れない: 止まりかけの車輪を押し出して停止・再発進を繰り返すのを防ぐ）
static volatile float sf_v = 0.0f;   // 補償電圧 [V]（シリアル sf_v=X）
static volatile int   sf_n = 10;     // 解除までの移動量 [count]（シリアル sf_n=X）
static volatile int   aw_on = 1;     // ワインドアップ対策 1:有効 0:無効（シリアル aw=X）
static volatile float aw_kt = 1.0f;  // バックカリキュレーションのゲイン Kt [1/s]（シリアル aw_kt=X）
static bool  sf_active   = false;
static int   sf_cnt0     = 0;

// ---- 安全停止（ストール検出）: 電圧をかけても動かない状態を 3状態KF の d̂ で検出 ----
//   正常ラン（矩形・三角 ±10/±20）では |ω̂3|<0.5 のときの |d̂| は最大1.06、ストール（V=3V）では約2.77V
#define STALL_MS 300
static volatile float stall_d = 1.5f;     // しきい値 [V]（シリアル stall_d=X、0で無効）
static volatile bool  g_stall_done = false;   // ストール停止 (ISR→main通知)
static uint32_t stall_ms = 0;
static float sf_ref_prev = 0.0f;

static float sf_update(int cnt) {
    float ref  = g_omega_ref;
    float d    = (ref > 0.0f) ? 1.0f : ((ref < 0.0f) ? -1.0f : 0.0f);
    bool  away = (fabsf(ref) >= fabsf(sf_ref_prev)) || (ref * sf_ref_prev < 0.0f);
    sf_ref_prev = ref;
    if (sf_v <= 0.0f || d == 0.0f) {
        sf_active = false;
        return 0.0f;
    }
    bool stick = (fb_sel == 2) ? k3_stick : obs_stick;   // 制御に使う推定器の張り付き判定
    if (!sf_active && stick && away) {
        sf_active = true;
        sf_cnt0   = cnt;
    }
    if (sf_active && (float)(cnt - sf_cnt0) * d >= (float)sf_n) sf_active = false;
    return sf_active ? sf_v * d : 0.0f;
}

// LOG_DIV 周期ごとにリングバッファへ記録
static void log_push(float omega, float V, float omega_hat, float v_sf) {
    if (ctrl_tick % LOG_DIV != 0) return;
    uint32_t next = (log_head + 1) % LOG_BUF;
    if (next == log_tail) {
        log_drop++;
    } else {
        log_buf[log_head] = (LogSample){ ctrl_tick * CTRL_PERIOD_MS, g_omega_ref, omega, V, omega_hat, v_sf, k3_w, k3_d };
        log_head = next;
    }
}

static bool ctrl_cb(struct repeating_timer *t) {
    if (!g_running) return true;
    ctrl_tick++;

    bool braking = false;
    if (g_profile != PROF_NONE) {
        uint32_t t_ms = ctrl_tick * CTRL_PERIOD_MS;
        if (g_profile == PROF_REPEAT) {
            g_omega_ref = prof_ref(t_ms, g_profile);
        } else if (t_ms > PROF_SEG_MS * 4 + END_LOG_MS) {
            g_running = false;
            motor_set_R(0.0f);
            g_prof_done = true;
            return true;
        } else if (t_ms > PROF_SEG_MS * 4) {
            braking = true;           // 軌道終了後: ブレーキのまま END_LOG_MS だけ記録を続ける
            g_omega_ref = 0.0f;
        } else {
            g_omega_ref = prof_ref(t_ms, g_profile);
        }
    }

    int   cnt       = encoder_value;
    float omega     = get_omega(cnt);
    float omega_hat = obs_update(cnt);
    kf3_update(cnt);

    if (braking) {
        float v_eff = motor_set_R(0.0f);
        obs_set_input(v_eff);
        kf3_set_input(v_eff);
        log_push(omega, 0.0f, omega_hat, 0.0f);
        return true;
    }

    if (stall_d > 0.0f && fabsf(k3_d) > stall_d && fabsf(k3_w) < OBS_WS) {
        stall_ms += CTRL_PERIOD_MS;
        if (stall_ms >= STALL_MS) {
            g_running = false;
            motor_set_R(0.0f);
            g_stall_done = true;
            return true;
        }
    } else {
        stall_ms = 0;
    }

    float w_fb = (fb_sel == 2) ? k3_w : (fb_sel == 1 ? omega_hat : omega);
    float e = g_omega_ref - w_fb;
    // ワインドアップ対策（aw=1）: バックカリキュレーション  vi += (Ki e + Kt (V_sat − V_unsat)) T
    //   飽和している分だけ積分を引き戻す（aw_design.py: 条件付き積分は Kp0.8 だと±10でも整定が遅くなった）
    float v_un  = kp * e + v_integ;
    float v_sat = v_un > v_limit ? v_limit : (v_un < -v_limit ? -v_limit : v_un);
    v_integ += (ki * e + (aw_on ? aw_kt * (v_sat - v_un) : 0.0f)) * CTRL_DT;
    if (v_integ >  v_limit) v_integ =  v_limit;
    if (v_integ < -v_limit) v_integ = -v_limit;

    float V = kp * e + v_integ;
    if (V >  v_limit) V =  v_limit;
    if (V < -v_limit) V = -v_limit;

    float v_sf = sf_update(cnt);
    V += v_sf;
    if (V >  v_limit) V =  v_limit;
    if (V < -v_limit) V = -v_limit;

    float v_eff = motor_set_R(V);
    obs_set_input(v_eff);
    kf3_set_input(v_eff);

    log_push(omega, V, omega_hat, v_sf);
    return true;
}

static void drain_log(void) {
    while (log_tail != log_head) {
        LogSample s = log_buf[log_tail];
        log_tail = (log_tail + 1) % LOG_BUF;
        printf("%lu,%.3f,%.4f,%.4f,%.4f,%.3f,%.4f,%.4f\n",
               (unsigned long)s.t_ms, s.omega_ref, s.omega, s.V, s.omega_hat, s.v_sf, s.omega_hat3, s.d_hat);
    }
}

// ---- シリアル入力 (USB CDC) ----
#define CMD_BUF_LEN 32
static char cmd_buf[CMD_BUF_LEN];
static int  cmd_len = 0;

// 1行受信したら true を返す。行内容は cmd_buf に格納される
static bool cmd_get_line(void) {
    int ch = getchar_timeout_us(0);
    if (ch == PICO_ERROR_TIMEOUT) return false;
    if (ch == '\r' || ch == '\n') {
        if (cmd_len == 0) return false;
        cmd_buf[cmd_len] = '\0';
        cmd_len = 0;
        return true;
    }
    if (ch == '\b' || ch == 127) { if (cmd_len > 0) cmd_len--; return false; }
    if (cmd_len < CMD_BUF_LEN - 1) cmd_buf[cmd_len++] = (char)ch;
    return false;
}

// "key=value" または数値を解釈してパラメータ更新
static void parse_cmd_line(void) {
    char *eq = strchr(cmd_buf, '=');
    if (eq) {
        *eq = '\0';
        float val = (float)atof(eq + 1);
        if      (strcmp(cmd_buf, "kp")     == 0) { kp      = val;                      printf("# kp=%.4f\n",      kp); }
        else if (strcmp(cmd_buf, "ki")     == 0) { ki      = val;                      printf("# ki=%.4f\n",      ki); }
        else if (strcmp(cmd_buf, "vlimit") == 0) { if (val > 0.1f) v_limit = val;      printf("# vlimit=%.2fV\n", v_limit); }
        else if (strcmp(cmd_buf, "off_ccw") == 0) { if (val >= 0.0f && val <= PWM_MAX) off_ccw = val; printf("# off_ccw=%.1f\n", off_ccw); }
        else if (strcmp(cmd_buf, "off_cw")  == 0) { if (val >= 0.0f && val <= PWM_MAX) off_cw  = val; printf("# off_cw=%.1f\n",  off_cw); }
        else if (strcmp(cmd_buf, "profile") == 0) { int m = (int)val; if (!g_running && m >= PROF_NONE && m <= PROF_REPEAT) g_profile = m; printf("# profile=%d\n", g_profile); }
        else if (strcmp(cmd_buf, "prof_amp") == 0) { if (!g_running && val > 0.0f && val <= OMEGA_MAX) prof_amp = val; printf("# prof_amp=%.2f\n", prof_amp); }
        else if (strcmp(cmd_buf, "aw") == 0) { if (val == 0.0f || val == 1.0f) aw_on = (int)val; printf("# aw=%d\n", aw_on); }
        else if (strcmp(cmd_buf, "aw_kt") == 0) { if (val >= 0.0f && val <= 100.0f) aw_kt = val; printf("# aw_kt=%.2f\n", aw_kt); }
        else if (strcmp(cmd_buf, "sf_v") == 0) { if (val >= 0.0f && val <= 1.0f) sf_v = val; printf("# sf_v=%.3f\n", sf_v); }
        else if (strcmp(cmd_buf, "sf_n") == 0) { if (val >= 1.0f && val <= 400.0f) sf_n = (int)val; printf("# sf_n=%d\n", sf_n); }
        else if (strcmp(cmd_buf, "fb") == 0) {
            if (!g_running && (val == 0.0f || val == 1.0f || val == 2.0f)) fb_sel = (int)val;
            printf("# fb=%d (%s)\n", fb_sel, fb_sel == 2 ? "omega_hat3" : (fb_sel ? "omega_hat" : "omega"));
        }
        else if (strcmp(cmd_buf, "stall_d") == 0) { if (val >= 0.0f && val <= 10.0f) stall_d = val; printf("# stall_d=%.2f\n", stall_d); }
        else if (strcmp(cmd_buf, "obs_p") == 0) {
            if (!g_running && val >= 5.0f && val <= 500.0f) { obs_p = val; kf_qc = 0.0f; obs_design(obs_p); }
            printf("# obs_p=%.1f (pole placement) L=[%.6f, %.4f]\n", obs_p, obs_l1, obs_l2);
        }
        else if (strcmp(cmd_buf, "kf_qc") == 0) {
            if (!g_running && val > 0.0f && val <= 1.0e5f) {
                kf_qc = val;
                int it = kf_design(kf_qc);
                printf("# kf_qc=%.4g (steady Kalman, %d iter) L=[%.6f, %.4f]\n", kf_qc, it, obs_l1, obs_l2);
            } else if (!g_running && val == 0.0f) {
                kf_qc = 0.0f;
                obs_design(obs_p);
                printf("# kf_qc=0 -> obs_p=%.1f (pole placement) L=[%.6f, %.4f]\n", obs_p, obs_l1, obs_l2);
            }
        }
        else if (strcmp(cmd_buf, "kf3_qc") == 0 || strcmp(cmd_buf, "kf3_qd") == 0) {
            if (!g_running && val > 0.0f && val <= 1.0e5f) {
                if (cmd_buf[5] == 'c') kf3_qc = val; else kf3_qd = val;
                int it = kf3_design(kf3_qc, kf3_qd);
                printf("# kf3: qc=%.4g qd=%.4g (%d iter) L3=[%.6f, %.4f, %.4f]\n", kf3_qc, kf3_qd, it, k3_l1, k3_l2, k3_l3);
            }
        }
        else { printf("# unknown key: %s\n", cmd_buf); }
    } else if (strcmp(cmd_buf, "stop") == 0) {
        g_stop_cmd = true;
    } else {
        float v = (float)atof(cmd_buf);
        if (v >  OMEGA_MAX) v =  OMEGA_MAX;
        if (v < -OMEGA_MAX) v = -OMEGA_MAX;
        g_omega_ref = v;
        printf("# omega_ref=%.2f rad/s. Press BLUE to step.\n", v);
    }
}

// ---- ボタン ----
static bool button_just_pressed(void) {
    static bool last = true;
    bool cur = gpio_get(BUTTON_BLUE);
    bool pressed = (!cur && last);
    last = cur;
    return pressed;
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    gpio_init(ENC_A); gpio_set_dir(ENC_A, GPIO_IN);
    gpio_init(ENC_B); gpio_set_dir(ENC_B, GPIO_IN);
    add_repeating_timer_us(-ENC_PERIOD_US, encoder_cb, NULL, &timer_enc);

    gpio_init(BUTTON_BLUE); gpio_set_dir(BUTTON_BLUE, GPIO_IN); gpio_pull_up(BUTTON_BLUE);
    gpio_init(LED_YELLOW);   gpio_set_dir(LED_YELLOW,  GPIO_OUT);
    gpio_init(LED_BLUE);     gpio_set_dir(LED_BLUE,    GPIO_OUT);
    gpio_init(LED_RED);      gpio_set_dir(LED_RED,     GPIO_OUT);
    gpio_init(LED_ONBOARD);  gpio_set_dir(LED_ONBOARD, GPIO_OUT);

    motor_init();
    reset_omega_buf();
    obs_design(obs_p);
    kf3_design(kf3_qc, kf3_qd);
    add_repeating_timer_us(-CTRL_PERIOD_US, ctrl_cb, NULL, &timer_ctrl);

    printf("# vel_ctrl: Wheel speed PI controller  (ctrl %dus, enc %dus, omega: diff %dms + MA%d)\n",
           CTRL_PERIOD_US, ENC_PERIOD_US, DIFF_N * CTRL_PERIOD_MS, W_DOT_MA_SIZE);
    printf("# kp=%.4f ki=%.4f vlimit=%.2fV off_ccw=%.1f off_cw=%.1f omega_max=%.1frad/s\n",
           kp, ki, v_limit, off_ccw, off_cw, OMEGA_MAX);
    printf("# observer: a=%.2f b=%.1f Vf=%.2f  p=%.0frad/s  L=[%.6f, %.4f]\n",
           OBS_A, OBS_B, OBS_VF, obs_p, obs_l1, obs_l2);
    printf("# kf3: qc=%.4g qd=%.4g L3=[%.6f, %.4f, %.4f]\n", kf3_qc, kf3_qd, k3_l1, k3_l2, k3_l3);
    printf("# Commands: kp=X  ki=X  vlimit=X  off_ccw=X  off_cw=X  profile=0/1/2/3  prof_amp=X  obs_p=X  fb=0/1/2  kf3_qc=X  kf3_qd=X  stall_d=X  or numeric omega_ref\n");
    printf("# t_ms,omega_ref,omega,V,omega_hat,v_sf,omega_hat3,d_hat\n");

    uint32_t led_next = 0;
    bool     led_on   = false;

    while (1) {
        uint32_t now = to_ms_since_boot(get_absolute_time());

        // onboard LED 500ms点滅
        if (now >= led_next) {
            led_on = !led_on;
            gpio_put(LED_ONBOARD, led_on);
            led_next = now + 500;
        }

        // シリアル入力
        if (cmd_get_line()) {
            parse_cmd_line();
        }

        // "stop" コマンド処理: PWM停止・青LED消灯 (GP25はフリーズ確認用に点滅継続)
        if (g_stop_cmd) {
            g_stop_cmd  = false;
            g_running   = false;
            motor_set_R(0.0f);
            gpio_put(LED_BLUE, 0);
            printf("#STOP\n");
        }

        // ボタン: IDLE→RUNNING / RUNNING→IDLE
        if (button_just_pressed()) {
            if (!g_running) {
                // g_running=false の間はISRが状態に触れないので、ここで安全に初期化できる
                encoder_value = 0;
                reset_omega_buf();
                obs_reset(0);
                kf3_reset(0);
                sf_active = false;
                sf_ref_prev = 0.0f;
                stall_ms  = 0;
                gpio_put(LED_RED, 0);
                v_integ   = 0.0f;
                ctrl_tick = 0;
                log_tail  = log_head;
                log_drop  = 0;
                printf("# kp=%.4f ki=%.4f vlimit=%.2fV off_ccw=%.1f off_cw=%.1f fb=%d obs_p=%.0f sf_v=%.3f sf_n=%d aw=%d aw_kt=%.2f kf_qc=%.4g L=[%.6f,%.4f] kf3_qc=%.4g kf3_qd=%.4g L3=[%.6f,%.4f,%.4f] stall_d=%.2f\n",
                       kp, ki, v_limit, off_ccw, off_cw, fb_sel, obs_p, sf_v, sf_n, aw_on, aw_kt, kf_qc, obs_l1, obs_l2,
                       kf3_qc, kf3_qd, k3_l1, k3_l2, k3_l3, stall_d);
                if (g_profile == PROF_REPEAT) {
                    g_omega_ref = 0.0f;
                    printf("#PROFILE repeat %+.1f (%dms) -> 0 (%dms) -> %+.1f -> 0 rad/s, until stop\n",
                           prof_amp, REP_RUN_MS, REP_REST_MS, -prof_amp);
                } else if (g_profile != PROF_NONE) {
                    g_omega_ref = 0.0f;
                    printf("#PROFILE %s 0 -> %+.1f -> 0 -> %+.1f -> 0 rad/s, %dms each\n",
                           g_profile == PROF_TRI ? "triangle" : "square",
                           prof_amp, -prof_amp, PROF_SEG_MS);
                } else {
                    printf("#STEP omega_ref=%.2f\n", g_omega_ref);
                }
                gpio_put(LED_BLUE, 1);
                g_running = true;
            } else {
                g_running = false;
                motor_set_R(0.0f);
                gpio_put(LED_BLUE, 0);
                if (log_drop) printf("# log_drop=%lu\n", (unsigned long)log_drop);
                printf("#STOP\n");
            }
        }

        // ISRが記録したログを出力
        drain_log();

        // 目標軌道の終了: ISRが停止済み。残りログを出してから終了通知
        if (g_prof_done) {
            g_prof_done = false;
            drain_log();
            gpio_put(LED_BLUE, 0);
            if (log_drop) printf("# log_drop=%lu\n", (unsigned long)log_drop);
            printf("#PROFILE_END\n");
        }

        // ストール停止: ISRが停止済み
        if (g_stall_done) {
            g_stall_done = false;
            drain_log();
            gpio_put(LED_BLUE, 0);
            gpio_put(LED_RED, 1);
            printf("#STALL d_hat=%.3f omega_hat3=%.3f\n", k3_d, k3_w);
            printf("#STOP\n");
        }

        sleep_ms(1);
    }
}
