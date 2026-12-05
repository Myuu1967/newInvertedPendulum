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
// 2026-10-28 暫定の設計値（pend_config.txt に合わせる、ユーザー指示）: 10.3°
float balance = 7.6f;   // 2026-11-11 Upper: 実測（233517・235052 の静かな区間 P+bal 7.47〜7.59°）。旧 10.3（Pend_2026_I）、見積もり 8.0
// LQR（linearAnalysis.py, 実測パラメータ, Q=diag[100,1,10,1], R=50）: P_angle, P_angle_dot, W_angle, W_angle_dot
// 符号は sign_check で実機確認済み（前に傾くと前に進む向き）。旧 {120, 60, 1, 1.5} は K の符号が逆だが、当時は PWM の設定なども逆だったので全体では正しかった（ユーザー 2026-10-24）
// 2026-10-18 制御周期 1ms の離散 LQR（ZOH、Q·T・R·T）に変更（ユーザー指示）。連続設計 {−37.0, −4.85, −0.316, −0.617} との差 約1%
// 2026-10-18 R=10 → 50 に（極を遅く: 最速 −18.9 → −12.1。共振入りモデルで 6.6Hz の極が −4.3 と減衰、ユーザー指示）。R=10 は {−36.666, −4.806, −0.3121, −0.6108}
// 2026-10-28 USB の k0=X〜k3=X で各値を変更可（LQR 再設計 C4。初期値は変えない）
// 2026-10-28 暫定の設計値（pend_config.txt に合わせる、ユーザー指示）: {−24.0, −3.4, −0.14, −0.42}（K[0] はユーザーが −26.386 から下げた。旧 {−26.386, −3.398, −0.1401, −0.4182}）
// 2026-10-30 qI1 を採用（積分型サーボ系の 5 状態 LQR、s1_servo.py、ユーザー判断）: {−20.112, −2.592, −0.233, −0.338}
float K[4]    = { -20.398f, -2.825f, -0.140f, -0.2838f };   // 2026-11-11 Upper: 5 状態 LQR（Q=diag[100,1,10,1,1], R=200）× 0.7、Rp 0.0783・Ip 0.84e-3（R=50 は −23.654/−3.295/−0.236/−0.342、Pend_2026_I は −20.112/−2.592/−0.233/−0.338）
// K 全体の倍率。USB の kg=X で変更可
//   2026-10-12 机の上で 5.3Hz の振動。シミュ（低速同定モーター −1.8ω+73V）では ×0.8 以下で安定
//   2026-10-22 1.0（pend_config.txt に合わせる。床で 1.1 との差はほぼなし）
// 2026-10-28 暫定の設計値（pend_config.txt に合わせる、ユーザー指示）: 0.7（7Hz の振動対策）
// 2026-10-30 qI1 を採用: 1.0
float k_gain  = 1.0f;
// θ̇w の項（K[3]）だけの倍率。USB の kwd=X で変更可（2026-10-28 追加、初期値 1.0 = 今までどおり）
//   >1 は車輪が回る向きに V を足す（粘性の制動の逆向き）。7Hz は減るが上げすぎると遅い揺れ（実機 kg1.0・kwd1.5 で 2Hz 転倒、c1_check.py）
float kwd     = 1.0f;
// 左モーターの電圧の倍率（向き別）。USB の lccw=X / lcw=X で変更可。左右の車輪の動きの差を合わせる
//   2026-10-21 左が前に出て右へ進む傾向（ユーザー観察）
//   2026-10-22 0.6/0.8（pend_config.txt に合わせる）
// 2026-10-28 暫定の設計値（pend_config.txt に合わせる、ユーザー指示）: 0.59 / 0.97（左右のバランス、ユーザー調整）
float l_ccw   = 0.59f;
float l_cw    = 0.97f;
// 制御に使う状態。USB の kf=X で変更可
//   0: 今の処理（相補フィルタ・移動平均 MA70）  1: 全体 KF の x̂k|k（2026-10-23 Step C）
//   2026-10-23 初期値 0 → 1（kf=1 で 1.2Hz の揺れが消え P σ 約 1/2〜1/3、ユーザー判断）
volatile int kf_ctrl = 1;
// d̂ のゆっくりした補償（2026-10-24）: kf=1 のとき V から dc_g·d̂f を引く。d̂f = d̂ の一次遅れ（時定数 dc_tau [s]）、±dc_lim [V] で制限
//   一定の外乱（摩擦の偏り・左の倍率など、d̂ 平均 −0.15〜−0.25V）を車輪の角度のずれ（比例の定常偏差）でなく電圧で打ち消す
//   stab_kf.py: d̂ をそのまま引くと 7Hz が大きく悪化、τ1s の一次遅れなら影響ほぼなし。USB の dc_g=X / dc_tau=X / dc_lim=X（dc_g=0 で無効）
// 2026-10-28 暫定の設計値（pend_config.txt に合わせる、ユーザー指示）: dc_g 1・dc_tau 3.0s（τ3 で傾きの揺れ約 2 割減、200110）
// 2026-10-30 qI1 を採用: dc_g 0（一定の外乱は積分が受け持つ）
float dc_g   = 0.0f;
float dc_tau = 3.0f;
float dc_lim = 0.3f;
float dc_v   = 0.0f;   // 今の d̂f [V]（停止中は 0）
// 積分型サーボ系（Pend_2026_I、2026-10-28）: kf=1 のとき V に −kg·ki·∫θ̂w を足す（K と同じ符号の形。∫θ̂w [rad·s]）
//   入力が 1 つなので積分は θw だけ（∫θp は bal のずれを積分し続けて車輪が走る）。一定・ゆっくりした外乱（−0.17V・bal のずれ・傾きの推定のずれ）で車輪のずれを 0 にする
//   ±i_lim [V] で制限、V が飽和するなら積分を止める（ワインドアップ対策）、停止・転倒で 0 に戻す。USB の ki=X / i_lim=X（ki=0 で今と同じ）
//   候補（s1_servo.py・s1b_servo_sim.py の (b) qI1）: kg1.0・K {−20.112, −2.592, −0.233, −0.338}・ki −0.098・dc_g 0
// 2026-10-30 qI1 を採用（S4 実機: 車輪の平均のずれ +34〜46° → −1〜−4°、ユーザー判断）: −0.098
float ki     = -0.0491f;   // 2026-11-11 Upper: 同上 R=200（R=50 は −0.0981、Pend_2026_I は −0.098）
float i_lim  = 1.0f;
float iw     = 0.0f;   // ∫θ̂w [rad·s]（停止中は 0）
float vi     = 0.0f;   // 積分の電圧 [V]（ログ用）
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
// 前後の移動の目標軌道（2026-10-30）
//   0 → +mv_a → 0 → −mv_a → 0 を繰り返す。区間 偶数 = 移動（mv_T 秒、最小躍度 s = 10τ³ − 15τ⁴ + 6τ⁵ で加速度が連続）、奇数 = 端で mv_h 秒止まる
//   原点は θw = 0（制御を始めた位置。止まっている間は積分で 0 に保たれる）。+ = CCW = 前進。mv_a・mv_T・mv_h は周回の初め（区間 0）で取り込む（途中で変えても軌道が跳ばない）
//   mv=0 は次に 0 へ戻ったところ（区間 3・7）で止める。転倒・停止ですぐ止める
//   mv_ctrl 0: 定点制御（軌道はログのみ）/ 1: 前後の制御（θw・θ̇w・∫θw を目標との差で）。切り替えは止まっている間だけ効く（移動中は目標が跳ぶため）
//=========================================================
volatile int mv_req = -1;
volatile int mv_ctrl = 0;
//   mv_ifz 1: 前後の制御の移動区間（偶数）では積分を止める（止まり区間だけ積分）。2026-10-30 実機で移動中に vi が +0.16 → +0.37V 溜まり端で行き過ぎ +26〜69° → 対策 A
volatile int mv_ifz = 0;
//   摩擦のフィードフォワード（対策 B、2026-10-30）: 前後の制御の移動中、目標の速さ wdr の向きで V に足す
//     動摩擦 mv_fccw / mv_fcw [V]（前進 / 後退）× sat(wdr / MV_WFC)。床の移動中の実測 ±0.33V（一定の外乱分を除く）
//     静止摩擦 mv_fs [V]: 目標が動いていて、車輪が張り付き（エンコーダが MV_STUCK_MS 変わらない）、かつ遅れている間だけ（gimbal は 0.15V で先行しすぎた）
#define MV_WFC      2.0f   // 動摩擦の補償が全量になる目標の速さ [deg/s]（gimbal と同じ）
#define MV_STUCK_MS 20
float mv_fccw = 0.0f;
float mv_fcw  = 0.0f;
float mv_fs   = 0.0f;
float mv_vf   = 0.0f;   // 今の周期に足した値 [V]（ログ用）
//   傾きのフィードフォワード（C、2026-10-30）: 剛体モデル（b=1、c_ff_sim.py）を逆に解いた準静的な目標軌道 x_ref = [θp_ref, θw_ref, θ̇p_ref, θ̇w_ref] と V_ff
//     θ̈w の式で V を消すと θ̈p = p·θp + q、q = (b2/b4)·θ̈w（速度の項はちょうど 0）。θ̈p = 0 とおくと θp_ref = MV_KA·θ̈w_ref、θ̇p_ref = MV_KA·躍度
//     V_ff = (θ̈w_ref − a40·θp_ref − a43·θ̇w_ref) / b4。mv_tff で倍率（0 = なし、1 = 全量）。線形モデルで行き過ぎ +20〜24° → +0〜3°
#define MV_KA  0.004067f    // −(b2/b4)/p = 0.202599 / 49.8198 [s²]（2026-11-11 Upper、旧 0.004545）
#define MV_A40 (-26.5191f)   // 2026-11-11 Upper（旧 −24.9465）
#define MV_A43 (-1.9941f)    // Upper（旧 −2.0041）
#define MV_B4  80.8726f      // Upper（旧 81.2773）
float mv_tff  = 0.0f;
float wjr     = 0.0f;   // 目標の躍度 [rad/s³]
float mv_tp   = 0.0f;   // θp_ref [rad]（ログ用）
float mv_vff  = 0.0f;   // V_ff [V]（ログ用）
int   mv_use = 0;   // 今使っている mv_ctrl（止まっている間に取り込む）
float mv_a = 5.0f;
float mv_T = 2.0f;
float mv_h = 2.0f;
int   mv_seg = -1;
float wr = 0.0f, wdr = 0.0f, war = 0.0f;
static float mv_t, mv_A, mv_Tl, mv_hl;
static bool  mv_stop;

static void mv_latch(void) {
    mv_A  = mv_a * 0.01f / WHEEL_R;
    mv_Tl = mv_T > 0.3f ? mv_T : 0.3f;
    mv_hl = mv_h > 0.0f ? mv_h : 0.0f;
}

static void mv_update(void) {
    static const float POS[5] = { 0.0f, 1.0f, 0.0f, -1.0f, 0.0f };
    if (mv_req >= 0) {
        if (mv_req) {
            if (mv_seg < 0) { mv_seg = 0; mv_t = 0.0f; mv_latch(); }
            mv_stop = false;
        } else if (mv_seg == 3 || mv_seg == 7) {
            mv_seg = -1;
        } else if (mv_seg >= 0) {
            mv_stop = true;
        }
        mv_req = -1;
    }
    if (mv_seg >= 0) {
        mv_t += CTRL_PERIOD_US * 1e-6f;
        float dur = (mv_seg & 1) ? mv_hl : mv_Tl;
        if (mv_t >= dur) {
            mv_t -= dur;
            mv_seg = (mv_seg + 1) & 7;
            if (mv_seg == 0) mv_latch();
            if (mv_stop && (mv_seg == 3 || mv_seg == 7)) mv_seg = -1;
        }
    }
    if (mv_seg < 0) { wr = wdr = war = wjr = 0.0f; mv_use = mv_ctrl; return; }
    int   j  = mv_seg / 2;
    float p0 = POS[j] * mv_A, dp = (POS[j + 1] - POS[j]) * mv_A;
    if (mv_seg & 1) {
        wr = p0 + dp; wdr = 0.0f; war = 0.0f; wjr = 0.0f;
    } else {
        float u = mv_t / mv_Tl;
        if (u > 1.0f) u = 1.0f;
        wr  = p0 + dp * u * u * u * (10.0f - 15.0f * u + 6.0f * u * u);
        wdr = dp / mv_Tl * 30.0f * u * u * (1.0f - u) * (1.0f - u);
        war = dp / (mv_Tl * mv_Tl) * 60.0f * u * (1.0f - u) * (1.0f - 2.0f * u);
        wjr = dp / (mv_Tl * mv_Tl * mv_Tl) * 60.0f * (1.0f - 6.0f * u + 6.0f * u * u);
    }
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
        dc_v = 0.0f;
        iw = 0.0f; vi = 0.0f;
        mv_seg = -1; wr = wdr = war = wjr = 0.0f; mv_vf = 0.0f; mv_tp = 0.0f; mv_vff = 0.0f;
        inj_set(0.0f);
        inj_v = 0.0f;
        Motor_Mode = MOTOR_STOP;
        apply_brake();
        gpio_put(LED_RED,  1);   // LED_BLUE は停止中 main が再開ボタン表示に使う
        t_end_control = time_us_32() - t_start_control;
        restore_interrupts(status);
        return;
    }

    mv_update();

    if (kf_ctrl) {   // kf_update() を直前に呼んである（kf_x は今の周期の観測まで反映）[rad, rad/s]
        float ew  = kf_x[1] - (mv_use ? wr  : 0.0f);   // 車輪の角度・角速度の目標との差（定点制御は目標 0）
        float ewd = kf_x[3] - (mv_use ? wdr : 0.0f);
        float tf  = mv_use ? mv_tff : 0.0f;            // 傾きのフィードフォワード（目標軌道の θp・θ̇p と V_ff）
        mv_tp  = tf * MV_KA * war;
        float tpd = tf * MV_KA * wjr;
        mv_vff = tf * (war - MV_A40 * MV_KA * war - MV_A43 * wdr) / MV_B4;
        volts = (-k_gain) * (K[0] * (kf_x[0] - mv_tp) + K[1] * (kf_x[2] - tpd) + K[2] * ew + kwd * K[3] * ewd) + mv_vff;
        float dt = CTRL_PERIOD_US * 1e-6f;
        dc_v += dt / (dc_tau + dt) * (kf_x[4] - dc_v);
        if (dc_v >  dc_lim) dc_v =  dc_lim;
        if (dc_v < -dc_lim) dc_v = -dc_lim;
        volts -= dc_g * dc_v;
        if (ki != 0.0f) {
            float iw_new = iw + dt * ew;
            float vi_new = (-k_gain) * ki * iw_new;
            if (vi_new >  i_lim) vi_new =  i_lim;
            if (vi_new < -i_lim) vi_new = -i_lim;
            bool frz = mv_ifz && mv_use && mv_seg >= 0 && !(mv_seg & 1);   // 前後の制御の移動中は積分を止める（mv_ifz=1）
            if (!frz && fabsf(volts + vi_new) < V_LIMIT) iw = iw_new;   // 飽和するなら積分を止める
            vi = (-k_gain) * ki * iw;
            if (vi >  i_lim) vi =  i_lim;
            if (vi < -i_lim) vi = -i_lim;
        } else {
            iw = 0.0f; vi = 0.0f;
        }
        volts += vi;
        static int enc_last = 0, stuck_n = 0;
        if (encoder_value != enc_last) { enc_last = encoder_value; stuck_n = 0; }
        else if (stuck_n < MS_TO_N(MV_STUCK_MS)) stuck_n++;
        mv_vf = 0.0f;
        if (mv_use && mv_seg >= 0) {   // 摩擦のフィードフォワード（対策 B）
            float s = wdr / (MV_WFC * deg2rad);
            if (s >  1.0f) s =  1.0f;
            if (s < -1.0f) s = -1.0f;
            mv_vf = s * (s > 0.0f ? mv_fccw : mv_fcw);
            if (fabsf(s) >= 1.0f && stuck_n >= MS_TO_N(MV_STUCK_MS) && (wr - kf_x[1]) * wdr > 0.0f)
                mv_vf += s * mv_fs;
        }
        volts += mv_vf;
    } else {
        dc_v = 0.0f;
        iw = 0.0f; vi = 0.0f;
        volts = (-k_gain) * (K[0] * (P_angle_ave - balance) + K[1] * P_angle_dot_ave
                + K[2] * W_angle_ave + kwd * K[3] * W_angle_dot_ave) * deg2rad;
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

    cnt_main = (cnt_main + 1) % MS_TO_N(1000);          // LED を 1 秒周期で点滅（Pico W: 点灯は core1 が cnt_main を見て行う）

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
