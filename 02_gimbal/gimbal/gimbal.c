// gimbal.c
// ジンバル試験: 車輪を浮かせて手で持って傾け、車輪角 = −振子の傾き（車輪が空間で向きを保つ）になるよう制御
// （Pend_2026 の imu.c / encoder.c をそのまま使用 → センサの符号・前処理は本番と同じ）
//
// 起動: 機体を寝かせて静止（キャリブレーション、黄LED点灯中）→ 黄LED消灯後に立てて手で持つ
//
// ctrl=1（積分型サーボ, gimbal_design.py）: 1ms タイマー割り込み
//   3状態KF（θ, ω, d: vel_ctrl と同じ、qc=1, qd=0.1 → L=[0.1282, 8.794, 2.059]）
//   右 V  = k1·e + k2(ω_ref − ω̂) + (a·ω_ref + ka·α_ref)/b + I − dr·d̂ + Vc + Vs,  |V| ≤ vlim,  e = θ_ref − θ̂
//          ka·α_ref/b: 加速度フィードフォワード（prof のときだけ。積分型サーボの目標応答の山 |T(2Hz)|=1.24 を消す）
//          I += T·(kI·e + kt·(V_sat − V))（バックカリキュレーション）
//          極配置 (s+α)(s²+2ζωn s+ωn²): ωn=20, ζ=0.7, α=5 → k1=7.40, k2=0.427, kI=27.4（b×0.1〜4.4、遅れ許容24ms）
//          d̂ は張り付き中にエンコーダ1カウント毎に約0.25V 跳ねて静止中に振動したので、初期 dr=0（制御に使わない）
//   左 VL = l·(線形部 − dl·d̂) + VcL + VsL（l: 線形部の向きで lccw / lcw、ctrl=0 でも有効）
//     θ_ref = θ0 − (P − P0)（IMU 更新毎）、間は θ_ref += ω_ref·T、ω_ref = −Pd
//   摩擦補償（ω_ref で向きを決めるフィードフォワード → 補償がフィードバックのリレーにならない）
//     動摩擦  Vc = f·sat(ω_ref/wfc)、f は左右・向き別（右 fr_ccw/fr_cw、左 fl_ccw/fl_cw）、wfc 初期 2°/s
//     静止摩擦 Vs = s·sgn(ω_ref): 右の KF が張り付き中で |ω_ref|≥wfc かつ車輪が遅れ側（e·ω_ref>0）のとき入れ、
//             その向きに sn カウント進むか、|ω_ref| が wfc 未満・逆向きになったら切る（左はエンコーダがないので右と同じタイミング、s は右 sr・左 sl）
//     （旧 fc は |ω_ref| 小で V_lin の符号に切替えていたため ±0.3V のリレーになり 6.8Hz で振動した）
//   IMU は main で 2ms 毎（MA7 → 遅れ約6ms、相補フィルタは COMP_TAU=0.49s → α≈0.996）
// ctrl=0（従来の位置PD, 10ms）: main で計算、IMU 10ms
//   V = kp·e + kd·ė + I（e = ref − (W − W0)、ė = −Pd − Wd、rad換算）、I += T·(ki·e + kt·(V_sat − V))
// PWM 出力はどちらも 1ms 割り込みで行う（KF には実際に出した電圧 V_eff を入力）
//
// シリアルコマンド（USB、1行ずつ）:
//   g → 開始   s → 停止（ブレーキ）
//   ctrl=0/1（停止中のみ）  k1=X / k2=X / kI=X / dr=X / dl=X / fr_ccw=X / fr_cw=X / fl_ccw=X / fl_cw=X / sr=X / sl=X / sn=N / wfc=X / ka=X（ctrl=1）  kvf_ccw=X / kvf_cw=X / kvs=X（KF-B）  kp=X / kd=X / ki=X（ctrl=0）
//   kt=X（両方のアンチワインドアップ）  vlim=X / lccw=X / lcw=X
//   prof=0..5（停止中のみ、ctrl=1）: 0 で手で傾ける、1〜5 は内部の目標プロファイル（g で開始、終わると自動で停止 #END）
//   ※ kI（ctrl=1 の積分）と ki（ctrl=0 の積分）は大文字小文字で区別
// 出力（10ms毎）: t_ms,P,Pd,W,Wd,ref,V,run,I,th_hat,w_hat,d_hat,ctrl,VL,sf,enc,seg,w_hatB,d_hatB（V=右, VL=左, sf=静止摩擦補償 0/±1）
//   P=P−balance [deg], W=W−W0 [deg]（Pend_2026 の MA7）, Wd [deg/s]（同 55ms 遅れ）, ref=−(P−P0) [deg]
//   I = 積分 [V]（ctrl=1 は kI の積分、ctrl=0 は ki の積分）
//   th_hat=θ̂−θ0 [deg], w_hat=ω̂ [deg/s], d_hat=d̂ [V]
//   enc=エンコーダの生の角度 −θ0 [deg]（遅れなし、0.9°刻み）, seg=実行中のプロファイル番号（0: 静止・手）
//   prof>0 のとき ref はプロファイルの目標 [deg]
//   w_hatB, d_hatB: KF-B（摩擦を向き別 kvf_ccw/kvf_cw、動き出し +kvs）の ω̂ [deg/s]・d̂ [V]。並行計算で制御には使わない
//   prof 終了時 #INNOV seg=i A= B=: KF-A/B のイノベーション RMS [deg]（seg 0 は静止区間）

#include "config.h"
#include "imu.h"
#include "encoder.h"

#define OFF_CCW      15.0f   // 不感帯補償 [PWM count]（Pend_2026・vel_ctrl と同じ）
#define OFF_CW       10.0f
#define CTRL_DT      0.001f  // 制御周期 [s]
#define IMU_MS_SF    2       // ctrl=1 の IMU 周期 [ms]
#define IMU_MS_PD    10      // ctrl=0 の IMU 周期 [ms]

// 車輪モデル（wheel_ident, 低速域・空転）: ω̇ = −a ω + b (u + d)、u は Karnopp 摩擦つき
#define KF_A   1.8f
#define KF_B   73.0f
#define KF_VF  0.30f         // クーロン摩擦 [V]
#define KF_WS  0.5f          // 張り付き判定の速度幅 [rad/s]
static const float KF_L1 = 0.1282f, KF_L2 = 8.794f, KF_L3 = 2.059f;   // kf3_design.py qc=1, qd=0.1

static const float balance = 5.7f;
static const float deg2rad = PI / 180.0f;
static const float rad2deg = 180.0f / PI;
static const float rad_per_cnt = ENC_DEG_PER_CNT * PI / 180.0f;

// パラメータ（gimbal_config.txt から送信）
static volatile int   ctrl = 1;
static volatile float k1   = 7.40f;   // [V/rad]       積分型サーボ ωn=20, ζ=0.7, α=5
static volatile float k2   = 0.427f;  // [V/(rad/s)]
static volatile float kI   = 27.4f;   // [V/(rad·s)]
static volatile float dr   = 0.0f;    // 右に使う d̂ の割合（0: 使わない）
static volatile float fr_ccw = 0.20f, fr_cw = 0.10f;   // 右の動摩擦補償 [V]（向き別）
static volatile float fl_ccw = 0.20f, fl_cw = 0.30f;   // 左の動摩擦補償 [V]（左は CW に回りにくい）
static volatile float sr   = 0.15f;   // 右の静止摩擦補償（動き出し時に追加）[V]
static volatile float sl   = 0.15f;   // 左の静止摩擦補償 [V]
static volatile int   sn   = 2;       // 静止摩擦補償を切る移動量 [count]（1count=0.9°）
static volatile float wfc  = 2.0f;    // 摩擦補償を満額にする |ω_ref| [deg/s]（ジャイロ静止ノイズ σ≈0.1°/s）。静止摩擦補償は |ω_ref| ≥ wfc で入れる
static volatile float ka   = 0.0f;    // 加速度フィードフォワード α_ref/b の係数（prof のときだけ、0 で無効）
static volatile float kvf_ccw = 0.27f, kvf_cw = 0.11f;   // KF-B（並行計算）の向き別クーロン摩擦 [V]（実機 d̂ の向き別平均から）
static volatile float kvs  = 0.0f;    // KF-B の動き出しに追加で要る分 [V]（静止摩擦 − クーロン、0 で A と同じ判定の形）
static volatile float dl   = 0.0f;    // 左に使う d̂ の割合
static volatile float lccw = 1.00f;   // 左の線形部の倍率 CCW（>0）
static volatile float lcw  = 1.00f;   // 左の線形部の倍率 CW（<0）
static volatile float kp   = 4.0f;    // ctrl=0 [V/rad]
static volatile float kd   = 0.2f;    // ctrl=0 [V/(rad/s)]
static volatile float ki   = 0.0f;    // ctrl=0 [V/(rad·s)]
static volatile float kt   = 1.0f;    // ctrl=0 [1/s]
static volatile float vlim = 3.0f;    // [V]

// main ↔ 割り込み
static volatile bool     g_run = false;
static volatile float    g_v_cmd = 0.0f;        // ctrl=0 の電圧（main が計算）
static volatile float    g_P = 0.0f, g_Pd = 0.0f;
static volatile uint32_t g_imu_seq = 0;
static volatile float    g_P0 = 0.0f, g_th0 = 0.0f;
static volatile float    g_V = 0.0f;            // 出力した電圧指令（右）
static volatile float    g_VL = 0.0f;           // 同（左）
static volatile float    g_I = 0.0f;            // ctrl=1 の積分 [V]（割り込みで更新、g で 0）
static volatile int      g_sf = 0;              // 静止摩擦補償 0 / ±1（ログ用）

// ---- 目標プロファイル（prof=1〜5、手で傾けずに同じ動きで比べる。gimbal_eval.py / gimbal_design.py と同じ定義） ----
//   1: 正弦 0.5Hz ±15° 8s   2: 正弦 2Hz ±5° 4s   3: ランプ 10°/s で 0→20°→保持→0（8s）
//   4: 三角 2°/s で 0→+6→−6→0（12s）   5: 1〜4 を順に（各前に 1s 静止、最後に 1s）
static volatile int   prof = 0;            // 0: 手で傾ける（IMU から目標）
static volatile bool  g_prof_done = false; // プロファイル終了（割り込み→main）
static volatile float g_ref_deg = 0.0f;    // プロファイルの目標 [deg]（ログ用）
static volatile int   g_seg = 0;           // 実行中のプロファイル番号（ログ用、0: 静止・手）
static uint32_t       prof_ms = 0;
static float          prof_w = 0.0f;       // プロファイルの目標速度 [deg/s]
static float          prof_a = 0.0f;       // プロファイルの目標加速度 [deg/s²]（式から計算、速度の段差は 0 扱い）
static const float    prof_len[5] = { 0.0f, 8.0f, 4.0f, 8.0f, 12.0f };

// プロファイル p（1〜4）の時刻 t [s] の目標 [deg]、速度 *w [deg/s]、加速度 *a [deg/s²]
static float prof_one(int p, float t, float *w, float *a) {
    const float tp = 2.0f * PI;
    *a = 0.0f;
    switch (p) {
    case 1: *w = 15.0f * tp * 0.5f * cosf(tp * 0.5f * t); *a = -15.0f * (tp * 0.5f) * (tp * 0.5f) * sinf(tp * 0.5f * t);
            return 15.0f * sinf(tp * 0.5f * t);
    case 2: *w =  5.0f * tp * 2.0f * cosf(tp * 2.0f * t); *a =  -5.0f * (tp * 2.0f) * (tp * 2.0f) * sinf(tp * 2.0f * t);
            return  5.0f * sinf(tp * 2.0f * t);
    case 3:
        if (t < 0.5f) { *w = 0.0f;   return 0.0f; }
        if (t < 2.5f) { *w = 10.0f;  return 10.0f * (t - 0.5f); }
        if (t < 4.5f) { *w = 0.0f;   return 20.0f; }
        if (t < 6.5f) { *w = -10.0f; return 20.0f - 10.0f * (t - 4.5f); }
        *w = 0.0f; return 0.0f;
    case 4:
        if (t < 3.0f) { *w = 2.0f;  return 2.0f * t; }
        if (t < 9.0f) { *w = -2.0f; return 6.0f - 2.0f * (t - 3.0f); }
        *w = 2.0f; return -6.0f + 2.0f * (t - 9.0f);
    }
    *w = 0.0f; return 0.0f;
}

// prof の時刻 t の目標。終わったら false。*seg に実行中の番号（静止区間は 0）
static bool prof_eval(int p, float t, float *ref, float *w, float *a, int *seg) {
    *ref = 0.0f; *w = 0.0f; *a = 0.0f; *seg = 0;
    if (p >= 1 && p <= 4) {
        if (t >= prof_len[p]) return false;
        *seg = p; *ref = prof_one(p, t, w, a);
        return true;
    }
    for (int k = 1; k <= 4; k++) {          // p=5: 1〜4 を順に
        if (t < 1.0f) return true;           // 静止 1s
        t -= 1.0f;
        if (t < prof_len[k]) { *seg = k; *ref = prof_one(k, t, w, a); return true; }
        t -= prof_len[k];
    }
    return t < 1.0f;
}

// 割り込み内の状態
static float    th_ref = 0.0f, w_ref = 0.0f;
static uint32_t seen_seq = 0;
static int      sf_dir = 0, sf_cnt0 = 0;        // 静止摩擦補償の向き（0: 切）と開始時のカウント
static float    innovA[5], innovB[5];           // seg 毎のイノベーション² の和（KF-A / KF-B、g で 0）
static uint32_t innovN[5];
static struct repeating_timer timer_ctrl;

// ---- 3状態KF（vel_ctrl の kf3_update / kf3_set_input と同じ、摩擦を向き別にできるよう構造体に） ----
//   A: 摩擦 ±0.30V（対称、制御に使う）  B: 向き別 kvf_ccw / kvf_cw、動き出しは +kvs（並行計算・ログだけ）
typedef struct {
    float th, w, d, u;
    bool  stick;
    float innov2;         // その周期のイノベーション（y − θ予測）²（割り込みの最後に seg 毎の和 innovA/B へ移す）
} kf3_t;
static float kf_a12, kf_a22, kf_b1, kf_b2;
static kf3_t kfA, kfB;
#define k3_th    kfA.th
#define k3_w     kfA.w
#define k3_d     kfA.d
#define k3_stick kfA.stick

static void kf3_init(kf3_t *k, int cnt) {
    kf_a22 = expf(-KF_A * CTRL_DT);
    kf_a12 = (1.0f - kf_a22) / KF_A;
    kf_b2  = KF_B * kf_a12;
    kf_b1  = KF_B / KF_A * (CTRL_DT - kf_a12);
    k->th = (float)cnt * rad_per_cnt;
    k->w = k->d = k->u = 0.0f;
    k->stick = true;
    k->innov2 = 0.0f;
}

static void kf3_update(kf3_t *k, int cnt) {
    float y = (float)cnt * rad_per_cnt;
    float thm, wm;
    if (k->stick) {
        thm = k->th;
        wm  = 0.0f;
    } else {
        float ue = k->u + k->d;
        thm = k->th + kf_a12 * k->w + kf_b1 * ue;
        wm  = kf_a22 * k->w + kf_b2 * ue;
    }
    float e = y - thm;
    k->th = thm + KF_L1 * e;
    k->w  = wm  + KF_L2 * e;
    k->d  = k->d + KF_L3 * e;
    k->innov2 += e * e;
}

// 次周期の入力（Karnopp型）。張り付き判定は外乱込みの駆動電圧 V_eff + d̂
//   fc_p / fc_n: 正（CCW）/ 負（CW）向きのクーロン摩擦、fs: 動き出しに追加で要る分（静止摩擦 − クーロン）
static void kf3_set_input(kf3_t *k, float v_eff, float fc_p, float fc_n, float fs) {
    float vd = v_eff + k->d;
    if (fabsf(k->w) >= KF_WS) {
        k->stick = false;
        k->u = v_eff - (k->w > 0.0f ? fc_p : -fc_n);
    } else if (vd <= fc_p + fs && vd >= -(fc_n + fs)) {
        k->stick = true;
        k->u = 0.0f;
    } else {
        k->stick = false;
        k->u = v_eff - (vd > 0.0f ? fc_p : -fc_n);
    }
}

// ---- モーター ----
static void motor_init(void) {
    const uint pins[4] = { MotorR_FIN, MotorR_RIN, MotorL_FIN, MotorL_RIN };
    for (int i = 0; i < 4; i++) {
        gpio_set_function(pins[i], GPIO_FUNC_PWM);
        uint s = pwm_gpio_to_slice_num(pins[i]);
        pwm_set_wrap(s, PWM_MAX);
        pwm_set_gpio_level(pins[i], PWM_MAX);   // ブレーキ
        pwm_set_enabled(s, true);
    }
}

// motor.c と同じ向き: V>0 → FIN=PWM（CCW）、V<0 → RIN=PWM（CW）、0 → ブレーキ（左右それぞれ）
// 戻り値: 実際に出した PWM を電圧換算した値 V_eff（オフセット込み、ブレーキ時 0）
static float motor_out(uint pin_fin, uint pin_rin, float V) {
    uint16_t fin = PWM_MAX, rin = PWM_MAX;
    float v_eff = 0.0f;
    if (V > 0.0f) {
        int pwm = (int)(V * PWM_VOLT_SCALE_CCW + OFF_CCW);
        if (pwm > PWM_MAX) pwm = PWM_MAX;
        fin = pwm; rin = 0;
        v_eff = (float)pwm / PWM_VOLT_SCALE_CCW;
    } else if (V < 0.0f) {
        int pwm = (int)(-V * PWM_VOLT_SCALE_CW + OFF_CW);
        if (pwm > PWM_MAX) pwm = PWM_MAX;
        fin = 0; rin = pwm;
        v_eff = -(float)pwm / PWM_VOLT_SCALE_CW;
    }
    pwm_set_gpio_level(pin_fin, fin);
    pwm_set_gpio_level(pin_rin, rin);
    return v_eff;
}

static float clampf(float x, float lo, float hi) { return x > hi ? hi : (x < lo ? lo : x); }

// ---- 制御（1ms タイマー割り込み） ----
static bool ctrl_cb(struct repeating_timer *t) {
    static int led_cnt = 0;
    led_cnt = (led_cnt + 1) % 1000;
    gpio_put(LED_25, led_cnt < 500);   // 1秒周期で点滅（割り込みが動いている目印、Pend_2026 と同じ周期）

    int cnt = encoder_value;
    kf3_update(&kfA, cnt);
    kf3_update(&kfB, cnt);

    float V = 0.0f, VL = 0.0f;
    bool  active = g_run;
    if (active && ctrl == 1 && prof > 0) {
        float rd, wd, ad;
        int   seg;
        if (prof_eval(prof, (float)(prof_ms++) * 0.001f, &rd, &wd, &ad, &seg)) {
            g_ref_deg = rd;
            prof_w = wd;
            prof_a = ad;
            g_seg = seg;
        } else {
            g_run = false;            // 終了 → 停止（ブレーキ）
            active = false;
            g_prof_done = true;
            g_seg = 0;
        }
    }
    if (active) {
        if (ctrl == 1) {
            if (prof > 0) {
                th_ref = g_th0 + g_ref_deg * deg2rad;
                w_ref  = prof_w * deg2rad;
            } else if (g_imu_seq != seen_seq) {
                seen_seq = g_imu_seq;
                th_ref = g_th0 - (g_P - g_P0) * deg2rad;
                w_ref  = -g_Pd * deg2rad;
            } else {
                th_ref += w_ref * CTRL_DT;
            }
            float e     = th_ref - k3_th;
            float a_ref = prof > 0 ? ka * prof_a * deg2rad : 0.0f;   // 手のとき（prof=0）は使わない
            float v_lin = k1 * e + k2 * (w_ref - k3_w) + (KF_A * w_ref + a_ref) / KF_B + g_I;
            // 摩擦補償（ω_ref で向きを決める）
            float wfc_r = wfc * deg2rad;
            float r  = clampf(w_ref / wfc_r, -1.0f, 1.0f);
            int   sg = w_ref >= wfc_r ? 1 : (w_ref <= -wfc_r ? -1 : 0);
            if (sf_dir != 0 && (sg != sf_dir || (cnt - sf_cnt0) * sf_dir >= sn)) sf_dir = 0;   // 進んだ or 手が止まった・逆向き
            if (sf_dir == 0 && k3_stick && sg != 0 && e * (float)sg > 0.0f) { sf_dir = sg; sf_cnt0 = cnt; }
            float vcr = r * (w_ref > 0.0f ? fr_ccw : fr_cw) + sr * (float)sf_dir;
            float vcl = r * (w_ref > 0.0f ? fl_ccw : fl_cw) + sl * (float)sf_dir;
            float v_un = v_lin - dr * k3_d + vcr;
            V = clampf(v_un, -vlim, vlim);
            g_I += CTRL_DT * (kI * e + kt * (V - v_un));   // 積分＋バックカリキュレーション（右の飽和で判定）
            // 左（エンコーダなし）: 線形部は d̂ の係数を dl に替えて向き別の倍率、摩擦補償は左用
            float vll = v_lin - dl * k3_d;
            VL = clampf(vll * (vll > 0.0f ? lccw : lcw) + vcl, -vlim, vlim);
        } else {
            V  = g_v_cmd;
            VL = V * (V > 0.0f ? lccw : lcw);
        }
    } else {
        g_I = 0.0f;
        sf_dir = 0;
    }
    g_sf = sf_dir;
    g_V  = V;
    g_VL = VL;
    motor_out(MotorL_FIN, MotorL_RIN, VL);
    float v_eff = motor_out(MotorR_FIN, MotorR_RIN, V);   // KF には右の実際の電圧
    kf3_set_input(&kfA, v_eff, KF_VF, KF_VF, 0.0f);
    kf3_set_input(&kfB, v_eff, kvf_ccw, kvf_cw, kvs);
    if (g_run) { innovA[g_seg] += kfA.innov2; innovB[g_seg] += kfB.innov2; innovN[g_seg]++; }
    kfA.innov2 = kfB.innov2 = 0.0f;
    return true;
}

static void print_config(void) {
    printf("# ctrl=%d k1=%.2f k2=%.3f kI=%.2f dr=%.2f dl=%.2f fr=%.2f/%.2f fl=%.2f/%.2f sr=%.2f sl=%.2f sn=%d wfc=%.1f ka=%.2f kvf=%.2f/%.2f kvs=%.2f | kp=%.3f kd=%.3f ki=%.3f | kt=%.2f vlim=%.2f lccw=%.3f lcw=%.3f prof=%d imu=%dms\n",
           ctrl, k1, k2, kI, dr, dl, fr_ccw, fr_cw, fl_ccw, fl_cw, sr, sl, sn, wfc, ka, kvf_ccw, kvf_cw, kvs, kp, kd, ki, kt, vlim, lccw, lcw, prof,
           ctrl == 1 ? IMU_MS_SF : IMU_MS_PD);
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    i2c_init(i2c_default, 400 * 1000);
    gpio_set_function(PICO_DEFAULT_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(PICO_DEFAULT_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(PICO_DEFAULT_I2C_SDA_PIN);
    gpio_pull_up(PICO_DEFAULT_I2C_SCL_PIN);
    mpu6050_reset();

    gpio_init(LED_YELLOW); gpio_set_dir(LED_YELLOW, GPIO_OUT);
    gpio_init(LED_BLUE);   gpio_set_dir(LED_BLUE,   GPIO_OUT);
    gpio_init(LED_RED);    gpio_set_dir(LED_RED,    GPIO_OUT);
    gpio_init(LED_25);     gpio_set_dir(LED_25,     GPIO_OUT);
    motor_init();

    printf("# gimbal: lay the robot flat and keep still (calibration, yellow LED)\n");
    sleep_ms(1000);
    gpio_put(LED_YELLOW, 1);
    Calibration();
    gpio_put(LED_YELLOW, 0);
    printf("# calibration done: acc_Y_off=%.1f acc_Z_off=%.1f gyro_X_off=%.1f\n",
           acc_Y_offset, acc_Z_offset, gyro_X_offset);

    gpio_init(rotary_encorder_phaseA); gpio_set_dir(rotary_encorder_phaseA, GPIO_IN);
    gpio_init(rotary_encorder_phaseB); gpio_set_dir(rotary_encorder_phaseB, GPIO_IN);
    encoder_value = 0;
    add_repeating_timer_us(-ENC_PERIOD_US, rotary_encoder_check, NULL, &timer_encorder);
    imu_init();
    encoder_init();
    kf3_init(&kfA, encoder_value);
    kf3_init(&kfB, encoder_value);
    add_repeating_timer_us(-1000, ctrl_cb, NULL, &timer_ctrl);

    print_config();
    printf("# Commands: g=start  s=stop  ctrl=0/1  k1= k2= kI= fr_ccw= fr_cw= fl_ccw= fl_cw= sr= sl= sn= wfc= ka= kvf_ccw= kvf_cw= kvs= prof=0..5 (ctrl1)  kp= kd= ki= kt= (ctrl0)  vlim=\n");
    printf("#STOP\n");

    float W0 = 0.0f, I = 0.0f;
    char  line[32];
    int   len = 0;
    int   sub = 0;
    uint32_t t0   = time_us_32();
    uint32_t next = t0;

    while (1) {
        // --- コマンド受信（1行） ---
        int ch;
        while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
            if (ch == '\r' || ch == '\n') {
                line[len] = '\0';
                if (strcmp(line, "g") == 0) {
                    uint32_t st = save_and_disable_interrupts();
                    g_P0  = P_angle_ave;
                    g_th0 = (float)encoder_value * rad_per_cnt;
                    th_ref = g_th0; w_ref = 0.0f; seen_seq = g_imu_seq; g_I = 0.0f;
                    prof_ms = 0; prof_w = 0.0f; prof_a = 0.0f; g_ref_deg = 0.0f; g_seg = 0; g_prof_done = false;
                    g_v_cmd = 0.0f;
                    for (int i = 0; i < 5; i++) { innovA[i] = innovB[i] = 0.0f; innovN[i] = 0; }
                    g_run = true;
                    restore_interrupts(st);
                    W0 = W_angle_ave; I = 0.0f;
                    printf("#RUN ctrl=%d prof=%d P0=%.1f W0=%.1f\n", ctrl, ctrl == 1 ? prof : 0, g_P0 - balance, W0);
                } else if (strcmp(line, "s") == 0) {
                    g_run = false; printf("#STOP\n");
                } else if (strncmp(line, "ctrl=", 5) == 0) {
                    if (g_run) printf("# ctrl: stop first (s)\n");
                    else { ctrl = atoi(line + 5) == 1 ? 1 : 0; sub = 0; print_config(); }
                }
                else if (strncmp(line, "prof=", 5) == 0) {
                    if (g_run) printf("# prof: stop first (s)\n");
                    else { int v = atoi(line + 5); prof = (v >= 0 && v <= 5) ? v : 0; print_config(); }
                }
                else if (strncmp(line, "k1=", 3) == 0)     { k1   = atof(line + 3); print_config(); }
                else if (strncmp(line, "k2=", 3) == 0)     { k2   = atof(line + 3); print_config(); }
                else if (strncmp(line, "kI=", 3) == 0)     { kI   = atof(line + 3); print_config(); }
                else if (strncmp(line, "dr=", 3) == 0)     { dr   = atof(line + 3); print_config(); }
                else if (strncmp(line, "fr_ccw=", 7) == 0) { fr_ccw = atof(line + 7); print_config(); }
                else if (strncmp(line, "fr_cw=", 6) == 0)  { fr_cw  = atof(line + 6); print_config(); }
                else if (strncmp(line, "fl_ccw=", 7) == 0) { fl_ccw = atof(line + 7); print_config(); }
                else if (strncmp(line, "fl_cw=", 6) == 0)  { fl_cw  = atof(line + 6); print_config(); }
                else if (strncmp(line, "sr=", 3) == 0)     { sr   = atof(line + 3); print_config(); }
                else if (strncmp(line, "sl=", 3) == 0)     { sl   = atof(line + 3); print_config(); }
                else if (strncmp(line, "sn=", 3) == 0)     { sn   = atoi(line + 3); print_config(); }
                else if (strncmp(line, "wfc=", 4) == 0)    { wfc  = atof(line + 4); if (wfc < 0.1f) wfc = 0.1f; print_config(); }
                else if (strncmp(line, "ka=", 3) == 0)     { ka   = atof(line + 3); print_config(); }
                else if (strncmp(line, "kvf_ccw=", 8) == 0) { kvf_ccw = atof(line + 8); print_config(); }
                else if (strncmp(line, "kvf_cw=", 7) == 0)  { kvf_cw  = atof(line + 7); print_config(); }
                else if (strncmp(line, "kvs=", 4) == 0)    { kvs  = atof(line + 4); print_config(); }
                else if (strncmp(line, "dl=", 3) == 0)     { dl   = atof(line + 3); print_config(); }
                else if (strncmp(line, "lccw=", 5) == 0)   { lccw = atof(line + 5); print_config(); }
                else if (strncmp(line, "lcw=", 4) == 0)    { lcw  = atof(line + 4); print_config(); }
                else if (strncmp(line, "kp=", 3) == 0)     { kp   = atof(line + 3); print_config(); }
                else if (strncmp(line, "kd=", 3) == 0)     { kd   = atof(line + 3); print_config(); }
                else if (strncmp(line, "ki=", 3) == 0)     { ki   = atof(line + 3); print_config(); }
                else if (strncmp(line, "kt=", 3) == 0)     { kt   = atof(line + 3); print_config(); }
                else if (strncmp(line, "vlim=", 5) == 0)   { vlim = atof(line + 5); print_config(); }
                len = 0;
            } else if (len < (int)sizeof(line) - 1) {
                line[len++] = (char)ch;
            }
        }

        // --- IMU（ctrl=1: 2ms, ctrl=0: 10ms） ---
        int imu_ms = ctrl == 1 ? IMU_MS_SF : IMU_MS_PD;
        imu_update();
        g_P  = P_angle_ave;
        g_Pd = P_angle_dot_ave;
        g_imu_seq++;

        // --- 10ms 毎: 車輪（Pend_2026 の前処理）、ctrl=0 の制御、ログ ---
        sub += imu_ms;
        if (sub >= 10) {
            sub = 0;
            get_W_angle();
            get_W_angle_dot();

            float p   = P_angle_ave - balance;
            bool  use_prof = ctrl == 1 && prof > 0;
            float ref = use_prof ? g_ref_deg : -(P_angle_ave - g_P0);
            float enc = ((float)encoder_value * rad_per_cnt - g_th0) * rad2deg;
            float w   = W_angle_ave - W0;

            if (g_run && ctrl == 0) {
                float e  = ref - w;
                float ed = -P_angle_dot_ave - W_angle_dot_ave;
                float v  = (kp * e + kd * ed) * deg2rad + I;
                float V  = clampf(v, -vlim, vlim);
                I += 0.01f * (ki * e * deg2rad + kt * (V - v));
                g_v_cmd = V;
            } else {
                I = 0.0f;
            }

            float V = g_V;
            gpio_put(LED_BLUE, V > 0.0f);
            gpio_put(LED_RED,  V < 0.0f);
            printf("%lu,%.2f,%.1f,%.2f,%.1f,%.2f,%.3f,%d,%.3f,%.2f,%.1f,%.3f,%d,%.3f,%d,%.1f,%d,%.1f,%.3f\n",
                   (unsigned long)((time_us_32() - t0) / 1000), p, P_angle_dot_ave,
                   w, W_angle_dot_ave, ref, V, g_run ? 1 : 0, ctrl == 1 ? g_I : I,
                   (k3_th - g_th0) * rad2deg, k3_w * rad2deg, k3_d, ctrl, g_VL, g_sf, enc, use_prof ? g_seg : 0,
                   kfB.w * rad2deg, kfB.d);
            if (g_prof_done) {
                g_prof_done = false;
                printf("#END prof=%d\n", prof);
                // イノベーション RMS [deg]（エンコーダと KF の1ms予測の差、小さいほどモデルが合っている）
                for (int i = 0; i < 5; i++)
                    if (innovN[i] > 0)
                        printf("#INNOV seg=%d A=%.4f B=%.4f n=%lu\n", i, sqrtf(innovA[i] / innovN[i]) * rad2deg,
                               sqrtf(innovB[i] / innovN[i]) * rad2deg, (unsigned long)innovN[i]);
                printf("#STOP\n");
            }
        }

        next += imu_ms * 1000;
        if ((int32_t)(next - time_us_32()) < 0) next = time_us_32();   // 遅れたら追いつかせない
        while ((int32_t)(next - time_us_32()) > 0) tight_loop_contents();
    }
}
