#include "encoder.h"

// Internal state
static int phaseA, phaseB;
static int code  = 0;
static int table[16] = { 0, 1, -1, 0,  -1, 0, 0, 1,  1, 0, 0, -1,  0, -1, 1, 0 };

static int   w_angle_idx     = 0;
static int   w_angle_dot_idx = 0;
static float W_angle_sum     = 0.0f;
static float W_angle_dot_sum = 0.0f;
static float W_angle_data[W_ANGLE_MA_SIZE];
static float W_angle_dot_data[W_DOT_MA_SIZE];

// Exported values
int   encoder_value = 0;
float W_angle, W_angle_ave, W_angle_dot, W_angle_dot_ave;

struct repeating_timer timer_encorder;
bool  cancelled_encorder;

static uint32_t t_start;
uint32_t t_end_encoder;

// 取りこぼしの点検（起動からの累計、main が 0.5s 毎の差を表示）: A/B が 1 回の読み取りで同時に変わった回数
volatile uint32_t enc_n_bad = 0;
static bool enc_first = true;

//=========================================================
// Read phase A/B pins
//=========================================================
int read_encoder(void) {
    phaseA = gpio_get(rotary_encorder_phaseA);
    phaseB = gpio_get(rotary_encorder_phaseB);
    return (phaseB << 1) + phaseA;
}

//=========================================================
// Timer callback (ENC_PERIOD_US) — gray code decoding
//=========================================================
bool rotary_encoder_check(struct repeating_timer* t) {
    uint32_t status = save_and_disable_interrupts();

    t_start = time_us_32();

    int temp = read_encoder();
    if (!enc_first && ((code & 3) ^ temp) == 3) enc_n_bad++;   // 数えるだけ（table では 0 = 数えない）
    enc_first = false;
    code = ((code << 2) + temp) & 0xf;
    encoder_value += table[code];

    t_end_encoder = time_us_32() - t_start;

    restore_interrupts(status);
    return true;
}

//=========================================================
// Wheel angle [degree] with 70ms moving average (W_ANGLE_MA_SIZE 点)
//=========================================================
float get_W_angle(void) {
    W_angle = (float)encoder_value * ENC_DEG_PER_CNT;

    if ((W_angle > W_ANGLE_LIMIT) || (W_angle < -W_ANGLE_LIMIT))
        W_angle = W_angle_ave;

    W_angle_sum -= W_angle_data[w_angle_idx];
    W_angle_data[w_angle_idx] = W_angle;
    W_angle_sum += W_angle_data[w_angle_idx];
    w_angle_idx = (w_angle_idx + 1) % W_ANGLE_MA_SIZE;
    if (w_angle_idx == 0) {   // 一周ごとに合計を計算し直す（float の足し引きの誤差が積み上がらないように）
        W_angle_sum = 0.0f;
        for (int i = 0; i < W_ANGLE_MA_SIZE; i++) W_angle_sum += W_angle_data[i];
    }
    W_angle_ave = W_angle_sum / W_ANGLE_MA_SIZE;

    return W_angle;
}

//=========================================================
// Wheel angular velocity [degree/s] — 50ms difference
//=========================================================
float get_W_angle_dot(void) {
    // current sample vs W_DOT_DIFF_N samples ago (50ms: 10ms 周期なら 5、1ms なら 50)。W_ANGLE_MA_SIZE > W_DOT_DIFF_N が必要
    int cur  = (w_angle_idx - 1 + W_ANGLE_MA_SIZE) % W_ANGLE_MA_SIZE;
    int prev = (w_angle_idx - 1 - W_DOT_DIFF_N + W_ANGLE_MA_SIZE) % W_ANGLE_MA_SIZE;
    W_angle_dot = (W_angle_data[cur] - W_angle_data[prev]) / W_ANGLE_DOT_DT;

    if ((W_angle_dot > W_ANGLE_DOT_LIMIT) || (W_angle_dot < -W_ANGLE_DOT_LIMIT))
        W_angle_dot = W_angle_dot_ave;

    W_angle_dot_sum -= W_angle_dot_data[w_angle_dot_idx];
    W_angle_dot_data[w_angle_dot_idx] = W_angle_dot;
    W_angle_dot_sum += W_angle_dot_data[w_angle_dot_idx];
    w_angle_dot_idx = (w_angle_dot_idx + 1) % W_DOT_MA_SIZE;
    if (w_angle_dot_idx == 0) {
        W_angle_dot_sum = 0.0f;
        for (int i = 0; i < W_DOT_MA_SIZE; i++) W_angle_dot_sum += W_angle_dot_data[i];
    }
    W_angle_dot_ave = W_angle_dot_sum / W_DOT_MA_SIZE;

    return W_angle_dot;
}

//=========================================================
// Fill moving average buffers with current reading
//=========================================================
void encoder_init(void) {
    float init_angle = (float)encoder_value * ENC_DEG_PER_CNT;
    W_angle     = init_angle;
    W_angle_ave = init_angle;
    for (int i = 0; i < W_ANGLE_MA_SIZE; i++) W_angle_data[i] = init_angle;
    W_angle_sum = init_angle * W_ANGLE_MA_SIZE;
    w_angle_idx = 0;

    W_angle_dot     = 0.0f;
    W_angle_dot_ave = 0.0f;
    for (int i = 0; i < W_DOT_MA_SIZE; i++) W_angle_dot_data[i] = 0.0f;
    W_angle_dot_sum = 0.0f;
    w_angle_dot_idx = 0;
}
