// step_resp.c
// 右モーター ステップ応答測定
//
// 手順: UARTでPWM値入力 → 青ボタンで5秒計測 → #END
// 出力: t_ms,V1,V2,omega   (V1=ADC0/OUT1, V2=ADC1/OUT2, omega[rad/s])
//
// ADC基準: pin35(ADC_VREF)に5V印加 → 0〜5V測定可
// 角速度: 5サンプル2点差分 + MA7 (Pend_2026と同じ前処理)

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/adc.h"
#include "hardware/timer.h"
#include "hardware/sync.h"

// ピン定義
#define MotorR_FIN    12
#define MotorR_RIN    13
#define BUTTON_BLUE   19
#define LED_BLUE      21
#define ENC_A         16
#define ENC_B         17
#define ADC0_PIN      26
#define ADC1_PIN      27

// PWM
#define PWM_MAX       1023

// ADC (VREF=5V)
#define ADC_VREF      5.0f
#define ADC_COUNTS    4096.0f

// エンコーダ・角速度
#define ENC_RAD_PER_CNT  (0.9f * 3.14159265f / 180.0f)
#define W_ANGLE_DOT_DT   0.05f   // 5サンプル × 10ms [s]
#define ANG_BUF          6       // 5サンプル差分用リングバッファ
#define W_DOT_MA_SIZE    7

// 計測
#define SAMPLE_MS     10
#define MEASURE_MS    5000
#define N_SAMPLES     (MEASURE_MS / SAMPLE_MS)   // 500

// ---- エンコーダ (25us タイマー) ----
static volatile int encoder_value = 0;
static int enc_code = 0;
static const int enc_table[16] = { 0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0 };
static struct repeating_timer timer_enc;

static bool encoder_cb(struct repeating_timer *t) {
    uint32_t st = save_and_disable_interrupts();
    int a = gpio_get(ENC_A);
    int b = gpio_get(ENC_B);
    int temp = (b << 1) | a;
    enc_code = ((enc_code << 2) | temp) & 0xf;
    encoder_value += enc_table[enc_code];
    restore_interrupts(st);
    return true;
}

// ---- 角速度バッファ ----
static float ah[ANG_BUF];
static int   aidx = 0, hist_cnt = 0;
static float wd_buf[W_DOT_MA_SIZE];
static float wd_sum = 0.0f;
static int   wd_idx = 0;

static float ma_push_wd(float v) {
    wd_sum -= wd_buf[wd_idx];
    wd_buf[wd_idx] = v;
    wd_sum += v;
    wd_idx = (wd_idx + 1) % W_DOT_MA_SIZE;
    return wd_sum / W_DOT_MA_SIZE;
}

static void reset_bufs(void) {
    for (int i = 0; i < ANG_BUF;       i++) ah[i]     = 0.0f;
    for (int i = 0; i < W_DOT_MA_SIZE; i++) wd_buf[i] = 0.0f;
    aidx = 0; hist_cnt = 0;
    wd_sum = 0.0f; wd_idx = 0;
}

// ---- モーター (右, GPIO12=FIN/CHAN_A, GPIO13=RIN/CHAN_B) ----
static uint pwm_slice;

static void motor_init(void) {
    gpio_set_function(MotorR_FIN, GPIO_FUNC_PWM);
    gpio_set_function(MotorR_RIN, GPIO_FUNC_PWM);
    pwm_slice = pwm_gpio_to_slice_num(MotorR_FIN);
    pwm_set_wrap(pwm_slice, PWM_MAX);
    pwm_set_chan_level(pwm_slice, PWM_CHAN_A, 0);
    pwm_set_chan_level(pwm_slice, PWM_CHAN_B, 0);
    pwm_set_enabled(pwm_slice, true);
}

static void motor_set(int val) {
    if (val > 0) {
        // CCW: FIN側
        pwm_set_chan_level(pwm_slice, PWM_CHAN_A, (uint16_t)val);
        pwm_set_chan_level(pwm_slice, PWM_CHAN_B, 0);
    } else if (val < 0) {
        // CW: RIN側
        pwm_set_chan_level(pwm_slice, PWM_CHAN_A, 0);
        pwm_set_chan_level(pwm_slice, PWM_CHAN_B, (uint16_t)(-val));
    } else {
        pwm_set_chan_level(pwm_slice, PWM_CHAN_A, 0);
        pwm_set_chan_level(pwm_slice, PWM_CHAN_B, 0);
    }
}

// ---- ADC ----
static void adc_sample(float *v1, float *v2) {
    adc_select_input(0);
    *v1 = (float)adc_read() * ADC_VREF / ADC_COUNTS;
    adc_select_input(1);
    *v2 = (float)adc_read() * ADC_VREF / ADC_COUNTS;
}

// ---- UART入力 (整数, 非ブロッキング) ----
#define UART_BUF_LEN 16
static char uart_buf[UART_BUF_LEN];
static int  uart_len = 0;

static bool uart_get_int(int *val) {
    int ch = getchar_timeout_us(0);
    if (ch == PICO_ERROR_TIMEOUT) return false;
    if (ch == '\r' || ch == '\n') {
        if (uart_len == 0) return false;
        uart_buf[uart_len] = '\0';
        *val = atoi(uart_buf);
        uart_len = 0;
        return true;
    }
    if (ch == '\b' || ch == 127) {
        if (uart_len > 0) uart_len--;
        return false;
    }
    if (uart_len < UART_BUF_LEN - 1)
        uart_buf[uart_len++] = (char)ch;
    return false;
}

// ---- ボタン (アクティブLow, 立ち下がり検出) ----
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

    // エンコーダ
    gpio_init(ENC_A); gpio_set_dir(ENC_A, GPIO_IN);
    gpio_init(ENC_B); gpio_set_dir(ENC_B, GPIO_IN);
    add_repeating_timer_us(-25, encoder_cb, NULL, &timer_enc);

    // ボタン
    gpio_init(BUTTON_BLUE);
    gpio_set_dir(BUTTON_BLUE, GPIO_IN);
    gpio_pull_up(BUTTON_BLUE);

    // LED
    gpio_init(LED_BLUE); gpio_set_dir(LED_BLUE, GPIO_OUT);

    // モーター
    motor_init();

    // ADC
    adc_init();
    adc_gpio_init(ADC0_PIN);
    adc_gpio_init(ADC1_PIN);

    reset_bufs();

    printf("# step_resp: Right motor step response\n");
    printf("# Enter PWM (-1023 to 1023) then press BLUE button.\n");
    printf("# Positive=CCW(FIN), Negative=CW(RIN), 5s measurement.\n");

    typedef enum { IDLE, MEASURE } State;
    State    state       = IDLE;
    int      pwm_val     = 0;
    bool     pwm_ready   = false;
    int      sample_cnt  = 0;
    uint32_t t_start     = 0;
    uint32_t next_sample = 0;

    while (1) {
        uint32_t now = to_ms_since_boot(get_absolute_time());

        if (state == IDLE) {
            int v;
            if (uart_get_int(&v)) {
                if (v >  PWM_MAX) v =  PWM_MAX;
                if (v < -PWM_MAX) v = -PWM_MAX;
                pwm_val   = v;
                pwm_ready = true;
                printf("# PWM set to %d. Press BLUE to start.\n", pwm_val);
            }

            if (button_just_pressed() && pwm_ready) {
                encoder_value = 0;
                reset_bufs();
                motor_set(pwm_val);
                gpio_put(LED_BLUE, 1);
                state      = MEASURE;
                sample_cnt = 0;
                t_start    = now;
                next_sample = now + SAMPLE_MS;
                printf("#RUN PWM=%d\n", pwm_val);
                printf("t_ms,V1,V2,omega\n");
            }
        }

        if (state == MEASURE && now >= next_sample) {
            next_sample += SAMPLE_MS;

            // 角速度
            float angle = (float)encoder_value * ENC_RAD_PER_CNT;
            ah[aidx] = angle;
            aidx = (aidx + 1) % ANG_BUF;
            if (hist_cnt < ANG_BUF) hist_cnt++;

            float w_dot_raw = 0.0f;
            if (hist_cnt >= ANG_BUF) {
                float cur  = ah[(aidx - 1 + ANG_BUF) % ANG_BUF];
                float prev = ah[aidx];   // 5サンプル前
                w_dot_raw  = (cur - prev) / W_ANGLE_DOT_DT;
            }
            float omega = ma_push_wd(w_dot_raw);

            // ADC
            float V1, V2;
            adc_sample(&V1, &V2);

            printf("%lu,%.4f,%.4f,%.4f\n",
                   (unsigned long)(now - t_start), V1, V2, omega);

            if (++sample_cnt >= N_SAMPLES) {
                motor_set(0);
                gpio_put(LED_BLUE, 0);
                state     = IDLE;
                pwm_ready = false;
                printf("#END\n");
                printf("# Done. Enter next PWM value.\n");
            }
        }

        sleep_ms(1);
    }
}
