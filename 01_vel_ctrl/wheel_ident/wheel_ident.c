// wheel_ident.c
// 車輪モデル同定（低速域）: 回転中の PWM 段差応答を 1ms でエンコーダカウントごと記録
//
// コマンド (USB): "P1 P2" (例: "100 120", CW は負値 "-90 -110")
//   → PWM を P1 (SEG_MS) → P2 (SEG_MS) → P1 (SEG_MS) と切り替え、終了後ブレーキ
//   不感帯補償なしの生PWM（V_eff = PWM / PWM_VOLT_SCALE は PC 側で換算）
// 出力: "#RUN P1 P2 seg_ms" → "t_ms,pwm,count" を 1ms 毎 → "#END"
// 右モーターのみ駆動、左モーターはブレーキ。車輪を浮かせた空転状態で使用

#include <stdio.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/timer.h"
#include "hardware/sync.h"

#define MotorR_FIN    12
#define MotorR_RIN    13
#define MotorL_FIN    14
#define MotorL_RIN    15
#define ENC_A         16
#define ENC_B         17
#define LED_BLUE      21

#define PWM_MAX        1023
#define ENC_PERIOD_US  50
#define CTRL_PERIOD_US 1000
#define SEG_MS         3000

// ---- エンコーダ ----
static volatile int encoder_value = 0;
static int enc_code = 0;
static const int enc_table[16] = { 0,1,-1,0,-1,0,0,1,1,0,0,-1,0,-1,1,0 };
static struct repeating_timer timer_enc;

static bool encoder_cb(struct repeating_timer *t) {
    (void)t;
    int ab = (int)((gpio_get_all() >> ENC_A) & 0x3);   // bit0=A, bit1=B
    enc_code = ((enc_code << 2) | ab) & 0xf;
    encoder_value += enc_table[enc_code];
    return true;
}

// ---- モーター ----
static uint slice_R;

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
    uint sl_f = pwm_gpio_to_slice_num(MotorL_FIN);
    uint sl_r = pwm_gpio_to_slice_num(MotorL_RIN);
    pwm_set_wrap(sl_f, PWM_MAX);
    pwm_set_wrap(sl_r, PWM_MAX);
    pwm_set_chan_level(sl_f, PWM_CHAN_A, PWM_MAX);
    pwm_set_chan_level(sl_r, PWM_CHAN_B, PWM_MAX);
    pwm_set_enabled(sl_f, true);
    pwm_set_enabled(sl_r, true);
}

static void motor_set_pwm(int pwm) {
    if (pwm >  PWM_MAX) pwm =  PWM_MAX;
    if (pwm < -PWM_MAX) pwm = -PWM_MAX;
    if (pwm > 0) {
        pwm_set_chan_level(slice_R, PWM_CHAN_A, (uint16_t)pwm);
        pwm_set_chan_level(slice_R, PWM_CHAN_B, 0);
    } else if (pwm < 0) {
        pwm_set_chan_level(slice_R, PWM_CHAN_A, 0);
        pwm_set_chan_level(slice_R, PWM_CHAN_B, (uint16_t)(-pwm));
    } else {
        pwm_set_chan_level(slice_R, PWM_CHAN_A, PWM_MAX);   // ブレーキ
        pwm_set_chan_level(slice_R, PWM_CHAN_B, PWM_MAX);
    }
}

// ---- 1ms 記録 ----
typedef struct { uint32_t t_ms; int16_t pwm; int32_t count; } LogSample;
#define LOG_BUF 512
static LogSample log_buf[LOG_BUF];
static volatile uint32_t log_head = 0, log_tail = 0;
static volatile uint32_t log_drop = 0;

static volatile bool g_running = false;
static volatile bool g_done    = false;
static volatile int  g_p1 = 0, g_p2 = 0;
static uint32_t tick = 0;
static struct repeating_timer timer_ctrl;

static bool ctrl_cb(struct repeating_timer *t) {
    (void)t;
    if (!g_running) return true;
    tick++;
    int pwm;
    if      (tick <= SEG_MS)     pwm = g_p1;
    else if (tick <= SEG_MS * 2) pwm = g_p2;
    else if (tick <= SEG_MS * 3) pwm = g_p1;
    else {
        motor_set_pwm(0);
        g_running = false;
        g_done = true;
        return true;
    }
    motor_set_pwm(pwm);

    uint32_t next = (log_head + 1) % LOG_BUF;
    if (next == log_tail) {
        log_drop++;
    } else {
        log_buf[log_head] = (LogSample){ tick, (int16_t)pwm, encoder_value };
        log_head = next;
    }
    return true;
}

static void drain_log(void) {
    while (log_tail != log_head) {
        LogSample s = log_buf[log_tail];
        log_tail = (log_tail + 1) % LOG_BUF;
        printf("%lu,%d,%ld\n", (unsigned long)s.t_ms, s.pwm, (long)s.count);
    }
}

// ---- シリアル行入力 ----
#define LINE_LEN 32
static char line_buf[LINE_LEN];
static int  line_len = 0;

static bool get_line(void) {
    int ch = getchar_timeout_us(0);
    if (ch == PICO_ERROR_TIMEOUT) return false;
    if (ch == '\r' || ch == '\n') {
        if (line_len == 0) return false;
        line_buf[line_len] = '\0';
        line_len = 0;
        return true;
    }
    if (line_len < LINE_LEN - 1) line_buf[line_len++] = (char)ch;
    return false;
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    gpio_init(ENC_A); gpio_set_dir(ENC_A, GPIO_IN);
    gpio_init(ENC_B); gpio_set_dir(ENC_B, GPIO_IN);
    gpio_init(LED_BLUE); gpio_set_dir(LED_BLUE, GPIO_OUT);
    motor_init();
    motor_set_pwm(0);

    add_repeating_timer_us(-ENC_PERIOD_US, encoder_cb, NULL, &timer_enc);
    add_repeating_timer_us(-CTRL_PERIOD_US, ctrl_cb, NULL, &timer_ctrl);

    printf("# wheel_ident  cmd: \"P1 P2\" (PWM, CW negative)  seg=%dms x3\n", SEG_MS);

    while (1) {
        if (get_line()) {
            if (line_buf[0] == 's') {          // 中断
                g_running = false;
                motor_set_pwm(0);
                gpio_put(LED_BLUE, 0);
                printf("#ABORT\n");
            } else if (!g_running) {
                char *end;
                long p1 = strtol(line_buf, &end, 10);
                long p2 = strtol(end, NULL, 10);
                g_p1 = (int)p1; g_p2 = (int)p2;
                tick = 0;
                log_tail = log_head;
                log_drop = 0;
                printf("#RUN %d %d %d\n", g_p1, g_p2, SEG_MS);
                gpio_put(LED_BLUE, 1);
                g_running = true;
            }
        }
        drain_log();
        if (g_done) {
            g_done = false;
            drain_log();
            gpio_put(LED_BLUE, 0);
            if (log_drop) printf("# log_drop=%lu\n", (unsigned long)log_drop);
            printf("#END\n");
        }
        sleep_ms(1);
    }
}
