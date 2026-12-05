// enc_miss.c
// エンコーダ取りこぼし検出: 読み取り周期 10/20/50/100/200us を並行比較
//
// 10us基本タイマーで A/B を1回読み、各デコーダは分周した周期でだけその値を使う
// （全デコーダが同じ瞬間の信号を見るので、周期の違いだけを比較できる）
// 取りこぼし: 前回読み取りから A と B が同時に変化 (prev ^ cur == 3)
//
// シリアル(USB)入力: 整数 → 右モーターPWM (-1023〜1023, 0=停止) / r → カウンタリセット
//   停止中に0以外を入力すると計測開始（カウンタリセット・#RUN）、0で停止（#STOP）
//   計測中に0以外を入力するとPWMだけ変更（カウンタは継続）
// 出力: t_ms,pwm,rpm,c10,c20,c50,c100,c200,m10,m20,m50,m100,m200
//   c* = カウント, m* = 取りこぼし回数, rpm = 10usデコーダから算出した車軸回転数

#include <stdio.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/timer.h"
#include "hardware/sync.h"

#define MotorR_FIN    12
#define MotorR_RIN    13
#define ENC_A         16
#define ENC_B         17   // ENC_A+1 であること（2bitまとめて読む）

#define PWM_MAX       1023
#define CNT_PER_REV   400.0f   // 0.9deg/count
#define BASE_US       10
#define PRINT_MS      200

#define N_DEC 5
static const int dec_div[N_DEC] = { 1, 2, 5, 10, 20 };   // 10/20/50/100/200us
static const int table[16] = { 0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0 };

typedef struct {
    int               code;
    int               div_cnt;
    volatile int      count;
    volatile uint32_t miss;
} decoder_t;

static decoder_t dec[N_DEC];
static struct repeating_timer timer_enc;

static inline int read_ab(void) {
    return (int)((gpio_get_all() >> ENC_A) & 0x3);
}

static bool enc_cb(struct repeating_timer *t) {
    int temp = read_ab();
    for (int i = 0; i < N_DEC; i++) {
        decoder_t *d = &dec[i];
        if (++d->div_cnt < dec_div[i]) continue;
        d->div_cnt = 0;
        if (((d->code & 0x3) ^ temp) == 0x3) d->miss++;
        d->code   = ((d->code << 2) | temp) & 0xf;
        d->count += table[d->code];
    }
    return true;
}

static void reset_decoders(void) {
    uint32_t st = save_and_disable_interrupts();
    int temp = read_ab();
    for (int i = 0; i < N_DEC; i++) {
        dec[i].code    = (temp << 2) | temp;
        dec[i].div_cnt = 0;
        dec[i].count   = 0;
        dec[i].miss    = 0;
    }
    restore_interrupts(st);
}

// ---- モーター (右, FIN=CCW / RIN=CW) ----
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
    if (val >  PWM_MAX) val =  PWM_MAX;
    if (val < -PWM_MAX) val = -PWM_MAX;
    pwm_set_chan_level(pwm_slice, PWM_CHAN_A, val > 0 ? (uint16_t)val    : 0);
    pwm_set_chan_level(pwm_slice, PWM_CHAN_B, val < 0 ? (uint16_t)(-val) : 0);
}

// ---- シリアル行入力 (非ブロッキング) ----
#define LINE_LEN 16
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
    sleep_ms(2000);   // USB CDC 接続待ち

    gpio_init(ENC_A); gpio_set_dir(ENC_A, GPIO_IN);
    gpio_init(ENC_B); gpio_set_dir(ENC_B, GPIO_IN);
    motor_init();

    reset_decoders();
    add_repeating_timer_us(-BASE_US, enc_cb, NULL, &timer_enc);

    printf("# enc_miss  (PWM整数入力 / r = reset)\n");
    printf("# t_ms,pwm,rpm,c10,c20,c50,c100,c200,m10,m20,m50,m100,m200\n");

    int      pwm      = 0;
    bool     running  = false;
    uint32_t t0       = 0;
    uint32_t t_print  = 0;
    int      cnt_prev = 0;

    while (1) {
        if (get_line()) {
            if (line_buf[0] == 'r' || line_buf[0] == 'R') {
                reset_decoders();
                cnt_prev = 0;
                printf("# reset\n");
            } else {
                pwm = atoi(line_buf);
                if (pwm >  PWM_MAX) pwm =  PWM_MAX;
                if (pwm < -PWM_MAX) pwm = -PWM_MAX;
                motor_set(pwm);
                if (pwm != 0 && !running) {
                    // 計測開始: カウンタをリセットして出力を始める
                    reset_decoders();
                    cnt_prev = 0;
                    t0 = t_print = to_ms_since_boot(get_absolute_time());
                    running = true;
                    printf("#RUN pwm=%d\n", pwm);
                } else if (pwm != 0) {
                    printf("# pwm=%d\n", pwm);
                } else if (running) {
                    running = false;
                    printf("#STOP\n");
                }
            }
        }

        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (running && now - t_print >= PRINT_MS) {
            float dt = (float)(now - t_print) * 0.001f;
            t_print = now;

            int c[N_DEC];
            uint32_t m[N_DEC];
            for (int i = 0; i < N_DEC; i++) { c[i] = dec[i].count; m[i] = dec[i].miss; }

            float rpm = (float)(c[0] - cnt_prev) / CNT_PER_REV / dt * 60.0f;
            cnt_prev = c[0];

            printf("%u,%d,%.1f,%d,%d,%d,%d,%d,%u,%u,%u,%u,%u\n",
                   (unsigned)(now - t0), pwm, rpm,
                   c[0], c[1], c[2], c[3], c[4],
                   (unsigned)m[0], (unsigned)m[1], (unsigned)m[2], (unsigned)m[3], (unsigned)m[4]);
        }
    }
}
