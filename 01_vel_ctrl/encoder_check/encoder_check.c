#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/timer.h"
#include "hardware/sync.h"

#define ENC_A             16
#define ENC_B             17
#define ENC_DEG_PER_CNT   0.9f
#define CONTROL_PERIOD_MS 10
#define DT                0.01f   // 10ms [s]

static volatile int encoder_value = 0;
static int code = 0;
static const int table[16] = { 0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0 };

static struct repeating_timer timer_enc;

static bool encoder_cb(struct repeating_timer *t) {
    uint32_t st = save_and_disable_interrupts();
    int a    = gpio_get(ENC_A);
    int b    = gpio_get(ENC_B);
    int temp = (b << 1) | a;
    code = ((code << 2) | temp) & 0xf;
    encoder_value += table[code];
    restore_interrupts(st);
    return true;
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);   // USB CDC 接続待ち

    gpio_init(ENC_A); gpio_set_dir(ENC_A, GPIO_IN);
    gpio_init(ENC_B); gpio_set_dir(ENC_B, GPIO_IN);

    add_repeating_timer_us(-25, encoder_cb, NULL, &timer_enc);

    printf("# encoder_check  (r = reset)\n");
    printf("# t_ms,count,angle_deg,omega_deg_s\n");

    uint32_t t0 = to_ms_since_boot(get_absolute_time());

    // ３点後退差分用履歴 (最新3点のシフトレジスタ)
    float ah[3] = {0.0f, 0.0f, 0.0f};
    int   hist_cnt = 0;

    while (1) {
        int ch = getchar_timeout_us(0);
        if (ch == 'r' || ch == 'R') {
            encoder_value = 0;
            t0 = to_ms_since_boot(get_absolute_time());
            ah[0] = ah[1] = ah[2] = 0.0f;
            hist_cnt = 0;
            printf("# reset\n");
        }

        uint32_t t_ms = to_ms_since_boot(get_absolute_time()) - t0;
        float angle   = (float)encoder_value * ENC_DEG_PER_CNT;

        // シフト
        ah[0] = ah[1];
        ah[1] = ah[2];
        ah[2] = angle;
        if (hist_cnt < 3) hist_cnt++;

        // ω(t) = [3θ(t) - 4θ(t-h) + θ(t-2h)] / (2h)
        float omega = 0.0f;
        if (hist_cnt >= 3) {
            omega = (3.0f * ah[2] - 4.0f * ah[1] + ah[0]) / (2.0f * DT);
        }

        printf("%u,%d,%.2f,%.1f\n", (unsigned)t_ms, (int)encoder_value, angle, omega);
        sleep_ms(CONTROL_PERIOD_MS);
    }
}
