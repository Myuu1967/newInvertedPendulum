#include "config.h"
#include "imu.h"
#include "encoder.h"
#include "motor.h"
#include "kf.h"
#include "pico/multicore.h"
#include "pico/util/queue.h"
#include "pico/cyw43_arch.h"
#include "lwip/netif.h"
#include "lwip/ip4_addr.h"
#include "lwip/udp.h"
#include <stdarg.h>
#include "wifi_secret.h"   // WIFI_SSID, WIFI_PASSWORD（コミットしない）

//=========================================================
// Send "a\n" three times to synchronize PC-side logging
//=========================================================
static void send_a_3times(void) {
    sleep_ms(100);
    for (int i = 0; i < 3; i++) {
        uart_puts(UART_ID, "a\n");
        sleep_ms(1);
        gpio_put(LED_RED, 1); sleep_ms(499);
        gpio_put(LED_RED, 0); sleep_ms(500);
    }
}

//=========================================================
// UART utility (currently unused, kept for future use)
//=========================================================
static int char_to_int(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    printf("Error: Input character is not a digit.\n");
    return -1;
}

static void receive_string_uart(uart_inst_t* uart, char* buffer, size_t buffer_size) {
    size_t index = 0;
    char ch;
    while (index < buffer_size - 1) {
        ch = uart_getc(uart);
        if (ch == '\n') break;
        buffer[index++] = ch;
    }
    buffer[index] = '\0';
}

//=========================================================
// CPU load measurement: count idle-loop iterations in a fixed window
// (runs from RAM so flash XIP cache misses don't affect the count)
// 計測時はこのブロックと main() 内の計測ブロックのコメントを外す
//=========================================================
/*
#define LOAD_WINDOW_US 1000000

static uint32_t __no_inline_not_in_flash_func(count_idle_loop)(void) {
    uint32_t n  = 0;
    uint32_t t0 = time_us_32();
    while (time_us_32() - t0 < LOAD_WINDOW_US) n++;
    return n;
}
*/

//=========================================================
// core1: printf と USB コマンド（core0 の制御ループはキューに入れるだけ）
//=========================================================
enum { MSG_LOG, MSG_DBG, MSG_FALL, MSG_RESTART, MSG_INJ, MSG_CALIB, MSG_WAIT, MSG_START, MSG_MV };
typedef struct {
    uint8_t  kind;
    float    f[21];
    uint32_t u[24];
} out_msg_t;

#define OUT_Q_LEN 64
static queue_t           out_q;
static volatile uint32_t out_drop = 0;      // キューが一杯で捨てた数
static volatile bool     log_on   = false;  // log=1 のときだけ 10ms 毎に CSV（USB をつないで受信していないと printf が詰まるので初期は無効）
static uint32_t          out_t1;            // ログの時刻の基準 [us]

// ピンの PWM のレベルをハードウェアのレジスタから読む（点検 C1: 制御の変数ではなく実際に出している値）
static uint32_t pwm_level_of_pin(uint pin) {
    uint32_t cc = pwm_hw->slice[pwm_gpio_to_slice_num(pin)].cc;
    return pwm_gpio_to_channel(pin) == PWM_CHAN_A ? (cc & 0xffff) : (cc >> 16);
}

static void out_push(const out_msg_t* m) {
    if (!queue_try_add(&out_q, m)) out_drop++;
}

// UDP（core1 のみ）: ポート UDP_PORT で待ち、最後にパケットをくれた PC（hello かコマンド）へ、USB と同じ行を 1 行 1 パケットで送る
#define UDP_PORT 5005
static struct udp_pcb* u_pcb   = NULL;
static ip_addr_t       pc_addr;
static uint16_t        pc_port = 0;      // 0 = PC 不明（送らない）
static uint32_t        udp_tx = 0, udp_err = 0, udp_rx = 0;

// Wi-Fi の経過（core1 のみ）: 状態の変化とつなぎ直しを起動からの時刻と一緒に残し、# udp pc= のときに 1 行で報告
//   （2026-11-11: PC が受信を始める前に何が起きたか分からなかったため）
#define WIFI_HIST_N 16
#define WIFI_HIST_RETRY 100   // つなぎ直し（状態の代わりに記録）
static uint32_t w_hist_t[WIFI_HIST_N];   // 起動からの時刻 [ms]
static int8_t   w_hist_s[WIFI_HIST_N];
static uint32_t w_hist_n = 0, w_retry_n = 0;

static void wifi_hist_add(int st) {
    w_hist_t[w_hist_n % WIFI_HIST_N] = to_ms_since_boot(get_absolute_time());
    w_hist_s[w_hist_n % WIFI_HIST_N] = (int8_t)st;
    w_hist_n++;
}

static void oprintf(const char* fmt, ...);
static void wifi_hist_print(void) {
    char b[240];
    int n = snprintf(b, sizeof(b), "# wifi hist n=%lu retry=%lu (s:st, R=retry):", (unsigned long)w_hist_n, (unsigned long)w_retry_n);
    uint32_t i0 = w_hist_n > WIFI_HIST_N ? w_hist_n - WIFI_HIST_N : 0;
    for (uint32_t i = i0; i < w_hist_n && n < (int)sizeof(b) - 16; i++) {
        int s = w_hist_s[i % WIFI_HIST_N];
        uint32_t t = w_hist_t[i % WIFI_HIST_N];
        if (s == WIFI_HIST_RETRY) n += snprintf(b + n, sizeof(b) - n, " %lu.%lu:R", (unsigned long)(t / 1000), (unsigned long)(t % 1000 / 100));
        else                      n += snprintf(b + n, sizeof(b) - n, " %lu.%lu:%d", (unsigned long)(t / 1000), (unsigned long)(t % 1000 / 100), s);
    }
    oprintf("%s\n", b);
}

// printf の代わり: USB に出し、PC が分かっていれば UDP でも送る
static void oprintf(const char* fmt, ...) {
    char b[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof(b)) n = sizeof(b) - 1;
    printf("%s", b);
    if (u_pcb && pc_port) {
        struct pbuf* p = pbuf_alloc(PBUF_TRANSPORT, n, PBUF_RAM);
        if (p) {
            memcpy(p->payload, b, n);
            if (udp_sendto(u_pcb, p, &pc_addr, pc_port) == ERR_OK) udp_tx++; else udp_err++;
            pbuf_free(p);
        } else {
            udp_err++;
        }
    }
}

// USB コマンド（1行）: bal=X → 釣り合い角 balance [deg]、log=0/1 → 10ms ログ、kg=X → K 全体の倍率、kwd=X → θ̇w の項（K[3]）だけの倍率、k0=X〜k3=X → K の各値、ki=X / i_lim=X → 積分型サーボ系 ∫θ̂w の係数・上限 [V]、pd_ma=N → Pd の移動平均の点数
//   kf=0/1 → 制御に使う状態（0 = 今の処理、1 = 全体 KF）、dc_g=X / dc_tau=X / dc_lim=X → d̂ のゆっくりした補償（倍率・時定数 [s]・上限 [V]）
//   lccw=X / lcw=X → 左モーターの電圧の倍率（CCW / CW）、inj_a=X → 正弦波の振幅 [V]、inj_f=X → 周波数を固定 [Hz]（0 で止める）、sweep=1/0 → 3〜15Hz を各4秒ずつ / 止める
//   mv=1/0 → 前後の移動の目標軌道の開始 / 停止（0 に戻ったところで止める）、mv_a=X [cm] / mv_T=X [s] / mv_h=X [s] → 振幅・1 回の移動の時間・端で止まる時間
//   mv_ctrl=0/1 → 定点制御 / 前後の制御（止まっている間に切り替わる）、mv_ifz=0/1 → 前後の制御の移動区間で積分を止める
//   mv_fccw=X / mv_fcw=X / mv_fs=X → 摩擦のフィードフォワード（動摩擦 前進 / 後退・静止摩擦）[V]、mv_tff=X → 傾きのフィードフォワードの倍率（0〜1）
static void core1_command(const char* line) {
    if (strncmp(line, "bal=", 4) == 0) {
        balance = atof(line + 4);
        oprintf("# balance=%.2f\n", balance);
    } else if (strncmp(line, "log=", 4) == 0) {
        log_on = atof(line + 4) > 0.5f;
        oprintf("# log=%d  t_ms,P,Pd,W,Wd,enc,V,run,d,fi,Pdr,rf,rr,lf,lr,Ph,Wh,Pdh,Wdh,dh,Pa,kc,vi,wr,wdr,ms,mc,vf,tp,vff\n", log_on ? 1 : 0);
    } else if (strncmp(line, "kf=", 3) == 0) {
        kf_ctrl = atof(line + 3) > 0.5f ? 1 : 0;
        oprintf("# kf=%d\n", kf_ctrl);
    } else if (strncmp(line, "kg=", 3) == 0) {
        k_gain = atof(line + 3);
        oprintf("# kg=%.2f\n", k_gain);
    } else if (strncmp(line, "kwd=", 4) == 0) {
        kwd = atof(line + 4);
        oprintf("# kwd=%.3f\n", kwd);
    } else if (line[0] == 'k' && line[1] >= '0' && line[1] <= '3' && line[2] == '=') {   // k0=X〜k3=X → K[0]〜K[3]（2026-10-28 C4）
        int i = line[1] - '0';
        K[i] = atof(line + 3);
        oprintf("# k%d=%.4f\n", i, K[i]);
    } else if (strncmp(line, "ki=", 3) == 0) {   // 積分型サーボ系（Pend_2026_I）
        ki = atof(line + 3);
        oprintf("# ki=%.4f\n", ki);
    } else if (strncmp(line, "i_lim=", 6) == 0) {
        float v = atof(line + 6);
        i_lim = v > 0.0f ? v : 0.0f;
        oprintf("# i_lim=%.3f\n", i_lim);
    } else if (strncmp(line, "dc_g=", 5) == 0) {
        dc_g = atof(line + 5);
        oprintf("# dc_g=%.3f\n", dc_g);
    } else if (strncmp(line, "dc_tau=", 7) == 0) {
        float v = atof(line + 7);
        dc_tau = v > 0.0f ? v : 0.0f;
        oprintf("# dc_tau=%.3f\n", dc_tau);
    } else if (strncmp(line, "dc_lim=", 7) == 0) {
        float v = atof(line + 7);
        dc_lim = v > 0.0f ? v : 0.0f;
        oprintf("# dc_lim=%.3f\n", dc_lim);
    } else if (strncmp(line, "lccw=", 5) == 0) {
        l_ccw = atof(line + 5);
        oprintf("# lccw=%.3f\n", l_ccw);
    } else if (strncmp(line, "lcw=", 4) == 0) {
        l_cw = atof(line + 4);
        oprintf("# lcw=%.3f\n", l_cw);
    } else if (strncmp(line, "pd_ma=", 6) == 0) {   // Pd の移動平均の時間幅 [ms]（制御周期の点数に丸める）
        int n = (int)(atof(line + 6) * 1000.0f / CTRL_PERIOD_US + 0.5f);
        if (n < 1) n = 1;
        if (n > P_ANGLE_DOT_MA_SIZE) n = P_ANGLE_DOT_MA_SIZE;
        pd_ma_n = n;
        oprintf("# pd_ma=%d ms (%d pts)\n", pd_ma_n * CTRL_PERIOD_US / 1000, pd_ma_n);
    } else if (strncmp(line, "inj_a=", 6) == 0) {
        inj_amp = atof(line + 6);
        oprintf("# inj_a=%.2f V\n", inj_amp);
    } else if (strncmp(line, "inj_f=", 6) == 0) {
        float f = atof(line + 6);
        inj_req_f = f > 0.0f ? f : 0.0f;
    } else if (strncmp(line, "sweep=", 6) == 0) {
        inj_req_sw = atof(line + 6) > 0.5f ? 1 : 0;
    } else if (strncmp(line, "mv=", 3) == 0) {   // 前後の移動（2026-10-30）
        mv_req = atof(line + 3) > 0.5f ? 1 : 0;
    } else if (strncmp(line, "mv_ctrl=", 8) == 0) {
        mv_ctrl = atof(line + 8) > 0.5f ? 1 : 0;
        oprintf("# mv_ctrl=%d (%s)\n", mv_ctrl, mv_seg >= 0 ? "moving: applied after mv off" : "applied");
    } else if (strncmp(line, "mv_ifz=", 7) == 0) {
        mv_ifz = atof(line + 7) > 0.5f ? 1 : 0;
        oprintf("# mv_ifz=%d\n", mv_ifz);
    } else if (strncmp(line, "mv_fccw=", 8) == 0) {
        mv_fccw = atof(line + 8);
        oprintf("# mv_fccw=%.3f\n", mv_fccw);
    } else if (strncmp(line, "mv_fcw=", 7) == 0) {
        mv_fcw = atof(line + 7);
        oprintf("# mv_fcw=%.3f\n", mv_fcw);
    } else if (strncmp(line, "mv_fs=", 6) == 0) {
        mv_fs = atof(line + 6);
        oprintf("# mv_fs=%.3f\n", mv_fs);
    } else if (strncmp(line, "mv_tff=", 7) == 0) {
        mv_tff = atof(line + 7);
        oprintf("# mv_tff=%.3f\n", mv_tff);
    } else if (strncmp(line, "mv_a=", 5) == 0) {
        float v = atof(line + 5);
        mv_a = v < 0.0f ? 0.0f : (v > 20.0f ? 20.0f : v);
        oprintf("# mv_a=%.2f cm\n", mv_a);
    } else if (strncmp(line, "mv_T=", 5) == 0) {
        float v = atof(line + 5);
        mv_T = v < 0.3f ? 0.3f : v;
        oprintf("# mv_T=%.2f s\n", mv_T);
    } else if (strncmp(line, "mv_h=", 5) == 0) {
        float v = atof(line + 5);
        mv_h = v < 0.0f ? 0.0f : v;
        oprintf("# mv_h=%.2f s\n", mv_h);
    }
}

// UDP の受信（cyw43_arch_poll の中で呼ばれる）: 送り主を PC として覚え、hello 以外は行ごとに USB と同じコマンド
static void udp_recv_cb(void* arg, struct udp_pcb* pcb, struct pbuf* p, const ip_addr_t* addr, u16_t port) {
    char b[128];
    int n = pbuf_copy_partial(p, b, sizeof(b) - 1, 0);
    pbuf_free(p);
    b[n] = '\0';
    udp_rx++;
    if (!pc_port || !ip_addr_eq(&pc_addr, addr) || pc_port != port) {
        ip_addr_copy(pc_addr, *addr);
        pc_port = port;
        oprintf("# udp pc=%s:%u\n", ipaddr_ntoa(addr), port);
        wifi_hist_print();
    }
    if (strncmp(b, "hello", 5) == 0) return;
    for (char* s = strtok(b, "\r\n"); s; s = strtok(NULL, "\r\n")) core1_command(s);
}

static void core1_output(void) {
    char line[32];
    int  len = 0;
    out_msg_t m;
    // Pico W: 無線チップの初期化（SPI・lwIP は core1 側。core0 の制御からは呼ばない）
    uint32_t t_w = time_us_32();
    int w_err = cyw43_arch_init_with_country(CYW43_COUNTRY_JAPAN);
    oprintf("# cyw43 init=%d (%lu ms)\n", w_err, (unsigned long)((time_us_32() - t_w) / 1000));
    int led_last = -1;
    // Wi-Fi: 接続は非同期（待って止まらない）。状態が変わったら # wifi を表示、失敗が 5s 続いたらつなぎ直す
    int w_st_last = 99;
    uint32_t w_t0 = 0, w_fail_t = 0, w_poll_max = 0, w_poll_t = 0;
    if (w_err == 0) {
        cyw43_arch_enable_sta_mode();
        // 省電力を切る（既定は PM2: 200ms 毎にしか受信しない → hello・コマンドの取りこぼしの候補、2026-11-11）
        int e_pm = cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);
        oprintf("# wifi pm=none err=%d\n", e_pm);
        w_t0 = time_us_32();
        int e = cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
        oprintf("# wifi connect ssid=%s err=%d\n", WIFI_SSID, e);
    }
    oprintf("# balance=%.2f (USB: bal=X to change)\n", balance);
    // core1 の処理時間（0.5s 毎に # c1 で表示）: msg=1件の処理（printf）の平均/最大, q=キューの最大件数, cmd=USB コマンド1行の最大, busy=処理していた時間の割合
    uint32_t c1_sum = 0, c1_max = 0, c1_n = 0, c1_q = 0, c1_cmd = 0, c1_busy = 0, c1_t0 = time_us_32();
    while (1) {
        // LED: core0 の cnt_main（1 秒周期）を見て、明暗が変わったときだけ書く
        int led = cnt_main >= MS_TO_N(500) ? 1 : 0;
        if (w_err == 0 && led != led_last) {
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led);
            led_last = led;
        }
        if (w_err == 0 && time_us_32() - w_poll_t >= 1000) {   // 無線の処理は 1ms に 1 回（毎周回だと busy 55%）
            uint32_t t_p = time_us_32();
            w_poll_t = t_p;
            cyw43_arch_poll();
            uint32_t dt = time_us_32() - t_p;
            c1_busy += dt;
            if (dt > w_poll_max) w_poll_max = dt;
            // 状態: 0 down / 1 join / 2 noip / 3 up / −1 fail / −2 nonet（SSID なし）/ −3 badauth（パスワード）
            int st = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
            if (st != w_st_last) {
                oprintf("# wifi status=%d ip=%s t=%lu ms\n", st, ip4addr_ntoa(netif_ip4_addr(&cyw43_state.netif[CYW43_ITF_STA])),
                       (unsigned long)((time_us_32() - w_t0) / 1000));
                w_st_last = st;
                w_fail_t = time_us_32();
                wifi_hist_add(st);
                if (st == CYW43_LINK_UP && !u_pcb) {   // 初めてつながったら UDP を開く
                    u_pcb = udp_new();
                    if (u_pcb && udp_bind(u_pcb, IP_ADDR_ANY, UDP_PORT) == ERR_OK) {
                        udp_recv(u_pcb, udp_recv_cb, NULL);
                        oprintf("# udp listen port=%d\n", UDP_PORT);
                    } else {
                        oprintf("# udp open failed\n");
                    }
                }
            }
            // つなぎ直し: 失敗（−1〜−3）が 5s、または 0 down / 1 join / 2 noip のまま 10s（2026-11-11 追加: 以前は戻らなかった）
            if ((st < 0 && time_us_32() - w_fail_t > 5000000) ||
                (st >= 0 && st != CYW43_LINK_UP && time_us_32() - w_fail_t > 10000000)) {
                if (st >= 0) cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);   // 接続の途中で止まっているので一度抜ける
                cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
                oprintf("# wifi retry st=%d\n", st);
                w_retry_n++;
                wifi_hist_add(WIFI_HIST_RETRY);
                w_st_last = 99;
                w_fail_t = time_us_32();
            }
        }
        uint32_t qlv = queue_get_level(&out_q);
        if (queue_try_remove(&out_q, &m)) {
            uint32_t t_m = time_us_32();
            if (qlv > c1_q) c1_q = qlv;
            switch (m.kind) {
            case MSG_LOG:   // t_ms, P=P_angle_ave−balance [deg], Pd [deg/s], W [deg], Wd [deg/s], enc=エンコーダの生の角度 [deg], V=電圧指令（CCW=正）[V], run,
                            // d=足した正弦波 [V], fi=その周波数 [Hz], Pdr=ジャイロの生の値（移動平均の前）[deg/s],
                            // rf,rr,lf,lr=右 FIN/RIN・左 FIN/RIN の PWM レベル（レジスタの値）,
                            // Ph,Wh,Pdh,Wdh,dh=全体 KF の推定（P は balance 基準）[deg, deg/s, V], Pa=加速度の角度−balance [deg],
                            // kc=制御に使った状態（0 = 今の処理, 1 = KF）, vi=積分型サーボ系の電圧 [V],
                            // wr,wdr=前後の移動の目標 θw [deg]（Wh と同じ原点）・θ̇w [deg/s], ms=区間 + 1（0 = 止まっている）, mc=制御に目標を使っているか（mv_use）, vf=摩擦のフィードフォワード [V], tp=傾きの目標 θp_ref [deg], vff=V_ff [V]
                oprintf("%lu,%.2f,%.1f,%.1f,%.1f,%.1f,%.3f,%lu,%.3f,%.1f,%.1f,%lu,%lu,%lu,%lu,%.2f,%.1f,%.1f,%.1f,%.3f,%.2f,%lu,%.3f,%.1f,%.1f,%lu,%lu,%.3f,%.3f,%.3f\n", (unsigned long)((m.u[0] - out_t1) / 1000),
                       m.f[0], m.f[1], m.f[2], m.f[3], m.f[4], m.f[5], (unsigned long)m.u[1], m.f[6], m.f[7], m.f[8],
                       (unsigned long)m.u[2], (unsigned long)m.u[3], (unsigned long)m.u[4], (unsigned long)m.u[5],
                       m.f[9], m.f[10], m.f[11], m.f[12], m.f[13], m.f[14], (unsigned long)m.u[6], m.f[15],
                       m.f[16], m.f[17], (unsigned long)m.u[7], (unsigned long)m.u[8], m.f[18], m.f[19], m.f[20]);
                break;
            case MSG_DBG:
                oprintf("P=%+6.1f %s %s mode=%lu V=%.2f W=%+7.1f bal=%.1f kf=%lu ovr=%lu drop=%lu\n", m.f[0], fabsf(m.f[0]) > FALL_THRESHOLD ? "FALL" : "ok",
                       m.u[0] ? "run" : "STOP", (unsigned long)m.u[1], m.f[1], m.f[2], m.f[3], (unsigned long)m.u[23], (unsigned long)m.u[2], (unsigned long)m.u[3]);
                oprintf("# tm[us] ave/max lat=%lu/%lu imu=%lu/%lu ctrl=%lu/%lu rest=%lu/%lu i2p=%lu/%lu kf=%lu/%lu\n",
                       (unsigned long)m.u[4], (unsigned long)m.u[5], (unsigned long)m.u[6], (unsigned long)m.u[7],
                       (unsigned long)m.u[8], (unsigned long)m.u[9], (unsigned long)m.u[10], (unsigned long)m.u[11],
                       (unsigned long)m.u[12], (unsigned long)m.u[13], (unsigned long)m.u[21], (unsigned long)m.u[22]);
                oprintf("# imu n=%lu err=%lu spkP=%lu spkPd=%lu sameG=%lu sameA=%lu encBad=%lu\n",
                       (unsigned long)m.u[14], (unsigned long)m.u[15], (unsigned long)m.u[16], (unsigned long)m.u[17],
                       (unsigned long)m.u[18], (unsigned long)m.u[19], (unsigned long)m.u[20]);
                {
                    uint32_t now = time_us_32();
                    int32_t rssi = 0;
                    if (w_st_last == CYW43_LINK_UP) cyw43_wifi_get_rssi(&cyw43_state, &rssi);
                    // poll=cyw43_arch_poll の最大 [us]（busy に含む）, wifi=状態, rssi [dBm]
                    // udp=送った/失敗/受けたパケット数（起動からの累計）
                    oprintf("# c1[us] msg=%lu/%lu q=%lu/%d cmd=%lu poll=%lu busy=%.1f%% wifi=%d rssi=%ld udp=%lu/%lu/%lu\n",
                           (unsigned long)(c1_n ? c1_sum / c1_n : 0), (unsigned long)c1_max, (unsigned long)c1_q, OUT_Q_LEN,
                           (unsigned long)c1_cmd, (unsigned long)w_poll_max, 100.0f * (float)c1_busy / (float)(now - c1_t0),
                           w_st_last, (long)rssi, (unsigned long)udp_tx, (unsigned long)udp_err, (unsigned long)udp_rx);
                    c1_sum = c1_max = c1_n = c1_q = c1_cmd = c1_busy = w_poll_max = 0;
                    c1_t0 = now;
                }
                break;
            case MSG_FALL:
                oprintf("# FALL: stopped (hold BUTTON_BLUE 1s to restart)\n");
                break;
            case MSG_RESTART:
                oprintf("# restarted (W reset to 0)\n");
                break;
            case MSG_INJ:
                oprintf("# inj f=%.1f Hz a=%.2f V\n", m.f[0], m.f[1]);
                break;
            case MSG_CALIB:
                oprintf("# calibration done: acc_Y_off=%.1f acc_Z_off=%.1f gyro_X_off=%.1f\n", m.f[0], m.f[1], m.f[2]);
                break;
            case MSG_WAIT:
                oprintf("# waiting BUTTON_BLUE (hold 1s)\n");
                break;
            case MSG_START:
                oprintf("# control started\n");
                break;
            case MSG_MV:
                if (m.u[0]) oprintf("# mv on a=%.2f cm T=%.2f s h=%.2f s %s\n", m.f[0], m.f[1], m.f[2], m.u[1] ? "ctrl" : "(log only)");
                else        oprintf("# mv off\n");
                break;
            }
            uint32_t dt = time_us_32() - t_m;
            c1_sum += dt; c1_n++; c1_busy += dt;
            if (dt > c1_max) c1_max = dt;
        }
        int ch;
        while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
            if (ch == '\r' || ch == '\n') {
                uint32_t t_c = time_us_32();
                line[len] = '\0';
                core1_command(line);
                len = 0;
                uint32_t dt = time_us_32() - t_c;
                c1_busy += dt;
                if (dt > c1_cmd) c1_cmd = dt;
            } else if (len < (int)sizeof(line) - 1) {
                line[len++] = (char)ch;
            }
        }
    }
}

//=========================================================
// Main
//=========================================================
void main(void) {
    static char s[100];
    bool start_control = false;
    int  count = 0;

    //-----------------------------
    // UART init
    //-----------------------------
    stdio_init_all();
    uart_init(UART_ID, BAUD_RATE);
    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART);
    uart_set_hw_flow(UART_ID, false, false);
    uart_set_format(UART_ID, 8, 1, UART_PARITY_NONE);

    // printf と USB コマンドは core1（core0 はキューに値を入れるだけ → printf が遅くても制御周期は乱れない）
    //   起動直後に始める: Wi-Fi を制御開始（ボタン）より前につなぐため
    queue_init(&out_q, sizeof(out_msg_t), OUT_Q_LEN);
    multicore_launch_core1(core1_output);
    out_msg_t mt;   // 制御開始までの表示用

    //-----------------------------
    // I2C + MPU6050
    //-----------------------------
#if !defined(i2c_default) || !defined(PICO_DEFAULT_I2C_SDA_PIN) || !defined(PICO_DEFAULT_I2C_SCL_PIN)
    #warning i2c / mpu6050_i2c example requires a board with I2C pins
#else
    i2c_init(i2c_default, 400 * 1000);
    gpio_set_function(PICO_DEFAULT_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(PICO_DEFAULT_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(PICO_DEFAULT_I2C_SDA_PIN);
    gpio_pull_up(PICO_DEFAULT_I2C_SCL_PIN);
    bi_decl(bi_2pins_with_func(PICO_DEFAULT_I2C_SDA_PIN, PICO_DEFAULT_I2C_SCL_PIN, GPIO_FUNC_I2C));
    mpu6050_reset();
#endif

    //-----------------------------
    // GPIO: LEDs and buttons
    //-----------------------------
    gpio_init(LED_RED);    gpio_set_dir(LED_RED,    GPIO_OUT);
    gpio_init(LED_BLUE);   gpio_set_dir(LED_BLUE,   GPIO_OUT);
    gpio_init(LED_YELLOW); gpio_set_dir(LED_YELLOW, GPIO_OUT);
    // LED_25: Pico W では GPIO25 が無線チップの SPI に使われるので初期化しない（LED は core1 で cyw43 経由）

    gpio_init(BUTTON_BLACK); gpio_set_dir(BUTTON_BLACK, GPIO_IN); gpio_pull_up(BUTTON_BLACK);
    gpio_init(BUTTON_BLUE);  gpio_set_dir(BUTTON_BLUE,  GPIO_IN); gpio_pull_up(BUTTON_BLUE);
    sleep_ms(1);

    //-----------------------------
    // Calibration (robot lying flat)
    //-----------------------------
    sleep_ms(1000);
    gpio_put(LED_YELLOW, 1);
    Calibration();
    mt.kind = MSG_CALIB; mt.f[0] = acc_Y_offset; mt.f[1] = acc_Z_offset; mt.f[2] = gyro_X_offset; out_push(&mt);
    //snprintf(s, sizeof(s), "%5.3f,%5.3f,%5.3f\n", acc_Y_offset, acc_Z_offset, gyro_X_offset);
    uart_puts(UART_ID, s);
    sleep_ms(100);
    gpio_put(LED_YELLOW, 0);
    sleep_ms(500);

    //-----------------------------
    // checkStanding timer (1ms)
    //-----------------------------
    add_repeating_timer_ms(-1, checkStanding, NULL, &timer_standing);
    sleep_ms(1);

    //-----------------------------
    // Wait for BUTTON_BLUE held 1 second
    //-----------------------------
    mt.kind = MSG_WAIT; out_push(&mt);
    while (!start_control) {
        if (gpio_get(BUTTON_BLUE) == 0) {
            sleep_ms(1);
            count++;
            gpio_put(LED_BLUE, 1);
            gpio_put(LED_RED,  0);
            if (count > 1000) {
                start_control = true;
                gpio_put(LED_BLUE, 0);
                gpio_put(LED_RED,  0);
            }
        } else {
            count = 0;
            gpio_put(LED_BLUE, 0);
            gpio_put(LED_RED,  1);
        }
    }
    sleep_ms(1);

    //-----------------------------
    // Encoder GPIO init
    //-----------------------------
    gpio_init(rotary_encorder_phaseA);
    gpio_init(rotary_encorder_phaseB);
    gpio_set_dir(rotary_encorder_phaseA, GPIO_IN);
    gpio_set_dir(rotary_encorder_phaseB, GPIO_IN);
    encoder_value = 0;

    // Signal PC logging start
    send_a_3times();

    //-----------------------------
    // ADC init (for future use)
    //-----------------------------
    adc_init();
    adc_gpio_init(26);
    adc_gpio_init(27);
    adc_gpio_init(28);

    //-----------------------------
    // PWM / motor init
    //-----------------------------
    motor_pwm_init();

    //-----------------------------
    // Encoder timer (ENC_PERIOD_US)
    //-----------------------------
    add_repeating_timer_us(-ENC_PERIOD_US, rotary_encoder_check, NULL, &timer_encorder);
    sleep_ms(1);

    //-----------------------------
    // Initialize moving average buffers
    //-----------------------------
    imu_init();
    encoder_init();

    //-----------------------------
    // Control timer (CTRL_PERIOD_US)
    //-----------------------------
    add_repeating_timer_us(-CTRL_PERIOD_US, Control_Pendulum, NULL, &timer_control);
    sleep_ms(1);

    control_ready = true;
    ctrl_running  = true;
    mt.kind = MSG_START; out_push(&mt);
    uart_puts(UART_ID, "Start!!\n");
    sleep_ms(1);

    //-----------------------------
    // Main loop
    //-----------------------------
    cnt_main   = 0;
    Motor_Mode = MOTOR_STOP;
    pwm_value  = 0;

    //-----------------------------
    // Processing time / CPU load measurement (計測時のみコメントを外す)
    // 計測後は while(1) で停止し、下のメインループには入らない
    //-----------------------------
    /*
    float ave_encoder = 0;
    float ave_imu = 0;
    float ave_control = 0;

    float sum_encoder = 0, sum_imu = 0, sum_control = 0;

    sleep_ms(100);
    for (int i = 0; i < 100; i++) {

        imu_update();   // I2C read + complementary filter — outside interrupt lock

        sum_encoder += (float)t_end_encoder;
        sum_imu     += (float)t_end_imu;
        sum_control += (float)t_end_control;

	    ave_encoder = sum_encoder / 100.0;
	    ave_imu     = sum_imu / 100.0;
	    ave_control = sum_control / 100.0;

        sleep_ms(10);
    }
    snprintf(s, sizeof(s), "%f,%f,%f\n", ave_encoder, ave_imu, ave_control);
    uart_puts(UART_ID, s);

    //-----------------------------
    // CPU load: stop timers one by one and compare idle-loop counts
    //-----------------------------
    uint32_t n_all     = count_idle_loop();     // encoder + control + standing
    cancel_repeating_timer(&timer_encorder);
    uint32_t n_no_enc  = count_idle_loop();     // control + standing
    cancel_repeating_timer(&timer_control);
    uint32_t n_no_ctrl = count_idle_loop();     // standing
    cancel_repeating_timer(&timer_standing);
    uint32_t n_bg      = count_idle_loop();     // no timers (USB etc. only)
    uint32_t status = save_and_disable_interrupts();
    uint32_t n_base    = count_idle_loop();     // no interrupts
    restore_interrupts(status);

    float load_enc   = 100.0f * (float)(n_no_enc  - n_all)     / (float)n_base;
    float load_ctrl  = 100.0f * (float)(n_no_ctrl - n_no_enc)  / (float)n_base;
    float load_stand = 100.0f * (float)(n_bg      - n_no_ctrl) / (float)n_base;
    float load_bg    = 100.0f * (float)(n_base    - n_bg)      / (float)n_base;
    float load_total = 100.0f * (float)(n_base    - n_all)     / (float)n_base;

    snprintf(s, sizeof(s), "n:%lu,%lu,%lu,%lu,%lu\n",
             n_all, n_no_enc, n_no_ctrl, n_bg, n_base);
    uart_puts(UART_ID, s);
    snprintf(s, sizeof(s), "load%%:enc=%.2f,ctrl=%.2f,stand=%.2f,bg=%.2f,total=%.2f\n",
             load_enc, load_ctrl, load_stand, load_bg, load_total);
    uart_puts(UART_ID, s);
    // per-call cost [us] = load * period
    snprintf(s, sizeof(s), "us/call:enc=%.2f,ctrl=%.2f,stand=%.2f\n",
             load_enc * (float)ENC_PERIOD_US / 100.0f, load_ctrl * 10000.0f / 100.0f, load_stand * 1000.0f / 100.0f);
    uart_puts(UART_ID, s);

    while (1) {
        // Main loop does not block control or encoder timers
        // It can be used for logging, debugging, or other tasks
        sleep_ms(100);
	}
    */

    int dbg = 0;
    int hold = 0;
    int logc = 0;
    const int LOG_EVERY  = MS_TO_N(10);    // ログ 10ms 毎
    const int DBG_EVERY  = MS_TO_N(500);   // 表示 0.5s 毎
    const int HOLD_TICKS = MS_TO_N(1000);  // 再開ボタン 1s 長押し
    bool was_running = true;
    float inj_f_last = 0.0f;
    bool  mv_on_last = false;
    out_t1 = time_us_32();
    // 演算時間の計測（0.5s 毎に平均/最大を # tm で表示）: lat=フラグ→拾うまで, imu, ctrl, rest=ボタン+キューに入れる, i2p=imu 開始→PWM 出力, kf=更新＋予測
    uint32_t tm_sum[5] = {0}, tm_max[5] = {0}, tm_n = 0, t_rest0 = 0;
    uint32_t imu_last[5] = {0}, enc_bad_last = 0;
    uint32_t kf_sum = 0, kf_max = 0;   // KF の演算時間（# tm の kf=）
    bool kf_active = false;
    out_msg_t m;
    while (1) {
        // 制御周期（CTRL_PERIOD_US）のタイマーのフラグを待ち、IMU を読んでから制御（IMU と制御を同期、旧: imu_update + sleep_ms(10) で非同期）
        while (!ctrl_tick) tight_loop_contents();
        uint32_t t_a = time_us_32();
        ctrl_tick = false;
        imu_update();   // I2C read + complementary filter — outside interrupt lock
        uint32_t t_b = time_us_32();
        // 全体 KF: 今の周期の観測で更新（kf_ctrl=1 なら Control_Step がこの x̂k|k で V を計算）→ 制御の後でかけた V で予測
        //   停止中は止め、制御開始・再開で観測から初期化
        if (ctrl_running) {
            float y_enc = (float)encoder_value * ENC_DEG_PER_CNT * deg2rad;
            float y_g   = P_gyro_rate * deg2rad;
            float y_ang = (P_accel_angle - balance) * deg2rad;
            if (!kf_active) {
                kf_reset((P_angle_ave - balance) * deg2rad, y_enc, y_g);
                kf_active = true;
            }
            kf_update(y_enc, y_g, y_ang);
        } else {
            kf_active = false;
        }
        uint32_t t_u = time_us_32();
        Control_Step();
        uint32_t t_c = time_us_32();
        if (kf_active) kf_predict(Motor_Mode == MOTOR_CW ? -volts : (Motor_Mode == MOTOR_CCW ? volts : 0.0f));
        uint32_t t_p = time_us_32() - t_c;
        uint32_t t_k = (t_u - t_b) + t_p;   // KF の演算時間（更新＋予測）
        kf_sum += t_k;
        if (t_k > kf_max) kf_max = t_k;
        uint32_t tm_v[5] = {t_a - ctrl_tick_us, t_b - t_a, t_c - t_u, t_rest0, t_c - t_a};   // rest は前の周期の分、i2p は KF の更新を含む
        for (int i = 0; i < 5; i++) {
            tm_sum[i] += tm_v[i];
            if (tm_v[i] > tm_max[i]) tm_max[i] = tm_v[i];
        }
        tm_n++;
        // 転倒停止中: 青ボタン1秒長押しで車輪角を0に戻して再開
        if (!ctrl_running) {
            if (was_running) { m.kind = MSG_FALL; out_push(&m); was_running = false; }
            if (gpio_get(BUTTON_BLUE) == 0) {
                gpio_put(LED_BLUE, 1);
                if (++hold >= HOLD_TICKS && fabsf(P_angle_ave - balance) <= FALL_THRESHOLD) {
                    uint32_t st = save_and_disable_interrupts();
                    encoder_value = 0;
                    encoder_init();
                    ctrl_running = true;
                    restore_interrupts(st);
                    hold = 0;
                    was_running = true;
                    m.kind = MSG_RESTART; out_push(&m);
                }
            } else {
                hold = 0;
                gpio_put(LED_BLUE, 0);
            }
        }
        // ログ（log=1 のとき、10ms 毎に間引き）: 制御が使う値を今の周期のものでキューへ（書式は core1_output）
        if (++logc >= LOG_EVERY) logc = 0;
        if (log_on && logc == 0) {
            m.kind = MSG_LOG;
            m.u[0] = time_us_32();
            m.f[0] = P_angle_ave - balance;
            m.f[1] = P_angle_dot_ave;
            m.f[2] = W_angle_ave;
            m.f[3] = W_angle_dot_ave;
            m.f[4] = (float)encoder_value * ENC_DEG_PER_CNT;
            m.f[5] = Motor_Mode == MOTOR_CW ? -volts : (Motor_Mode == MOTOR_CCW ? volts : 0.0f);
            m.u[1] = ctrl_running ? 1 : 0;
            m.f[6] = inj_v;
            m.f[7] = inj_freq;
            m.f[8] = P_angle_dot;
            m.u[2] = pwm_level_of_pin(MotorR_FIN);
            m.u[3] = pwm_level_of_pin(MotorR_RIN);
            m.u[4] = pwm_level_of_pin(MotorL_FIN);
            m.u[5] = pwm_level_of_pin(MotorL_RIN);
            m.f[9]  = kf_x[0] * rad2deg;
            m.f[10] = kf_x[1] * rad2deg;
            m.f[11] = kf_x[2] * rad2deg;
            m.f[12] = kf_x[3] * rad2deg;
            m.f[13] = kf_x[4];
            m.f[14] = P_accel_angle - balance;
            m.u[6]  = kf_ctrl;
            m.f[15] = vi;
            m.f[16] = wr * rad2deg;
            m.f[17] = wdr * rad2deg;
            m.u[7]  = (uint32_t)(mv_seg + 1);
            m.u[8]  = (uint32_t)mv_use;
            m.f[18] = mv_vf;
            m.f[19] = mv_tp * rad2deg;
            m.f[20] = mv_vff;
            out_push(&m);
        }
        // 前後の移動の開始・終了を表示
        if ((mv_seg >= 0) != mv_on_last) {
            mv_on_last = mv_seg >= 0;
            m.kind = MSG_MV;
            m.u[0] = mv_on_last ? 1 : 0;
            m.f[0] = mv_a; m.f[1] = mv_T; m.f[2] = mv_h;
            m.u[1] = (uint32_t)mv_use;
            out_push(&m);
        }
        // 正弦波の周波数が変わったら表示（掃引の切り替わり・終了）
        if (inj_freq != inj_f_last) {
            inj_f_last = inj_freq;
            m.kind = MSG_INJ;
            m.f[0] = inj_freq;
            m.f[1] = inj_amp;
            out_push(&m);
        }
        // 動作確認用の表示（0.5s毎）: 傾き(P−balance), 転倒判定, モード, 電圧, 車輪, 演算時間
        if (++dbg >= DBG_EVERY) {
            dbg = 0;
            m.kind = MSG_DBG;
            m.f[0] = P_angle_ave - balance;
            m.f[1] = volts;
            m.f[2] = W_angle_ave;
            m.f[3] = balance;
            m.u[0] = ctrl_running ? 1 : 0;
            m.u[1] = (uint32_t)Motor_Mode;
            m.u[2] = ctrl_overrun;
            m.u[3] = out_drop;
            for (int i = 0; i < 5; i++) {
                m.u[4 + 2 * i] = tm_sum[i] / tm_n;
                m.u[5 + 2 * i] = tm_max[i];
                tm_sum[i] = tm_max[i] = 0;
            }
            // imu_update の点検（この 0.5s の回数）: 読んだ回数, I2C 失敗, スパイク P/Pd, 同じ値 gyro/accel
            uint32_t ic[5] = {imu_n_err, imu_n_spk_p, imu_n_spk_pd, imu_n_same_g, imu_n_same_a};
            m.u[14] = tm_n;
            for (int i = 0; i < 5; i++) {
                m.u[15 + i] = ic[i] - imu_last[i];
                imu_last[i] = ic[i];
            }
            // エンコーダの不正遷移（A/B 同時変化 = 取りこぼし）の回数（この 0.5s）
            uint32_t eb = enc_n_bad;
            m.u[20] = eb - enc_bad_last;
            enc_bad_last = eb;
            m.u[21] = kf_sum / tm_n;
            m.u[22] = kf_max;
            m.u[23] = kf_ctrl;
            kf_sum = kf_max = 0;
            tm_n = 0;
            out_push(&m);
        }
        t_rest0 = time_us_32() - t_c - t_p;
    }
}
