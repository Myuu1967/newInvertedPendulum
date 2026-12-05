#include "config.h"
#include "imu.h"
#include "encoder.h"
#include "motor.h"
#include "kf.h"
#include "pico/multicore.h"
#include "pico/util/queue.h"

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
enum { MSG_LOG, MSG_DBG, MSG_FALL, MSG_RESTART, MSG_INJ };
typedef struct {
    uint8_t  kind;
    float    f[15];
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

// USB コマンド（1行）: bal=X → 釣り合い角 balance [deg]、log=0/1 → 10ms ログ、kg=X → K 全体の倍率、pd_ma=N → Pd の移動平均の点数
//   kf=0/1 → 制御に使う状態（0 = 今の処理、1 = 全体 KF）
//   lccw=X / lcw=X → 左モーターの電圧の倍率（CCW / CW）、inj_a=X → 正弦波の振幅 [V]、inj_f=X → 周波数を固定 [Hz]（0 で止める）、sweep=1/0 → 3〜15Hz を各4秒ずつ / 止める
static void core1_command(const char* line) {
    if (strncmp(line, "bal=", 4) == 0) {
        balance = atof(line + 4);
        printf("# balance=%.2f\n", balance);
    } else if (strncmp(line, "log=", 4) == 0) {
        log_on = atof(line + 4) > 0.5f;
        printf("# log=%d  t_ms,P,Pd,W,Wd,enc,V,run,d,fi,Pdr,rf,rr,lf,lr,Ph,Wh,Pdh,Wdh,dh,Pa,kc\n", log_on ? 1 : 0);
    } else if (strncmp(line, "kf=", 3) == 0) {
        kf_ctrl = atof(line + 3) > 0.5f ? 1 : 0;
        printf("# kf=%d\n", kf_ctrl);
    } else if (strncmp(line, "kg=", 3) == 0) {
        k_gain = atof(line + 3);
        printf("# kg=%.2f\n", k_gain);
    } else if (strncmp(line, "lccw=", 5) == 0) {
        l_ccw = atof(line + 5);
        printf("# lccw=%.3f\n", l_ccw);
    } else if (strncmp(line, "lcw=", 4) == 0) {
        l_cw = atof(line + 4);
        printf("# lcw=%.3f\n", l_cw);
    } else if (strncmp(line, "pd_ma=", 6) == 0) {   // Pd の移動平均の時間幅 [ms]（制御周期の点数に丸める）
        int n = (int)(atof(line + 6) * 1000.0f / CTRL_PERIOD_US + 0.5f);
        if (n < 1) n = 1;
        if (n > P_ANGLE_DOT_MA_SIZE) n = P_ANGLE_DOT_MA_SIZE;
        pd_ma_n = n;
        printf("# pd_ma=%d ms (%d pts)\n", pd_ma_n * CTRL_PERIOD_US / 1000, pd_ma_n);
    } else if (strncmp(line, "inj_a=", 6) == 0) {
        inj_amp = atof(line + 6);
        printf("# inj_a=%.2f V\n", inj_amp);
    } else if (strncmp(line, "inj_f=", 6) == 0) {
        float f = atof(line + 6);
        inj_req_f = f > 0.0f ? f : 0.0f;
    } else if (strncmp(line, "sweep=", 6) == 0) {
        inj_req_sw = atof(line + 6) > 0.5f ? 1 : 0;
    }
}

static void core1_output(void) {
    char line[32];
    int  len = 0;
    out_msg_t m;
    printf("# balance=%.2f (USB: bal=X to change)\n", balance);
    // core1 の処理時間（0.5s 毎に # c1 で表示）: msg=1件の処理（printf）の平均/最大, q=キューの最大件数, cmd=USB コマンド1行の最大, busy=処理していた時間の割合
    uint32_t c1_sum = 0, c1_max = 0, c1_n = 0, c1_q = 0, c1_cmd = 0, c1_busy = 0, c1_t0 = time_us_32();
    while (1) {
        uint32_t qlv = queue_get_level(&out_q);
        if (queue_try_remove(&out_q, &m)) {
            uint32_t t_m = time_us_32();
            if (qlv > c1_q) c1_q = qlv;
            switch (m.kind) {
            case MSG_LOG:   // t_ms, P=P_angle_ave−balance [deg], Pd [deg/s], W [deg], Wd [deg/s], enc=エンコーダの生の角度 [deg], V=電圧指令（CCW=正）[V], run,
                            // d=足した正弦波 [V], fi=その周波数 [Hz], Pdr=ジャイロの生の値（移動平均の前）[deg/s],
                            // rf,rr,lf,lr=右 FIN/RIN・左 FIN/RIN の PWM レベル（レジスタの値）,
                            // Ph,Wh,Pdh,Wdh,dh=全体 KF の推定（P は balance 基準）[deg, deg/s, V], Pa=加速度の角度−balance [deg],
                            // kc=制御に使った状態（0 = 今の処理, 1 = KF）
                printf("%lu,%.2f,%.1f,%.1f,%.1f,%.1f,%.3f,%lu,%.3f,%.1f,%.1f,%lu,%lu,%lu,%lu,%.2f,%.1f,%.1f,%.1f,%.3f,%.2f,%lu\n", (unsigned long)((m.u[0] - out_t1) / 1000),
                       m.f[0], m.f[1], m.f[2], m.f[3], m.f[4], m.f[5], (unsigned long)m.u[1], m.f[6], m.f[7], m.f[8],
                       (unsigned long)m.u[2], (unsigned long)m.u[3], (unsigned long)m.u[4], (unsigned long)m.u[5],
                       m.f[9], m.f[10], m.f[11], m.f[12], m.f[13], m.f[14], (unsigned long)m.u[6]);
                break;
            case MSG_DBG:
                printf("P=%+6.1f %s %s mode=%lu V=%.2f W=%+7.1f bal=%.1f kf=%lu ovr=%lu drop=%lu\n", m.f[0], fabsf(m.f[0]) > FALL_THRESHOLD ? "FALL" : "ok",
                       m.u[0] ? "run" : "STOP", (unsigned long)m.u[1], m.f[1], m.f[2], m.f[3], (unsigned long)m.u[23], (unsigned long)m.u[2], (unsigned long)m.u[3]);
                printf("# tm[us] ave/max lat=%lu/%lu imu=%lu/%lu ctrl=%lu/%lu rest=%lu/%lu i2p=%lu/%lu kf=%lu/%lu\n",
                       (unsigned long)m.u[4], (unsigned long)m.u[5], (unsigned long)m.u[6], (unsigned long)m.u[7],
                       (unsigned long)m.u[8], (unsigned long)m.u[9], (unsigned long)m.u[10], (unsigned long)m.u[11],
                       (unsigned long)m.u[12], (unsigned long)m.u[13], (unsigned long)m.u[21], (unsigned long)m.u[22]);
                printf("# imu n=%lu err=%lu spkP=%lu spkPd=%lu sameG=%lu sameA=%lu encBad=%lu\n",
                       (unsigned long)m.u[14], (unsigned long)m.u[15], (unsigned long)m.u[16], (unsigned long)m.u[17],
                       (unsigned long)m.u[18], (unsigned long)m.u[19], (unsigned long)m.u[20]);
                {
                    uint32_t now = time_us_32();
                    printf("# c1[us] msg=%lu/%lu q=%lu/%d cmd=%lu busy=%.1f%%\n",
                           (unsigned long)(c1_n ? c1_sum / c1_n : 0), (unsigned long)c1_max, (unsigned long)c1_q, OUT_Q_LEN,
                           (unsigned long)c1_cmd, 100.0f * (float)c1_busy / (float)(now - c1_t0));
                    c1_sum = c1_max = c1_n = c1_q = c1_cmd = c1_busy = 0;
                    c1_t0 = now;
                }
                break;
            case MSG_FALL:
                printf("# FALL: stopped (hold BUTTON_BLUE 1s to restart)\n");
                break;
            case MSG_RESTART:
                printf("# restarted (W reset to 0)\n");
                break;
            case MSG_INJ:
                printf("# inj f=%.1f Hz a=%.2f V\n", m.f[0], m.f[1]);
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
    gpio_init(LED_25);     gpio_set_dir(LED_25,     GPIO_OUT);

    gpio_init(BUTTON_BLACK); gpio_set_dir(BUTTON_BLACK, GPIO_IN); gpio_pull_up(BUTTON_BLACK);
    gpio_init(BUTTON_BLUE);  gpio_set_dir(BUTTON_BLUE,  GPIO_IN); gpio_pull_up(BUTTON_BLUE);
    sleep_ms(1);

    //-----------------------------
    // Calibration (robot lying flat)
    //-----------------------------
    sleep_ms(1000);
    gpio_put(LED_YELLOW, 1);
    Calibration();
    printf("# calibration done: acc_Y_off=%.1f acc_Z_off=%.1f gyro_X_off=%.1f\n", acc_Y_offset, acc_Z_offset, gyro_X_offset);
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
    printf("# waiting BUTTON_BLUE (hold 1s)\n");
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
    printf("# control started\n");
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
    out_t1 = time_us_32();
    // 演算時間の計測（0.5s 毎に平均/最大を # tm で表示）: lat=フラグ→拾うまで, imu, ctrl, rest=ボタン+キューに入れる, i2p=imu 開始→PWM 出力, kf=更新＋予測
    uint32_t tm_sum[5] = {0}, tm_max[5] = {0}, tm_n = 0, t_rest0 = 0;
    uint32_t imu_last[5] = {0}, enc_bad_last = 0;
    uint32_t kf_sum = 0, kf_max = 0;   // KF の演算時間（# tm の kf=）
    bool kf_active = false;
    // printf と USB コマンドは core1（core0 はキューに値を入れるだけ → printf が遅くても制御周期は乱れない）
    queue_init(&out_q, sizeof(out_msg_t), OUT_Q_LEN);
    multicore_launch_core1(core1_output);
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
