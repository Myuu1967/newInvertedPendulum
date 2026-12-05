// pend_ident.c
// 振子の機械系パラメータ同定: 吊り下げ振動試験のデータ収録
//
// 機体を逆さに吊り、車輪を固定して本体を車軸まわりに振らせる。
// 車輪固定なのでエンコーダ（車輪軸 − 本体の相対角）がそのまま振れ角になる。ジャイロ gx と両方を記録
//
// 2ms毎に MPU6050 生値（0x3D から8バイト: ay, az, (temp), gx）とエンコーダカウントを出力
// 出力: t_us,ay,az,gx,cnt,mode   mode: 0=空転(FIN=RIN=0) / 1=短絡ブレーキ(FIN=RIN=MAX)  ※左右モーター共通
//
// シリアルコマンド (USB CDC, COM9):
//   c\n → 空転（コースト、初期状態）
//   b\n → 短絡ブレーキ（逆起電力による制動が加わる）
//   r\n → エンコーダカウントを0に戻す

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"

#define MPU6050_ADDR  0x68
#define LOOP_US       2000

#define MotorR_FIN    12
#define MotorR_RIN    13
#define MotorL_FIN    14
#define MotorL_RIN    15
#define LED_ONBOARD   25
#define ENC_A         16
#define ENC_B         17
#define PWM_MAX       1023
#define ENC_PERIOD_US 50

// ---- エンコーダ（vel_ctrl と同じ） ----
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

// ---- モーター: 左右とも空転 or 短絡ブレーキ ----
static void motor_pin_init(uint pin) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    uint s = pwm_gpio_to_slice_num(pin);
    pwm_set_wrap(s, PWM_MAX);
    pwm_set_gpio_level(pin, 0);
    pwm_set_enabled(s, true);
}

static void motor_mode(int brake) {
    uint16_t lv = brake ? PWM_MAX : 0;
    pwm_set_gpio_level(MotorR_FIN, lv);
    pwm_set_gpio_level(MotorR_RIN, lv);
    pwm_set_gpio_level(MotorL_FIN, lv);
    pwm_set_gpio_level(MotorL_RIN, lv);
}

// ---- IMU（Pend_2026 と同じ設定・読み出し） ----
static void mpu6050_init(void) {
    uint8_t buf[2];
    buf[0] = 0x6B; buf[1] = 0x00;   // wake up
    i2c_write_blocking(i2c_default, MPU6050_ADDR, buf, 2, false);
    buf[0] = 0x1B; buf[1] = 0x08;   // gyro ±500 deg/s
    i2c_write_blocking(i2c_default, MPU6050_ADDR, buf, 2, false);
    buf[0] = 0x1C; buf[1] = 0x00;   // accel ±2G
    i2c_write_blocking(i2c_default, MPU6050_ADDR, buf, 2, false);
    buf[0] = 0x1A; buf[1] = 0x00;   // LPF off
    i2c_write_blocking(i2c_default, MPU6050_ADDR, buf, 2, false);
}

static void imu_read(int16_t *ay, int16_t *az, int16_t *gx) {
    uint8_t buf[8];
    uint8_t val = 0x3D;
    i2c_write_blocking(i2c_default, MPU6050_ADDR, &val, 1, true);
    i2c_read_blocking(i2c_default, MPU6050_ADDR, buf, 8, false);
    *ay = (int16_t)((buf[0] << 8) | buf[1]);
    *az = (int16_t)((buf[2] << 8) | buf[3]);
    *gx = (int16_t)((buf[6] << 8) | buf[7]);
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);   // USB CDC 接続待ち

    gpio_init(LED_ONBOARD); gpio_set_dir(LED_ONBOARD, GPIO_OUT);
    gpio_init(ENC_A); gpio_set_dir(ENC_A, GPIO_IN);
    gpio_init(ENC_B); gpio_set_dir(ENC_B, GPIO_IN);
    add_repeating_timer_us(-ENC_PERIOD_US, encoder_cb, NULL, &timer_enc);

    motor_pin_init(MotorR_FIN);
    motor_pin_init(MotorR_RIN);
    motor_pin_init(MotorL_FIN);
    motor_pin_init(MotorL_RIN);
    int mode = 0;
    motor_mode(mode);

    i2c_init(i2c_default, 400 * 1000);
    gpio_set_function(PICO_DEFAULT_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(PICO_DEFAULT_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(PICO_DEFAULT_I2C_SDA_PIN);
    gpio_pull_up(PICO_DEFAULT_I2C_SCL_PIN);
    mpu6050_init();
    sleep_ms(100);

    printf("# pend_ident  loop %dus, enc %dus, gyro +-500dps, LPF off\n", LOOP_US, ENC_PERIOD_US);
    printf("# Commands: c=coast  b=brake  r=reset encoder\n");
    printf("#MODE coast\n");
    printf("# t_us,ay,az,gx,cnt,mode\n");

    uint32_t t0   = time_us_32();
    uint32_t next = t0;
    uint32_t led_next = 0;

    while (1) {
        int ch = getchar_timeout_us(0);
        if (ch == 'c' || ch == 'b') {
            mode = (ch == 'b');
            motor_mode(mode);
            printf("#MODE %s\n", mode ? "brake" : "coast");
        } else if (ch == 'r') {
            encoder_value = 0;
            printf("#RESET\n");
        }

        int16_t ay, az, gx;
        imu_read(&ay, &az, &gx);
        int cnt = encoder_value;
        uint32_t t_us = time_us_32() - t0;
        printf("%u,%d,%d,%d,%d,%d\n", (unsigned)t_us, ay, az, gx, cnt, mode);

        if ((int32_t)(t_us - led_next) >= 0) {
            gpio_xor_mask(1u << LED_ONBOARD);
            led_next = t_us + 500000;
        }

        next += LOOP_US;
        while ((int32_t)(next - time_us_32()) > 0) tight_loop_contents();
    }
}
