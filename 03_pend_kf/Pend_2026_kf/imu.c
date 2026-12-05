#include "imu.h"

// Calibration offsets
float acc_Y_offset = 0.0f;
float acc_Z_offset = 0.0f;
float gyro_X_offset = 0.0f;

// Raw sensor data
int16_t acceleration[3], gyro[3];

// Internal state
static int    addr       = 0x68;
static int    sample_num = 1000;
static int    cnt_P_angle     = 0;
static int    cnt_P_angle_dot = 0;
static float  P_angle_sum     = 0.0f;
static float  P_angle_dot_sum = 0.0f;
static float  P_angle_data[P_ANGLE_MA_SIZE];
static float  P_angle_dot_data[P_ANGLE_DOT_MA_SIZE];

// Complementary filter state
static float    comp_angle      = 0.0f;
static uint32_t last_imu_us     = 0;
static bool     comp_initialized = false;

static uint32_t t_start_imu = 0;
uint32_t t_end_imu;

// imu_update の点検用の回数（起動からの累計、main が 0.5s 毎の差を表示）: I2C 失敗, スパイクの置き換え P/Pd, 生の値が前回と同じ gyro/accel
volatile uint32_t imu_n_err = 0, imu_n_spk_p = 0, imu_n_spk_pd = 0, imu_n_same_g = 0, imu_n_same_a = 0;
static int16_t last_g = 0, last_ay = 0, last_az = 0;

// Exported processed values
float P_angle, P_angle_dot, P_angle_ave, P_angle_dot_ave;
float P_accel_angle, P_gyro_rate;   // 加速度の角度・ジャイロ（フィルタ・スパイク置き換えの前）[deg, deg/s]。KF の観測

// P_angle_dot の移動平均の点数（1〜P_ANGLE_DOT_MA_SIZE、imu_update のみ）。Pend_2026 は USB の pd_ma=X [ms] で変更可
int pd_ma_n = P_ANGLE_DOT_MA_SIZE;

//=========================================================
// MPU6050 initialization
//=========================================================
#ifdef i2c_default
void mpu6050_reset(void) {
    uint8_t buf[] = { 0x6B, 0x00 };
    i2c_write_blocking(i2c_default, addr, buf, 2, false);

    buf[0] = 0x1B; buf[1] = 0x08;   // gyro ±500 deg/s
    i2c_write_blocking(i2c_default, addr, buf, 2, false);

    buf[0] = 0x1C; buf[1] = 0x00;   // accel ±2G
    i2c_write_blocking(i2c_default, addr, buf, 2, false);

    buf[0] = 0x1A; buf[1] = 0x00;   // LPF off
    i2c_write_blocking(i2c_default, addr, buf, 2, false);
}

//=========================================================
// Pendulum angle from accelerometer only [degree]
// (used in Calibration — do not use in control loop)
//=========================================================
float get_P_angle(void) {
    uint8_t buffer[6];

    uint8_t val = 0x3B;
    i2c_write_blocking(i2c_default, addr, &val, 1, true);
    i2c_read_blocking(i2c_default, addr, buffer, 6, false);

    acceleration[0] = (buffer[0] << 8) | buffer[1];
    acceleration[1] = (buffer[2] << 8) | buffer[3];
    acceleration[2] = (buffer[4] << 8) | buffer[5];

    float x = (float)acceleration[1] - acc_Y_offset;
    float y = (float)acceleration[2] - acc_Z_offset;

    P_angle = -atan2f(y, x) * 180.0f / PI;   // CCW=正

    if ((P_angle > P_ANGLE_LIMIT) || (P_angle < -P_ANGLE_LIMIT))
        P_angle = P_angle_ave;

    P_angle_sum -= P_angle_data[cnt_P_angle];
    P_angle_data[cnt_P_angle] = P_angle;
    P_angle_sum += P_angle_data[cnt_P_angle];
    cnt_P_angle = (cnt_P_angle + 1) % P_ANGLE_MA_SIZE;
    P_angle_ave = P_angle_sum / P_ANGLE_MA_SIZE;

    return P_angle;
}

//=========================================================
// Pendulum angular velocity from gyro only [degree/s]
// (used in Calibration — do not use in control loop)
//=========================================================
float get_P_angle_dot(void) {
    uint8_t buffer[2];

    uint8_t val = 0x43;
    i2c_write_blocking(i2c_default, addr, &val, 1, true);
    i2c_read_blocking(i2c_default, addr, buffer, 2, false);

    gyro[0] = (buffer[0] << 8) | buffer[1];

    // CCW=正; ±500 deg/s range set in mpu6050_reset()
    P_angle_dot = (gyro[0] - gyro_X_offset) * (500.0f) / 32767.0f;

    if ((P_angle_dot > P_ANGLE_LIMIT) || (P_angle_dot < -P_ANGLE_LIMIT))
        P_angle_dot = P_angle_dot_ave;

    P_angle_dot_sum -= P_angle_dot_data[cnt_P_angle_dot];
    P_angle_dot_data[cnt_P_angle_dot] = P_angle_dot;
    P_angle_dot_sum += P_angle_dot_data[cnt_P_angle_dot];
    cnt_P_angle_dot = (cnt_P_angle_dot + 1) % P_ANGLE_DOT_MA_SIZE;
    P_angle_dot_ave = P_angle_dot_sum / P_ANGLE_DOT_MA_SIZE;

    return P_angle_dot;
}

//=========================================================
// Complementary filter update — call this in the control loop
//
// angle  = COMP_ALPHA * (angle + gyro*dt) + (1-COMP_ALPHA) * accel_angle
//
// dt is computed automatically from time_us_32().
// Both checkStanding (1ms) and Control_Pendulum (10ms) can call this;
// the filter adapts to the actual elapsed time.
//=========================================================
void imu_update(void) {

	t_start_imu = time_us_32();

    // --- compute dt ---
    uint32_t now = time_us_32();
    float dt = (last_imu_us == 0) ? 0.001f
                                  : (float)(now - last_imu_us) * 1.0e-6f;
    last_imu_us = now;

    // --- burst read 8 bytes from 0x3D: ACCEL_Y, ACCEL_Z, TEMP(unused), GYRO_X ---
    uint8_t buf[8];
    uint8_t val = 0x3D;
    int rw = i2c_write_blocking(i2c_default, addr, &val, 1, true);
    int rr = i2c_read_blocking(i2c_default, addr, buf, 8, false);
    if (rw != 1 || rr != 8) imu_n_err++;   // 数えるだけ（値の扱いは従来どおり）

    acceleration[1] = (buf[0] << 8) | buf[1];
    acceleration[2] = (buf[2] << 8) | buf[3];
    gyro[0]         = (buf[6] << 8) | buf[7];
    if (gyro[0] == last_g) imu_n_same_g++;
    if (acceleration[1] == last_ay && acceleration[2] == last_az) imu_n_same_a++;
    last_g = gyro[0]; last_ay = acceleration[1]; last_az = acceleration[2];

    float x = (float)acceleration[1] - acc_Y_offset;
    float y = (float)acceleration[2] - acc_Z_offset;
    float accel_angle = -atan2f(y, x) * 180.0f / PI;   // CCW=正

    float gyro_rate = (gyro[0] - gyro_X_offset) * (500.0f) / 32767.0f;   // CCW=正
    P_accel_angle = accel_angle;
    P_gyro_rate   = gyro_rate;

    // --- complementary filter ---
    if (!comp_initialized) {
        // first call: seed from accelerometer to avoid initial transient
        // MA も現在値から始める（キャリブ中の寝かせ角 −90° のままだとスパイク判定で張り付く）
        comp_angle      = accel_angle;
        P_angle_ave     = accel_angle;
        P_angle_dot_ave = gyro_rate;
        comp_initialized = true;
    } else {
#ifdef COMP_TAU
        // 時定数指定（test_codes で読み取り周期を変えるとき）: α = τ/(τ+dt)、10ms なら τ=0.49s で 0.98
        float alpha = COMP_TAU / (COMP_TAU + dt);
#else
        float alpha = COMP_ALPHA;
#endif
        comp_angle = alpha * (comp_angle + gyro_rate * dt)
                   + (1.0f - alpha) * accel_angle;
    }

    P_angle     = comp_angle;
    P_angle_dot = gyro_rate;

    // --- moving average: P_angle ---
    if (fabsf(P_angle - P_angle_ave) > P_ANGLE_SPIKE) {
        P_angle = P_angle_ave;
        imu_n_spk_p++;
    }
    P_angle_sum -= P_angle_data[cnt_P_angle];
    P_angle_data[cnt_P_angle] = P_angle;
    P_angle_sum += P_angle_data[cnt_P_angle];
    cnt_P_angle = (cnt_P_angle + 1) % P_ANGLE_MA_SIZE;
    if (cnt_P_angle == 0) {   // 一周ごとに合計を計算し直す（float の誤差が積み上がらないように）
        P_angle_sum = 0.0f;
        for (int i = 0; i < P_ANGLE_MA_SIZE; i++) P_angle_sum += P_angle_data[i];
    }
    P_angle_ave = P_angle_sum / P_ANGLE_MA_SIZE;

    // --- moving average: P_angle_dot ---
    if (fabsf(P_angle_dot - P_angle_dot_ave) > P_ANGLE_DOT_SPIKE) {
        P_angle_dot = P_angle_dot_ave;
        imu_n_spk_pd++;
    }
    P_angle_dot_sum -= P_angle_dot_data[cnt_P_angle_dot];
    P_angle_dot_data[cnt_P_angle_dot] = P_angle_dot;
    P_angle_dot_sum += P_angle_dot_data[cnt_P_angle_dot];
    cnt_P_angle_dot = (cnt_P_angle_dot + 1) % P_ANGLE_DOT_MA_SIZE;
    if (cnt_P_angle_dot == 0) {
        P_angle_dot_sum = 0.0f;
        for (int i = 0; i < P_ANGLE_DOT_MA_SIZE; i++) P_angle_dot_sum += P_angle_dot_data[i];
    }
    if (pd_ma_n >= P_ANGLE_DOT_MA_SIZE) {
        P_angle_dot_ave = P_angle_dot_sum / P_ANGLE_DOT_MA_SIZE;
    } else {   // 新しい方から pd_ma_n 点の平均（窓を短くして遅れを減らす）
        int n = pd_ma_n < 1 ? 1 : pd_ma_n;
        float s = 0.0f;
        for (int i = 1; i <= n; i++)
            s += P_angle_dot_data[(cnt_P_angle_dot - i + P_ANGLE_DOT_MA_SIZE) % P_ANGLE_DOT_MA_SIZE];
        P_angle_dot_ave = s / n;
    }

	t_end_imu = time_us_32() - t_start_imu;

}
#endif  // i2c_default

//=========================================================
// Offset calibration (robot must be lying flat)
//=========================================================
void Calibration(void) {
    float acc_Y_sum  = 0.0f;
    float acc_Z_sum  = 0.0f;
    float gyro_X_sum = 0.0f;

    // Lying flat: Y=0G, Z=1G
    float P_angle_0 = 90.0f;
    float ONE_G_sin = ONE_G * sinf(P_angle_0 * PI / 180.0f);
    float ONE_G_cos = ONE_G * cosf(P_angle_0 * PI / 180.0f);

    for (int i = 0; i < sample_num; i++) {
        get_P_angle();
        get_P_angle_dot();
        acc_Y_sum  += acceleration[1] - ONE_G_cos;
        acc_Z_sum  += acceleration[2] - ONE_G_sin;
        gyro_X_sum += gyro[0];
        sleep_ms(1);
    }

    acc_Y_offset  = acc_Y_sum  / sample_num;
    acc_Z_offset  = acc_Z_sum  / sample_num;
    gyro_X_offset = gyro_X_sum / sample_num;
}

//=========================================================
// Initialize moving average buffers from current reading
//=========================================================
void imu_init(void) {
    // imu_update() seeds comp_angle from accel on first call
    imu_update();

    float init_angle = P_angle;
    for (int i = 0; i < P_ANGLE_MA_SIZE; i++) P_angle_data[i] = init_angle;
    P_angle_sum = init_angle * P_ANGLE_MA_SIZE;
    cnt_P_angle = 0;
    P_angle_ave = init_angle;

    float init_dot = P_angle_dot;
    for (int i = 0; i < P_ANGLE_DOT_MA_SIZE; i++) P_angle_dot_data[i] = init_dot;
    P_angle_dot_sum = init_dot * P_ANGLE_DOT_MA_SIZE;
    cnt_P_angle_dot = 0;
    P_angle_dot_ave = init_dot;
}
