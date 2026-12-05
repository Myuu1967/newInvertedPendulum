#include "config.h"
#include "kf.h"
#include "kf_gain.h"   // python pend_kf.py --export で生成

float kf_x[5];
static float xp[5];      // 予測 x̂k|k-1
static float nz1, nz2;   // ジャイロのノッチ（直接形 II 転置）の状態

void kf_reset(float th_p, float th_w, float gyro) {
    xp[0] = th_p; xp[1] = th_w; xp[2] = gyro; xp[3] = 0.0f; xp[4] = 0.0f;
    for (int i = 0; i < 5; i++) kf_x[i] = xp[i];
    // ノッチは入力 gyro が続いていた状態から始める（DC 利得 1）
    nz2 = (KF_NB[2] - KF_NA[2]) * gyro;
    nz1 = (KF_NB[1] - KF_NA[1]) * gyro + nz2;
}

void kf_update(float enc, float gyro, float ang) {
    float g = KF_NB[0] * gyro + nz1;
    nz1 = KF_NB[1] * gyro - KF_NA[1] * g + nz2;
    nz2 = KF_NB[2] * gyro - KF_NA[2] * g;

    float nu0 = enc - xp[1];
    float nu1 = g   - xp[2];
    float nu2 = ang - xp[0];
    for (int i = 0; i < 5; i++)
        kf_x[i] = xp[i] + KF_L[i][0] * nu0 + KF_L[i][1] * nu1 + KF_L[i][2] * nu2;
}

void kf_predict(float v) {
    for (int i = 0; i < 5; i++) {
        float s = KF_BD[i] * v;
        for (int j = 0; j < 5; j++) s += KF_AD[i][j] * kf_x[j];
        xp[i] = s;
    }
}
