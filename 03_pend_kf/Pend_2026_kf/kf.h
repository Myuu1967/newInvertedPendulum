#pragma once

// 全体の定常カルマンフィルタ。kf_ctrl=1（USB の kf=1）のとき制御に使う、0 のときは並行計算・ログ用
// 状態 kf_x = x̂k|k: [0] θp [rad]（balance 基準）, [1] θw [rad], [2] θ̇p, [3] θ̇w [rad/s], [4] d [V]（入力外乱）
// 毎周期: kf_update（観測で更新）→ Control_Step（kf_ctrl=1 なら kf_x で V）→ kf_predict（かけた V で予測）
extern float kf_x[5];

void kf_reset(float th_p, float th_w, float gyro);           // 観測から初期化（制御開始・再開時）
void kf_update(float enc, float gyro, float ang);           // 観測 [rad, rad/s]（ang は balance 基準）で更新 → kf_x
void kf_predict(float v);                                   // 今の周期にかけた V で次の周期を予測
