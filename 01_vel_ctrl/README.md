# ① 車輪の速度制御

車輪を浮かせた空転の状態で、右モーター 1 つの速度を制御します（左はブレーキ）。

| ディレクトリ | 内容 |
|---|---|
| encoder_check | エンコーダのカウント・回転の向きの確認（`encoder_check.py`）、差分の速度の確認（`vel_check.py`） |
| enc_miss | エンコーダの読み取り周期（10〜200us）ごとの取りこぼしの計数 |
| step_resp | モーターのステップ応答（端子電圧を ADC で測定）。`step_resp_analyze.py` で τ・K を計算 |
| wheel_ident | 低速域（0〜15rad/s）の段差応答による同定。data/ に記事で使った測定 1 本 |
| vel_ctrl | 速度の PI 制御（本体）。PC 側は `python vel_ctrl.py COMx`、設定は `vel_ctrl_config.txt` |

vel_ctrl の主な設定（`vel_ctrl_config.txt`、実行中も USB シリアルで変更できる）:

- `kp` / `ki`: PI のゲイン
- `off_ccw` / `off_cw`: 摩擦の補償（PWM のオフセット）
- `fb`: 制御に使う速度（0 差分 / 1 2 状態の推定 / 2 3 状態のカルマンフィルタ）
- `sf_v` / `sf_n`: 静止摩擦の補償、`aw`: ワインドアップ対策
- `profile`: 目標の波形（1 矩形波 / 2 三角波 / 3 繰り返し）

設計スクリプト（vel_ctrl/）:

| ファイル | 内容 |
|---|---|
| observer_design.py | 2 状態オブザーバのゲイン（摩擦の補償つき） |
| pi_design.py | 推定速度で制御するときの PI のゲインのシミュレーション |
| sf_design.py | 静止摩擦の補償のシミュレーション |
| aw_design.py | ワインドアップ対策のシミュレーション |
| kf_design.py / kf3_design.py | 定常カルマンフィルタ（2 状態 / 外乱を含む 3 状態）のゲイン。wheel_ident の測定を使う |
