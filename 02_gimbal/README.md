# ② 車輪の位置制御（gimbal）

機体を手で持って傾けても、車輪が空間で向きを保つように車輪の角度を制御します（車輪の角度 = −傾き）。

| ディレクトリ | 内容 |
|---|---|
| gimbal | 本体。PC 側は `python gimbal.py COMx`、設定は `gimbal_config.txt` |
| Pend_2026 | gimbal が使う倒立のプログラムのセンサ部分（imu.c・encoder.c・config.h）。gimbal を最後に変更した時点（2026-10-18）の版 |
| vel_ctrl | gimbal_design.py が使う①のカルマンフィルタの設計（kf3_design.py） |

スクリプト（gimbal/）:

| ファイル | 内容 |
|---|---|
| gimbal_design.py | 状態フィードバック・積分型サーボのゲインとシミュレーション |
| gimbal_eval.py | 試験の目標（`prof=1〜5`）ごとの誤差の評価、シミュレーションとの比較 |
| gimbal_hold.py | 0° 保持のハンチングの検討 |

主な設定: `ctrl`（0 PD / 1 状態フィードバック）、`kI`（積分）、`fr_ccw` / `fr_cw` / `fl_ccw` / `fl_cw`（左右・向き別の摩擦の補償）、`prof`（試験の目標）。
