# ③ 倒立振子とカルマンフィルタ

| ファイル・ディレクトリ | 内容 |
|---|---|
| pend_ident | 慣性モーメントの同定（振動の記録） |
| stateEquation.py / linearAnalysis.py | 状態方程式と LQR の設計 |
| Pend_2026_kf | 倒立の本体（Pico）。LQR と状態全体の定常カルマンフィルタ。PC 側は `python pend.py COMx`、設定は `pend_config.txt` |

Pend_2026_kf のスクリプト:

| ファイル | 内容 |
|---|---|
| pend_kf.py | 定常カルマンフィルタの設計（状態 [傾き, 車輪角, 傾きの角速度, 車輪の角速度, 外乱]）。`--export` で kf_gain.h を出力 |
| kf_tune.py / kf_compare.py / kf_plot.py | ログを使ったカルマンフィルタの調整・比較 |
| pend_sim.py | 共振を含むモデルでの閉ループのシミュレーション |
| osc_analyze.py / sweep_analyze.py | 振動の解析、正弦波の掃引による周波数応答 |
| check_log.py | ログからの制御則・周期の点検 |

主な設定（USB シリアルのコマンド）: `kf=0/1`（移動平均 / カルマンフィルタの推定で制御、初期値 1）、`kg`（LQR のゲインの倍率）、`bal`（釣り合い角）。

計測ログは含めていません。pend_kf.py などログを読むスクリプトは、そのままでは動きません。
