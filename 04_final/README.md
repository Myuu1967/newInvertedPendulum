# ④ 倒立振子を最後まで

最終の機体（電池ボックスを 110mm 上へ移した機体）のプログラムです。Pico W で、ログとコマンドは USB か Wi-Fi（UDP）でやり取りします。

- Wi-Fi を使うときは `wifi_secret.h.example` を `wifi_secret.h` にコピーして SSID・パスワードを書く
- PC 側: `python pend.py`（USB、ポートは自動検出）/ `python pend.py udp`（Wi-Fi、UDP 5005）
- 設定: `pend_config.txt`（起動時に送信、実行中も変更できる）

制御: LQR ＋ 車輪の角度の積分（積分型サーボ系）、状態全体の定常カルマンフィルタ、1ms 周期。core1 で表示・USB/UDP の入出力。

主なスクリプト:

| ファイル | 内容 |
|---|---|
| s1_servo.py / s1b_servo_sim.py | 積分型サーボ系の設計とシミュレーション |
| fric_sim.py | 静止摩擦を含むシミュレーション |
| stab_kf.py / c1_check.py / c2_design.py / c2b_design.py / c3_sim.py | ゲインのばらつきに対する安定性の確認、LQR の再設計の検討 |
| c_ff_sim.py | 前後の移動での傾きのフィードフォワードの検討（実機では未確認） |
| pend_kf.py | カルマンフィルタの設計（kf_gain.h を出力） |

計測ログは含めていません。
