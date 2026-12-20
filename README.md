# newInvertedPendulum

2 輪の倒立振子ロボット（Raspberry Pi Pico / Pico W）のプログラムです。[ブログ記事](https://tanuki-bayashin.hatenablog.com/) 4 回の単元ごとにディレクトリを分けています。

| ディレクトリ | 記事 | 内容 |
|---|---|---|
| [01_vel_ctrl](01_vel_ctrl) | [① 車輪の速度制御](https://tanuki-bayashin.hatenablog.com/entry/2026/12/05/215246) | 車輪 1 つの速度の PI 制御、モーターの同定、オブザーバ・カルマンフィルタによる速度の推定 |
| [02_gimbal](02_gimbal) | [② 車輪の位置制御](https://tanuki-bayashin.hatenablog.com/entry/2026/12/09/192612) | 機体を手で傾けても車輪が向きを保つ位置制御（積分型サーボ、摩擦の補償） |
| [03_pend_kf](03_pend_kf) | [③ 倒立振子とカルマンフィルタ](https://tanuki-bayashin.hatenablog.com/entry/2026/12/16/115723) | 倒立の制御（LQR）と、状態全体のカルマンフィルタ |
| [04_final](04_final) | [④ PicoWと積分動作](https://tanuki-bayashin.hatenablog.com/entry/2026/12/21/072144) | 最終の機体（Pico W・無線、積分型サーボ系、電池を上へ移した機体の設計値） |

## 構成

- マイコン: Raspberry Pi Pico（④ は Pico W）
- モータードライバ: BD6212HFP
- モーター・ギヤ: タミヤ ハイパワーギヤーボックス HE（ギヤ比 64.8）
- エンコーダ: 岩通 EC202A100A（1 回転 400 カウント、車輪の軸に直結）
- 傾きセンサ: MPU6050
- 電池: 18650 × 2 直列

## ビルド

各ディレクトリの `CMakeLists.txt` が最上位です。pico-sdk（2.2.0 で使用）の場所を環境変数 `PICO_SDK_PATH` に指定してビルドします。

```
cd 01_vel_ctrl
mkdir build && cd build
cmake ..
make -j4
```

PC 側のツールは Python 3（numpy・scipy・matplotlib・pyserial）です。

## 注意

- 計測ログ（data/）はおおむね含めていません。ログを読む解析スクリプトは、そのままでは動かないものがあります。
- 各ディレクトリのコードは、記事の時点のものです。開発中の試行（設定の切り替え・並行計算など）がそのまま残っています。
