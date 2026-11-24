# a3941_testboard

A3941 テストボード（[回路図](../../HW/A3941_TestBoard.pdf)）の STM32G0B1CBT6 用 STM32CubeMX プロジェクト．モータを回して確かめるだけのファーム．ROS 2 の cmd_vel で動かすファームは [a3941_cmdvel](../a3941_cmdvel)．
ピン割り当てはネットリスト [HW/A3941_TestBoard](../../HW/A3941_TestBoard) に合わせた．

## ビルドと書き込み

STM32CubeIDE 付属の arm-none-eabi-gcc，make，STM32_Programmer_CLI を使う．書き込みは ST-LINK の SWD．

リポジトリ直下の `make test`，`make flash-test` で，このフォルダの `make`，`make flash` を呼ぶ．

## 設定

| 機能 | ピン | 周辺 | 設定 |
| --- | --- | --- | --- |
| クロック | なし | HSI16 + PLL | SYSCLK 64 MHz |
| PWML_1〜4 | PB14, PB15, PB8, PB9 | TIM15 CH1/CH2，TIM16 CH1，TIM17 CH1 | 20 kHz，起動時デューティ 0 |
| PHASE_1〜4 | PA10, PA11, PA12, PB2 | GPIO 出力 | 初期 Low |
| RESET_1〜4 | PC13, PC14, PC15, PF1 | GPIO 出力 | 初期 Low．起動後 High |
| ENC_1〜4 | PA5/PB3, PA6/PA7, PB6/PB7, PA8/PA9 | TIM2, TIM3, TIM4, TIM1 | エンコーダ TI12 |
| VIOUT_1〜4 | PA0, PA1, PA3, PA4 | ADC1 IN0, IN1, IN3, IN4 | 単一変換．VREFINT，温度センサと合わせて 1チャネルずつ順に変換．サンプリング 160.5 サイクル（5.0 µs） |
| SERVO_PWM | PF0 | TIM14 CH1 | 50 Hz，1 µs 刻み，初期 1500 µs |
| CAN | PB0, PB1 | FDCAN2 | 500 kbit/s |
| UART | PA2, PA15 | USART2 | 115200 bit/s |
| LED_1, LED_2 | PD0, PD1 | GPIO 出力 | 500 ms で交互に点滅 |
| IO_1, IO_2 | PD2, PD3 | GPIO 入力 | なし |

## 動作

本体は [App/Src/selftest.c](App/Src/selftest.c)．駆動は 2通りで，起動時はサイン．

サイン: 全モータを同時に，振幅 50 %，周期 8 s のサインで回す．正の半周期を正転，負の半周期を逆転として測る．

ステップ: 全モータを同時に，次の 4段で回す．1周 10 s．停止の VIOUT はこちらでだけ測る．

| 段 | デューティ | 長さ | 測る区間 |
| --- | --- | --- | --- |
| 正転 | +50 % | 3 s | 後半 1.5 s |
| 停止 | 0 %（ブレーキ） | 2 s | 後半 1 s |
| 逆転 | −50 % | 3 s | 後半 1.5 s |
| 停止 | 0 %（ブレーキ） | 2 s | 後半 1 s |

駆動を切り替えると，結果を消して最初から始める．

- デューティは 20 ms ごとに 1 % ずつ変える．起動電流で VDS の短絡検出が掛からないようにするため
- 1 s ごとに RESET_1〜4 を 0.5〜1.5 µs Low にし，A3941 のラッチした故障を解除する．tRES（0.1〜3.5 µs，データシート p.5）より短いので V5 は止まらない
- 同時に次も動かす

| 対象 | 動作 |
| --- | --- |
| ADC | VIOUT_1〜4，VREFINT から求めた VDDA，MCU 温度 |
| CAN（MCP2562） | ID 0x100，4 byte を 100 ms ごとに 1回送る．再送なし．受信は数えるだけ |
| UART（USART2） | 1 s ごとに経過時間・デューティ・エンコーダを 1行送る．受信したバイトを数え，送ったバイトと一致すれば折り返しとして数える |
| SERVO_PWM | 1000〜2000 µs を 4 s で往復 |
| IO_1, IO_2 | レベルと変化の回数 |
| LED_1, LED_2 | 500 ms で交互に点滅 |

結果は RAM の `selftest_status`（[selftest.h](App/Inc/selftest.h)）に入る．

## ST-LINK 越しの確認

リポジトリ直下で実行する．ST-LINK を HOTPLUG でつなぐので，動作は止まらない．

| コマンド | 動作 |
| --- | --- |
| `make monitor` | `selftest_status` を 1 s ごとに読み，判定を表示 |
| `make sine` | サインに切り替える |
| `make step` | ステップに切り替える |
| `make stop` | 手動に切り替え，全モータ 0 % |
| `make duty DUTY=-40` | 手動に切り替え，全モータを −40 % にする |
| `make duty M=2 DUTY=-40` | 手動に切り替え，M2 だけを −40 % にする．他は 0 % |

| 表示 | 判定 |
| --- | --- |
| モータ | 正転と逆転でエンコーダが 10カウント以上，逆の向きに動けば OK |
| VIOUT | ステップで，正転・逆転の平均が停止より 10 mV 以上高ければ「上昇」 |
| VDDA | 3200〜3400 mV なら OK（TLV70233） |
| CAN | ACK が返れば OK．相手が居なければ LEC が ACK エラーになり，MCP2562 からバスまでは通っている．ビットエラーなら TXD から RXD へ折り返していない |
| UART | PC から送るか，TX と RX を短絡すると受信が増える |

しきい値はこの試験で決めた値で，データシート由来でない．

回路図とネットリストでは，VIOUT_1〜4 にマイコン以外の接続が無く，ACS72981（U3，U8，U13，U16）は BOM にだけある．VIOUT の表示は，センサの配線を確かめてから使う．

PWML の周波数，CAN の速度，サーボの周期は仕様書に記載が無く，暫定値．
