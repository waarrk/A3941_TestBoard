# a3941_testboard

A3941 テストボード（[回路図](../../HW/A3941_TestBoard.pdf)）の STM32G0B1CBT6 用 STM32CubeMX プロジェクト．
ピン割り当てはネットリスト [HW/A3941_TestBoard](../../HW/A3941_TestBoard) に合わせた．

## ビルド

STM32CubeIDE 付属の arm-none-eabi-gcc と make を使う．

```sh
P=/Applications/STM32CubeIDE.app/Contents/Eclipse/plugins
export PATH="$(echo $P/*gnu-tools-for-stm32.*.macosaarch64_*/tools/bin):$(echo $P/*externaltools.make.macosaarch64_*/tools/bin):$PATH"
cmake -S . -B build/Debug -G "Unix Makefiles" -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Debug
cmake --build build/Debug
```

出力は `build/Debug/a3941_testboard.elf`．

## 設定

| 機能 | ピン | 周辺 | 設定 |
| --- | --- | --- | --- |
| クロック | なし | HSI16 + PLL | SYSCLK 64 MHz |
| PWML_1〜4 | PB14, PB15, PB8, PB9 | TIM15 CH1/CH2，TIM16 CH1，TIM17 CH1 | 20 kHz，起動時デューティ 0 |
| PHASE_1〜4 | PA10, PA11, PA12, PB2 | GPIO 出力 | 初期 Low |
| RESET_1〜4 | PC13, PC14, PC15, PF1 | GPIO 出力 | 初期 Low．起動後 High |
| ENC_1〜4 | PA5/PB3, PA6/PA7, PB6/PB7, PA8/PA9 | TIM2, TIM3, TIM4, TIM1 | エンコーダ TI12 |
| VIOUT_1〜4 | PA0, PA1, PA3, PA4 | ADC1 IN0, IN1, IN3, IN4 | 単一変換．変換順位に入れたのは IN0 だけ |
| SERVO_PWM | PF0 | TIM14 CH1 | 50 Hz，1 µs 刻み，初期 1500 µs |
| CAN | PB0, PB1 | FDCAN2 | 500 kbit/s |
| UART | PA2, PA15 | USART2 | 115200 bit/s |
| LED_1, LED_2 | PD0, PD1 | GPIO 出力 | 500 ms で交互に点滅 |
| IO_1, IO_2 | PD2, PD3 | GPIO 入力 | なし |

## 動作

- 全モータを PHASE High の向きに回す．デューティは 0 % から 20 ms ごとに 1 % 上げ，100 % で止める
- 1 s ごとに RESET_1〜4 を 0.5〜1.5 µs Low にし，A3941 のラッチした故障を解除する．tRES（0.1〜3.5 µs，データシート p.5）より短いので V5 は止まらない

PWML の周波数，CAN の速度，サーボの周期は仕様書に記載が無く，暫定値．
