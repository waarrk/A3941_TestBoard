# A3941_TestBoard

A3941 4チャネルのブラシ付き DC モータ駆動テストボード．D1K パワーアシスト装置の開発用．

| パス | 内容 |
| --- | --- |
| [HW/A3941_TestBoard.pdf](HW/A3941_TestBoard.pdf) | 回路図 |
| [HW/A3941_TestBoard](HW/A3941_TestBoard) | EAGLE 9.7.0 のネットリスト |
| [HW/BOM/A3941_TestBoard.xlsx](HW/BOM/A3941_TestBoard.xlsx) | BOM．2026/11/06 書き出し |
| [HW/BOM/A3941_TestBoard_実装部品対応表.xlsx](HW/BOM/A3941_TestBoard_実装部品対応表.xlsx) | 発注品と部品番号の対応 |
| [FW/a3941_testboard](FW/a3941_testboard) | モータを回して確かめるファーム．STM32G0B1CBT6 の STM32CubeMX プロジェクト |
| [FW/a3941_cmdvel](FW/a3941_cmdvel) | ROS 2 の cmd_vel で動かすファーム |
| [ROS/a3941_cmd_vel_bridge](ROS/a3941_cmd_vel_bridge) | cmd_vel を USART でボードへ送る ROS 2 ノード |

## ビルドと書き込み

STM32CubeIDE 付属の arm-none-eabi-gcc，make，STM32_Programmer_CLI を使う．書き込みは ST-LINK の SWD．

| コマンド | 動作 |
| --- | --- |
| `make` | 両方のファームをビルド |
| `make flash-test` | テスト用 [FW/a3941_testboard](FW/a3941_testboard) を書き込む |
| `make flash-cmdvel` | cmd_vel 用 [FW/a3941_cmdvel](FW/a3941_cmdvel) を書き込む |
| `make monitor` | テスト用の結果を ST-LINK 越しに表示．他に `make sine`（全台同時），`make step`（全台同時），`make stop`，`make duty DUTY=50`，`make duty M=1 DUTY=50`．[FW/a3941_testboard](FW/a3941_testboard) |
| `make drive` | cmd_vel 用をキーボードで動かす．USB シリアルから USART2 へ直接送る．w・s・a・d で前後左右，q・e で旋回．`PORT=/dev/cu.usbserial-…` で指定 |
| `make plot` | エンコーダから /odom と同じオドメトリを計算し，軌跡と速度を matplotlib でリアルタイムに描く．同じウィンドウで `make drive` と同じキー操作ができ，キーを離すと止まる．↑↓・←→ で並進・旋回の速さを変え |
| `make host-test` | cmd_vel 用の受信フレームと運動学を PC 上で試験 |
| `make clean` | ビルド結果を消す |

## 発注表と対応表

発注表と対応表のスクリプトは D1K_PowerAssistDevice にある．Handle 基板と合わせて発注したため．対応表は D1K_PowerAssistDevice で次を実行して作り直す．

```sh
/usr/bin/python3 ANALYSIS/assembly_table.py ../A3941_TestBoard/HW/BOM/A3941_TestBoard.xlsx
```

## 回路の既知の問題

出典は [A3941 データシート](https://www.allegromicro.com/-/media/files/datasheets/a3941-datasheet.pdf)．

| 問題 | 対象 | 影響 | 対処 |
| --- | --- | --- | --- |
| ISO7730 の VCC2・EN2 を A3941 の V5 から取っている．V5 は RESET Low で止まる（p.7） | U2, U7, U12, U15 | A3941 が起動できない | RESET を VBB へ 20〜33 kΩ でプルアップ（p.10）．実装済み．RESET Low の惰性停止は使えない |
| FF1・FF2 はオープンドレイン（p.10）だが，プルアップが無い | D5, D6, D12, D13, D22, D23, D28, D29 | 故障表示の LED が点かない | FF を V5 へプルアップ |
| ハイサイドのゲート・ソース間抵抗 10 kΩ．RGSH の最小は 250 kΩ（p.4） | R5, R27, R46, R68 | ハイサイド常時オンでゲート電圧を保てない | 外すか 250 kΩ 以上に替える |
| VDSTH が 2.0 V で入力範囲の上限（p.4） | R2/R3, R24/R25, R43/R44, R65/R66 | 540 モータの起動で止まる．VDS の短絡検出の疑い．未確定 | 検出を止めるなら上側の抵抗を 0 Ω にする |
