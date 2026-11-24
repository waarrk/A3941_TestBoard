# a3941_cmdvel

A3941 テストボードを ROS 2 の cmd_vel で動かす STM32G0B1CBT6 のファーム．PC 側は [ROS/a3941_cmd_vel_bridge](../../ROS/a3941_cmd_vel_bridge)．
CubeMX の設定とピン割り当ては [a3941_testboard](../a3941_testboard) の複製で，違いは main.c の USER CODE と App/ だけ．

## ビルドと書き込み

[a3941_testboard](../a3941_testboard) と同じツールを使う．

リポジトリ直下の `make cmdvel`，`make flash-cmdvel`，`make host-test` で，このフォルダの `make`，`make flash`，`make host-test` を呼ぶ．

## 動作

本体は [App/Src/cmdvel.c](App/Src/cmdvel.c)．main.c は周辺の起動後に `CmdVel_Run()` に入る．

- 3輪オムニ．車輪 1〜3 を CH1〜CH3 で駆動する．CH4（U14，Q13〜Q16）は使わず，PWML_4 を Low のままにする
- 車輪 i は機体中心から角度 θi = 0°，120°，240°（x 軸の正から反時計回り）の位置にあり，反時計回りの接線方向を正とする
- 周速 = −sinθi·vx + cosθi·vy + R·ωz．どれかが上限を超えたら全輪を同じ比で縮める
- 車輪の周速をデューティに比例させる．閉ループの速度制御なし
- デューティは 20 ms ごとに 1 % ずつ目標へ近づける
- 200 ms 正しいフレームが来なければ，デューティを即 0 にする（ブレーキ）
- LED_1 は 500 ms で点滅，LED_2 は受信中に点灯
- 1 s ごとに RESET_1〜4 を短く Low にし，A3941 のラッチした故障を解除する．[a3941_testboard](../a3941_testboard) と同じ

| 定数 | 値 | 意味 |
| --- | --- | --- |
| `CENTER_TO_WHEEL_MM` | 150 | 機体中心から車輪までの距離 R [mm] |
| `WHEEL_SPEED_MAX_MM_S` | 1000 | デューティ 100 % の車輪の周速 [mm/s] |

どちらも機体に合わせて決めていない．車輪の回転の向きは `motors[].sign` で反転する．

### フレーム

USART2，115200 bit/s，8N1．PC からボードへの 1方向．9 byte，リトルエンディアン．

| byte | 内容 |
| --- | --- |
| 0, 1 | `0xA5 0x5A` |
| 2, 3 | linear.x [mm/s]，int16 |
| 4, 5 | linear.y [mm/s]，int16 |
| 6, 7 | angular.z [mrad/s]，int16 |
| 8 | byte 2〜7 の CRC-8/SMBUS（多項式 0x07，初期値 0x00） |
