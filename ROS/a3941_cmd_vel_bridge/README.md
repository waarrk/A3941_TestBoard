# a3941_cmd_vel_bridge

`cmd_vel`（geometry_msgs/Twist）の linear.x，linear.y，angular.z を，USART で A3941 テストボードへ送る ROS 2 ノード．ボード側は [FW/a3941_cmdvel](../../FW/a3941_cmdvel)．フレームはそちらの README．

```sh
cd ~/ros2_ws/src && ln -s <このリポジトリ>/ROS/a3941_cmd_vel_bridge .
cd ~/ros2_ws && colcon build --packages-select a3941_cmd_vel_bridge && . install/setup.bash
ros2 run a3941_cmd_vel_bridge bridge --ros-args -p port:=/dev/ttyUSB0
```

| パラメータ | 既定値 | 意味 |
| --- | --- | --- |
| `port` | `/dev/ttyUSB0` | シリアルポート |
| `baudrate` | 115200 | ボードの USART2 と同じ |
| `rate_hz` | 20.0 | 送信周期．ボードは 200 ms 受信が無いと止まる |
| `cmd_timeout_s` | 0.5 | これより古い cmd_vel は 0 として送る |
| `board_timeout_s` | 1.0 | ボードの `OK`・`WAIT` がこれだけ来なければ警告する |
| `counts_per_rev` | 8192.0 | 車輪 1回転あたりのエンコーダのカウント数．AMT102-V は 2048 PPR（DIP スイッチ全 Off の出荷設定）で，カウントは PPR × 4（AMT10 データシート 2024-09-12 版 p.1 注1，p.4）．車輪軸に直結のとき．減速比があれば掛ける．0 なら odom を出さない |
| `wheel_diameter_m` | 0.1 | ホイール直径 [m] |
| `wheel_circle_diameter_m` | 0.645 | 車輪の配置円の直径 [m] |
| `encoder_signs` | [−1, −1, −1] | 前・左後・右後のエンコーダの符号．車輪が上から見て反時計回りに転がるとき増える向きを +1 にする．左後は実機の旋回で −1 と確かめた．前・右後は未確認 |
| `odom_frame` | `odom` | odom の親座標系 |
| `base_frame` | `base_link` | odom の子座標系 |
| `publish_tf` | true | odom → base_link の TF を出す |

ボードの返す状態が変わるたびに，`ボード: OK`，`ボード: WAIT` をログに出す．

## odom

ボードは 20 ms ごとにエンコーダの累積カウントを返す．ブリッジはその差分から機体の移動量を求め，`odom`（nav_msgs/Odometry）と TF を出す．

- 車輪 i の周方向の移動量 si は，カウントの差 × π × ホイール直径 ÷ `counts_per_rev`
- 機体座標の移動量は，運動学 si = −sinθi·dx + cosθi·dy + R·dθ を逆に解いて求める．θi は 0°，120°，240°，R は配置円の半径
  - dx = −2/3 · Σ sinθi·si
  - dy = 2/3 · Σ cosθi·si
  - dθ = Σ si ÷ 3R
- 機体座標の移動量を，区間の中央の向きで odom 座標に回して積算する
- 速度は移動量をボードの時刻の差で割る．姿勢と速度の共分散は 0 のまま

速度のフィードバックはボードのファームが車輪ごとにかける（[FW/a3941_cmdvel の README](../../FW/a3941_cmdvel/README.md) の「速度のフィードバック」）．ブリッジは cmd_vel をそのまま送る．

依存は rclpy，geometry_msgs，nav_msgs，tf2_ros，python3-serial．
