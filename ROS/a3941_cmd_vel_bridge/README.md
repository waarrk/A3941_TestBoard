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

依存は rclpy，geometry_msgs，python3-serial．
