"""キーボードで 3輪オムニを動かす．USB シリアルから USART2 へ直接フレームを送る．

  drive.py [PORT]    PORT を省くと /dev/cu.usbserial-* の最初のもの

  w: 前進  s: 後進  a: 左  d: 右  q: 左旋回  e: 右旋回  space: 停止  Ctrl-C: 終了
  キーを押している間だけ動き，離して KEY_TIMEOUT_S 経つと止まる
"""

import glob
import importlib.util
import os
import select
import sys
import termios
import time
import tty

HERE = os.path.dirname(os.path.abspath(__file__))
ROS_PACKAGE = os.path.join(HERE, "..", "..", "..", "ROS", "a3941_cmd_vel_bridge", "a3941_cmd_vel_bridge")


def load_ros_module(name):
    """ROS 2 を入れずに，ブリッジのパッケージの rclpy に依存しないモジュールを読む."""
    spec = importlib.util.spec_from_file_location(name, os.path.join(ROS_PACKAGE, f"{name}.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


encode = load_ros_module("frame").encode

LINEAR_M_S = 0.2
ANGULAR_RAD_S = 0.25
SEND_PERIOD_S = 0.05
# 押し続けたキーが最初にリピートするまでの間に止まらない長さ
KEY_TIMEOUT_S = 0.6

# (vx, vy, wz) の向き．vx は前，vy は左，wz は上から見て反時計回りを正とする
KEYS = {
    "w": (1, 0, 0),
    "s": (-1, 0, 0),
    "a": (0, 1, 0),
    "d": (0, -1, 0),
    "q": (0, 0, 1),
    "e": (0, 0, -1),
    " ": (0, 0, 0),
}
NAMES = {"w": "前進", "s": "後進", "a": "左", "d": "右", "q": "左旋回", "e": "右旋回", " ": "停止"}


class HeldKey:
    """押されている移動のキー．離したイベントを取りこぼしても，押下のリピートが KEY_TIMEOUT_S 来なければ止める.

    macOS は，押し続けているキーの途中で別のキーを押すと，前のキーのリピートを止める．
    other() を呼んだ後は，離すイベントが来るまで保つ
    """

    def __init__(self):
        self.key = " "
        self.time = 0.0
        self.repeating = True

    def press(self, key):
        self.key, self.time, self.repeating = key, time.monotonic(), True

    def other(self):
        self.repeating = False

    def release(self, key):
        if key == self.key:
            self.key = " "

    def stop(self):
        self.key = " "

    def current(self):
        if self.repeating and time.monotonic() - self.time > KEY_TIMEOUT_S:
            self.key = " "
        return self.key


def command(key):
    sx, sy, sw = KEYS[key]
    return sx * LINEAR_M_S, sy * LINEAR_M_S, sw * ANGULAR_RAD_S


def open_port(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = a[1] = a[3] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[4] = a[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def read_available(fd):
    data = b""
    while select.select([fd], [], [], 0)[0]:
        chunk = os.read(fd, 256)
        if not chunk:
            break
        data += chunk
    return data


def main(argv):
    ports = argv or sorted(glob.glob("/dev/cu.usbserial-*"))
    if not ports:
        sys.exit("USB シリアルが見つからなかった．drive.py PORT で指定する")
    port = open_port(ports[0])
    stdin = sys.stdin.fileno()
    saved = termios.tcgetattr(stdin)
    print(f"{ports[0]}\n{__doc__.strip().splitlines()[4].strip()}", flush=True)

    held, board, rx = HeldKey(), "応答なし", b""
    board_time = time.monotonic()
    tty.setcbreak(stdin)
    try:
        while True:
            for ch in read_available(stdin).decode("ascii", "ignore").lower():
                if ch in KEYS:
                    held.press(ch)
            key = held.current()
            os.write(port, encode(*command(key)))

            *lines, rx = (rx + read_available(port)).split(b"\n")
            for line in lines:
                parts = line.split()
                if parts:
                    board, board_time = parts[0].decode("ascii", "replace"), time.monotonic()
            if time.monotonic() - board_time > 1.0:
                board = "応答なし"
            vx, vy, wz = command(key)
            print(f"\r{NAMES[key]:<4}  vx {vx:+.1f} m/s  vy {vy:+.1f} m/s  wz {wz:+.2f} rad/s  ボード {board:<6}",
                  end="", flush=True)
            time.sleep(SEND_PERIOD_S)
    except KeyboardInterrupt:
        print()
    finally:
        os.write(port, encode(0.0, 0.0, 0.0))
        termios.tcsetattr(stdin, termios.TCSADRAIN, saved)
        os.close(port)


if __name__ == "__main__":
    main(sys.argv[1:])
