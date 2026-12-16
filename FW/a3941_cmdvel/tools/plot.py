"""エンコーダから ROS の /odom と同じオドメトリを計算して描き，同じウィンドウのキーで 3輪オムニを動かす．

  plot.py [PORT]    PORT を省くと /dev/cu.usbserial-* の最初のもの
  キーは drive.py と同じで，離すと止まる．↑↓ で並進，←→ で旋回の速さを全速の 1〜100 % で変える．
  r で位置を原点に戻す．ウィンドウを閉じると速度 0 を送って終わる
"""

import collections
import glob
import math
import os
import sys

import matplotlib.pyplot as plt

import drive

odom = drive.load_ros_module("odom")

# ROS の a3941_cmd_vel_bridge の既定のパラメータと同じ値
COUNTS_PER_REV = 8192.0
WHEEL_DIAMETER_M = 0.1
WHEEL_CIRCLE_DIAMETER_M = 0.645
ENCODER_SIGNS = (-1, -1, -1)

# 指令の上限．ボードは車輪の周速が WHEEL_SPEED_MAX_MM_S（8000 mm/s）を超えると全輪を縮める
# 速さは全速に対する % で選ぶ．全速はボードの WHEEL_SPEED_MAX_MM_S（9,500 mm/s）．
# 並進は vy で前の車輪が，旋回は 3輪が全速になる値
WHEEL_SPEED_MAX_M_S = 9.5
LINEAR_FULL_M_S = WHEEL_SPEED_MAX_M_S
ANGULAR_FULL_RAD_S = WHEEL_SPEED_MAX_M_S / (WHEEL_CIRCLE_DIAMETER_M / 2)
PERCENTS = (1, 2, 3, 5, 7, 10, 15, 20, 30, 50, 70, 100)

WINDOW_S = 10
GAP_S = 0.2
TRACK_MIN_M = 0.5
SPEED_MIN_M_S = 0.2
ANGULAR_MIN_RAD_S = 0.5
COLORS = ("tab:blue", "tab:orange", "tab:green")
WHEELS = ("front", "left rear", "right rear")
COUNT_MIN = 1000
MINUS = str.maketrans("-", "−")

for name in ("keymap.save", "keymap.quit", "keymap.fullscreen", "keymap.grid", "keymap.yscale", "keymap.xscale",
             "keymap.home", "keymap.back", "keymap.forward", "keymap.pan", "keymap.zoom"):
    plt.rcParams[name] = []
plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Times"],
                     "xtick.direction": "in", "ytick.direction": "in"})


def nice_limit(x):
    p = 10 ** math.floor(math.log10(x))
    return next(m * p for m in (1, 2, 5, 10) if m * p >= x)


def spread(values, gap):
    """値の位置にラベルを置き，近いものを下から gap ずつ離した位置を返す."""
    positions = list(values)
    for rank, i in enumerate(sorted(range(len(values)), key=lambda i: values[i])):
        if rank:
            positions[i] = max(values[i], positions[below] + gap)
        below = i
    return positions


def with_gaps(samples, field, index):
    xs, ys, prev = [], [], None
    now = samples[-1][0]
    for t, *fields in samples:
        values = fields[field]
        if prev is not None and t - prev > GAP_S:
            xs.append(math.nan)
            ys.append(math.nan)
        xs.append(t - now)
        ys.append(values[index])
        prev = t
    return xs, ys


class Plot:
    def __init__(self, port):
        self.port = port
        self.held = drive.HeldKey()
        self.linear_index = PERCENTS.index(2)
        self.angular_index = PERCENTS.index(1)
        self.target = (0.0, 0.0, 0.0)
        self.rx = b""
        self.state = "no reply"
        self.odom = odom.Odometry(COUNTS_PER_REV, WHEEL_DIAMETER_M, WHEEL_CIRCLE_DIAMETER_M, ENCODER_SIGNS)
        self.track = ([0.0], [0.0])
        self.samples = collections.deque()

        self.fig, ((self.ax_xy, self.ax_enc), (self.ax_v, self.ax_w)) = plt.subplots(2, 2, figsize=(11, 10))
        self.fig.canvas.manager.set_window_title("a3941 odom")

        self.ax_xy.set_aspect("equal")
        self.ax_xy.set_xlabel("x [m]")
        self.ax_xy.set_ylabel("y [m]")
        self.ax_xy.tick_params(axis="x", pad=8)
        self.track_line = self.ax_xy.plot([], [], color="0.5", linewidth=1)[0]
        self.body = self.ax_xy.plot([], [], color="black", linewidth=1)[0]
        self.heading = self.ax_xy.plot([], [], color="black", linewidth=2)[0]
        self.status = self.fig.text(0.08, 0.985, "", va="top")

        self.ax_enc.set_ylabel("Encoder count")
        self.ax_v.set_ylabel("Velocity [m/s]")
        self.ax_v.set_ylim(-SPEED_MIN_M_S, SPEED_MIN_M_S)
        self.ax_w.set_ylim(-ANGULAR_MIN_RAD_S, ANGULAR_MIN_RAD_S)
        self.ax_w.set_ylabel("Angular velocity [rad/s]")
        for ax in (self.ax_enc, self.ax_v, self.ax_w):
            ax.set_box_aspect(1)
            ax.set_xlim(-WINDOW_S, 0)
            ax.set_xlabel("Time [s]")
            ax.tick_params(axis="x", pad=8)
            ax.axhline(0, color="black", linewidth=0.8)
        self.v_targets = [self.ax_v.plot([], [], color=c, linewidth=1, linestyle="--")[0] for c in COLORS[:2]]
        self.w_target = self.ax_w.plot([], [], color=COLORS[2], linewidth=1, linestyle="--")[0]
        self.v_lines = [self.ax_v.plot([], [], color=c, linewidth=1.5)[0] for c in COLORS[:2]]
        self.v_labels = [self.ax_v.text(0.3, 0, "", color=c, va="center", clip_on=False) for c in COLORS[:2]]
        self.w_line = self.ax_w.plot([], [], color=COLORS[2], linewidth=1.5)[0]
        self.w_label = self.ax_w.text(0.3, 0, "", color=COLORS[2], va="center", clip_on=False)
        self.enc_lines = [self.ax_enc.plot([], [], color=c, linewidth=1.5)[0] for c in COLORS]
        self.enc_labels = [self.ax_enc.text(0.3, 0, "", color=c, va="center", clip_on=False) for c in COLORS]
        self.ax_enc.set_ylim(-COUNT_MIN, COUNT_MIN)
        self.fig.subplots_adjust(left=0.08, right=0.85, top=0.92, wspace=0.5, hspace=0.3)

        self.fig.canvas.mpl_connect("key_press_event", self.on_press)
        self.fig.canvas.mpl_connect("key_release_event", self.on_release)
        self.fig.canvas.mpl_connect("close_event", self.on_close)
        self.fig.canvas.mpl_connect("figure_leave_event", lambda _event: self.held.stop())
        self.timer = self.fig.canvas.new_timer(interval=int(drive.SEND_PERIOD_S * 1000))
        self.timer.add_callback(self.step)
        self.timer.start()

    def on_press(self, event):
        k = (event.key or "").lower()
        if k in drive.KEYS:
            self.held.press(k)
            return
        if k not in ("up", "down", "right", "left", "r"):
            self.held.stop()
            return
        self.held.other()
        if k in ("up", "down"):
            step = 1 if k == "up" else -1
            self.linear_index = min(len(PERCENTS) - 1, max(0, self.linear_index + step))
        elif k in ("right", "left"):
            step = 1 if k == "right" else -1
            self.angular_index = min(len(PERCENTS) - 1, max(0, self.angular_index + step))
        elif k == "r":
            self.odom.x = self.odom.y = self.odom.theta = 0.0
            self.track = ([0.0], [0.0])

    def on_release(self, event):
        self.held.release((event.key or "").lower())

    def on_close(self, _event):
        self.timer.stop()
        self.held.stop()
        os.write(self.port, drive.encode(0.0, 0.0, 0.0))

    def receive(self):
        *lines, self.rx = (self.rx + drive.read_available(self.port)).split(b"\n")
        for line in lines:
            status = odom.parse_status(line)
            if status is None:
                continue
            self.state, tick, counts = status
            velocity = self.odom.update(tick, counts)
            if velocity is None:
                continue
            self.samples.append((tick / 1000, velocity, self.target, counts))
            self.track[0].append(self.odom.x)
            self.track[1].append(self.odom.y)
        while self.samples and self.samples[0][0] < self.samples[-1][0] - WINDOW_S:
            self.samples.popleft()

    def draw_pose(self):
        x, y, th = self.odom.x, self.odom.y, self.odom.theta
        r = WHEEL_CIRCLE_DIAMETER_M / 2
        self.track_line.set_data(*self.track)
        self.heading.set_data([x, x + r * math.cos(th)], [y, y + r * math.sin(th)])
        circle = [k * 2 * math.pi / 36 for k in range(37)]
        self.body.set_data([x + r * math.cos(a) for a in circle], [y + r * math.sin(a) for a in circle])
        half = nice_limit(max(TRACK_MIN_M, *(abs(v) + r for v in self.track[0] + self.track[1])))
        self.ax_xy.set_xlim(-half, half)
        self.ax_xy.set_ylim(-half, half)

    def draw_velocity(self):
        latest = self.samples[-1][1]
        top_v = nice_limit(max(SPEED_MIN_M_S, *(abs(s[f][i]) for s in self.samples for f in (1, 2) for i in (0, 1))))
        self.ax_v.set_ylim(-top_v, top_v)
        for i, y in enumerate(spread(latest[:2], top_v * 0.15)):
            self.v_lines[i].set_data(*with_gaps(self.samples, 0, i))
            self.v_targets[i].set_data(*with_gaps(self.samples, 1, i))
            self.v_labels[i].set_position((0.3, y))
            self.v_labels[i].set_text(f"{('vx', 'vy')[i]} {round(latest[i], 2) + 0.0:+.2f}".translate(MINUS))
        top_w = nice_limit(max(ANGULAR_MIN_RAD_S, *(abs(s[f][2]) for s in self.samples for f in (1, 2))))
        self.ax_w.set_ylim(-top_w, top_w)
        self.w_line.set_data(*with_gaps(self.samples, 0, 2))
        self.w_target.set_data(*with_gaps(self.samples, 1, 2))
        self.w_label.set_position((0.3, latest[2]))
        self.w_label.set_text(f"wz {round(latest[2], 2) + 0.0:+.2f}".translate(MINUS))

    def draw_counts(self):
        latest = self.samples[-1][3]
        top = nice_limit(max(COUNT_MIN, *(abs(c) for s in self.samples for c in s[3])))
        self.ax_enc.set_ylim(-top, top)
        for i, y in enumerate(spread(latest, top * 0.15)):
            self.enc_lines[i].set_data(*with_gaps(self.samples, 2, i))
            self.enc_labels[i].set_position((0.3, y))
            self.enc_labels[i].set_text(f"{WHEELS[i]} {latest[i]:+d}".translate(MINUS))

    def step(self):
        key = self.held.current()
        sx, sy, sw = drive.KEYS[key]
        linear = LINEAR_FULL_M_S * PERCENTS[self.linear_index] / 100
        angular = ANGULAR_FULL_RAD_S * PERCENTS[self.angular_index] / 100
        self.target = (sx * linear, sy * linear, sw * angular)
        self.receive()
        os.write(self.port, drive.encode(*self.target))
        self.draw_pose()
        if self.samples:
            self.draw_velocity()
            self.draw_counts()
        pose = f"x {self.odom.x:+.2f} m   y {self.odom.y:+.2f} m   θ {math.degrees(self.odom.theta):+.0f}°"
        self.status.set_text(f"{pose.translate(MINUS)}   board {self.state}   key {key.strip() or '-'}\n"
                             f"linear {PERCENTS[self.linear_index]} % ({linear:.2f} m/s)   "
                             f"angular {PERCENTS[self.angular_index]} % ({angular:.2f} rad/s)")
        self.fig.canvas.draw_idle()


def main(argv):
    ports = argv or sorted(glob.glob("/dev/cu.usbserial-*"))
    if not ports:
        sys.exit("USB シリアルが見つからなかった．plot.py PORT で指定する")
    port = drive.open_port(ports[0])
    print(ports[0], flush=True)
    Plot(port)
    try:
        plt.show()
    finally:
        os.write(port, drive.encode(0.0, 0.0, 0.0))
        os.close(port)


if __name__ == "__main__":
    main(sys.argv[1:])
