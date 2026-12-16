import math

# FW/a3941_cmdvel の motors[] と同じ順．前，左後，右後
WHEEL_ANGLES_RAD = (0.0, 2.0 * math.pi / 3.0, 4.0 * math.pi / 3.0)


def parse_status(line: bytes):
    """ボードの 1行 "OK|WAIT <tick_ms> <e1> <e2> <e3>" を (状態, tick_ms, (e1, e2, e3)) にする."""
    parts = line.split()
    if len(parts) != 5 or parts[0] not in (b"OK", b"WAIT"):
        return None
    try:
        tick, e1, e2, e3 = (int(p) for p in parts[1:])
    except ValueError:
        return None
    return parts[0].decode(), tick, (e1, e2, e3)


def body_motion(wheel_m, wheel_circle_diameter_m):
    """車輪の周方向の移動量 [m] から機体座標の (dx, dy, dθ) を返す.

    車輪 i の周速は -sinθi·vx + cosθi·vy + R·ωz（FW/a3941_cmdvel/App/Src/drive.c）．
    θi が 120° 間隔なので Σsin²θi = Σcos²θi = 3/2，Σsinθi = Σcosθi = Σsinθi·cosθi = 0 となり，逆に解ける.
    """
    r = wheel_circle_diameter_m / 2.0
    dx = -2.0 / 3.0 * sum(math.sin(t) * s for t, s in zip(WHEEL_ANGLES_RAD, wheel_m))
    dy = 2.0 / 3.0 * sum(math.cos(t) * s for t, s in zip(WHEEL_ANGLES_RAD, wheel_m))
    dtheta = sum(wheel_m) / (3.0 * r)
    return dx, dy, dtheta


def int32_diff(now, last):
    """ボードの int32 の累積カウントが一周しても，差を正しく返す."""
    return ((now - last + 0x80000000) & 0xFFFFFFFF) - 0x80000000


class Odometry:
    def __init__(self, counts_per_rev, wheel_diameter_m, wheel_circle_diameter_m, encoder_signs):
        self.m_per_count = math.pi * wheel_diameter_m / counts_per_rev
        self.wheel_circle_diameter_m = wheel_circle_diameter_m
        self.signs = encoder_signs
        self.x = self.y = self.theta = 0.0
        self.last = None

    def update(self, tick_ms, counts):
        """累積カウントを受け取り，前回からの機体の速度 (vx, vy, ωz) を返す．初回と時刻が進まない回は None."""
        if self.last is None:
            self.last = (tick_ms, counts)
            return None
        last_tick, last_counts = self.last
        dt = ((tick_ms - last_tick) & 0xFFFFFFFF) / 1000.0
        self.last = (tick_ms, counts)
        if dt <= 0.0:
            return None
        wheel_m = [s * int32_diff(c, lc) * self.m_per_count for s, c, lc in zip(self.signs, counts, last_counts)]
        dx, dy, dtheta = body_motion(wheel_m, self.wheel_circle_diameter_m)
        mid = self.theta + dtheta / 2.0
        self.x += dx * math.cos(mid) - dy * math.sin(mid)
        self.y += dx * math.sin(mid) + dy * math.cos(mid)
        self.theta = math.atan2(math.sin(self.theta + dtheta), math.cos(self.theta + dtheta))
        return dx / dt, dy / dt, dtheta / dt
