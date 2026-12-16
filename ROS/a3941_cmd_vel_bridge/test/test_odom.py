import math

from a3941_cmd_vel_bridge.odom import WHEEL_ANGLES_RAD, Odometry, body_motion, int32_diff, parse_status

CIRCLE_M = 0.645


def wheel_from_body(dx, dy, dtheta):
    # FW/a3941_cmdvel/App/Src/drive.c の Drive_Duty と同じ式
    r = CIRCLE_M / 2.0
    return [-math.sin(t) * dx + math.cos(t) * dy + r * dtheta for t in WHEEL_ANGLES_RAD]


def test_parse_status():
    assert parse_status(b"OK 1234 10 -20 30\r") == ("OK", 1234, (10, -20, 30))
    assert parse_status(b"WAIT 0 0 0 0") == ("WAIT", 0, (0, 0, 0))
    assert parse_status(b"OK") is None
    assert parse_status(b"OK 1 2 x 4") is None


def test_body_motion_inverts_drive_kinematics():
    for body in [(0.1, 0.0, 0.0), (0.0, -0.2, 0.0), (0.0, 0.0, 0.5), (0.03, 0.04, -0.2)]:
        got = body_motion(wheel_from_body(*body), CIRCLE_M)
        assert all(math.isclose(g, b, abs_tol=1e-12) for g, b in zip(got, body))


def test_odometry_forward_then_turn():
    counts_per_rev = 1000.0
    odom = Odometry(counts_per_rev, 0.1, CIRCLE_M, [1, 1, 1])
    m_per_count = math.pi * 0.1 / counts_per_rev
    assert odom.update(0, (0, 0, 0)) is None

    counts = [round(w / m_per_count) for w in wheel_from_body(0.5, 0.0, 0.0)]
    vx, vy, wz = odom.update(1000, counts)
    assert math.isclose(odom.x, 0.5, abs_tol=1e-3) and math.isclose(odom.y, 0.0, abs_tol=1e-3)
    assert math.isclose(vx, 0.5, abs_tol=1e-3) and math.isclose(wz, 0.0, abs_tol=1e-3)

    turn = [round(w / m_per_count) for w in wheel_from_body(0.0, 0.0, math.pi / 2.0)]
    odom.update(2000, [c + t for c, t in zip(counts, turn)])
    assert math.isclose(odom.theta, math.pi / 2.0, abs_tol=1e-2)
    assert math.isclose(odom.x, 0.5, abs_tol=1e-3)


def test_tick_wraps():
    odom = Odometry(1000.0, 0.1, CIRCLE_M, [1, 1, 1])
    odom.update(0xFFFFFFF0, (0, 0, 0))
    assert odom.update(0x10, (0, 0, 0)) == (0.0, 0.0, 0.0)


def test_count_wraps():
    assert int32_diff(-2147483648, 2147483647) == 1
    assert int32_diff(2147483647, -2147483648) == -1
    assert int32_diff(100, -100) == 200
