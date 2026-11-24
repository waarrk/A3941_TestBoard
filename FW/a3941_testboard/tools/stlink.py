"""ST-LINK 越しに selftest_status を読み書きする．

  stlink.py monitor          状態と判定を 1 s ごとに表示
  stlink.py sine             全モータを同時に，振幅 50 %，周期 8 s のサインで回す．起動時はこれ
  stlink.py step             全モータを同時に正転・停止・逆転・停止の順に回す
  stlink.py duty PERCENT     全モータを手動でデューティ PERCENT [%] にする
  stlink.py duty M PERCENT   モータ M（1〜4）だけを手動でデューティ PERCENT [%] にする．他は 0
  stlink.py stop             手動で全モータ 0
"""

import glob
import os
import re
import struct
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ELF = os.path.join(HERE, "..", "build", "Debug", "a3941_testboard.elf")
PLUGINS = "/Applications/STM32CubeIDE.app/Contents/Eclipse/plugins"
SYMBOL = "selftest_status"
MAGIC = 0x41333934
VERSION = 4
MOTORS = 4

# selftest.h の SelfTestStatus と同じ並び．(名前, 要素数, 符号付き)
FIELDS = [
    ("magic", 1, False), ("version", 1, False), ("size", 1, False), ("uptime_ms", 1, False),
    ("mode", 1, False), ("manual_duty", MOTORS, True),
    ("cycle", 1, False), ("step", 1, False),
    ("duty", MOTORS, True), ("encoder", MOTORS, True), ("viout_mv", MOTORS, False),
    ("vdda_mv", 1, False), ("temp_c", 1, True),
    ("enc_forward", MOTORS, True), ("enc_reverse", MOTORS, True),
    ("viout_stop_mv", MOTORS, False), ("viout_forward_mv", MOTORS, False), ("viout_reverse_mv", MOTORS, False),
    ("can_tx_ok", 1, False), ("can_tx_fail", 1, False), ("can_lec", 1, False), ("can_tec", 1, False),
    ("can_rec", 1, False), ("can_rx", 1, False), ("can_bus_off", 1, False),
    ("uart_tx", 1, False), ("uart_rx", 1, False), ("uart_echo", 1, False),
    ("io_level", 2, False), ("io_edges", 2, False),
    ("servo_us", 1, False), ("fault_clears", 1, False),
]
FORMAT = "<" + "".join(("i" if signed else "I") * n for _, n, signed in FIELDS)
SIZE = struct.calcsize(FORMAT)

# 判定のしきい値．データシート由来でなく，この試験で決めた値
ENC_MIN_COUNTS = 10
VIOUT_MIN_RISE_MV = 10
VDDA_RANGE_MV = (3200, 3400)

STEP_NAMES = ["正転", "停止", "逆転", "停止"]
MODE_NAMES = {0: "サイン（全台同時）", 1: "手動", 2: "ステップ（全台同時）"}
MODE_SINE, MODE_MANUAL, MODE_STEP = 0, 1, 2
LEC_NAMES = {0: "エラーなし", 1: "スタッフ", 2: "フォーム", 3: "ACK", 4: "ビット 1", 5: "ビット 0", 6: "CRC", 7: "変化なし"}


def tool(pattern):
    found = glob.glob(os.path.join(PLUGINS, pattern))
    if not found:
        sys.exit(f"見つからなかった: {pattern}")
    return sorted(found)[-1]


def symbol_address():
    nm = tool("*gnu-tools-for-stm32.*.macosaarch64_*/tools/bin/arm-none-eabi-nm")
    out = subprocess.run([nm, "-S", ELF], capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4 and parts[3] == SYMBOL:
            if int(parts[1], 16) != SIZE:
                sys.exit(f"{SYMBOL} の大きさ {int(parts[1], 16)} byte が FIELDS の {SIZE} byte と違う")
            return int(parts[0], 16)
    sys.exit(f"{ELF} に {SYMBOL} が見つからなかった．make test でビルドする")


def programmer(*args):
    cli = tool("*cubeprogrammer.macosaarch64_*/tools/bin/STM32_Programmer_CLI")
    r = subprocess.run([cli, "-c", "port=SWD", "mode=HOTPLUG", *args], capture_output=True, text=True)
    if r.returncode != 0:
        text = re.sub(r"\x1b\[[0-9;]*m", "", r.stdout + r.stderr)
        sys.exit("\n".join(line for line in text.splitlines() if "Error" in line) or text)


def read_status(address):
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "status.bin")
        programmer("-u", hex(address), hex(SIZE), path)
        with open(path, "rb") as f:
            raw = f.read()
    values = iter(struct.unpack(FORMAT, raw))
    status = {}
    for name, n, _ in FIELDS:
        items = [next(values) for _ in range(n)]
        status[name] = items[0] if n == 1 else items
    if status["magic"] != MAGIC or status["version"] != VERSION:
        sys.exit(f"magic {status['magic']:#x}，version {status['version']}．書き込んだファームと tools/stlink.py が合っていない")
    return status


def write_word(address, name, value, index=0):
    offset = 0
    for field, n, _ in FIELDS:
        if field == name:
            break
        offset += 4 * n
    programmer("-w32", hex(address + offset + 4 * index), f"{value & 0xFFFFFFFF:#010x}")


def measured(s):
    return s["cycle"] > 0


def motor_verdict(s, i):
    if s["mode"] == MODE_MANUAL:
        return "手動"
    if not measured(s):
        return "未測定"
    fwd, rev = s["enc_forward"][i], s["enc_reverse"][i]
    if abs(fwd) < ENC_MIN_COUNTS or abs(rev) < ENC_MIN_COUNTS:
        return "NG: エンコーダが動かない"
    if (fwd > 0) == (rev > 0):
        return "NG: 正転と逆転が同じ向き"
    return "OK"


# 回路図とネットリストでは VIOUT_1〜4 に ACS72981 がつながっていないので，モータの判定に入れない
def viout_verdict(s, i):
    if s["mode"] != MODE_STEP or not measured(s):
        return "停止はステップで測る"
    rise = min(s["viout_forward_mv"][i], s["viout_reverse_mv"][i]) - s["viout_stop_mv"][i]
    return "上昇" if rise >= VIOUT_MIN_RISE_MV else "変化なし"


def can_verdict(s):
    if s["can_tx_ok"] > 0:
        return "OK: 相手が ACK を返した"
    if s["can_lec"] == 3:
        return "相手なし．ACK エラーなので MCP2562 とバスまでは通っている"
    if s["can_lec"] in (4, 5):
        return "NG: ビットエラー．TXD から RXD へ折り返していない"
    return f"判定できない: LEC {LEC_NAMES.get(s['can_lec'], s['can_lec'])}"


def uart_verdict(s):
    if s["uart_echo"] > 0:
        return "OK: TX と RX の折り返しを確認"
    if s["uart_rx"] > 0:
        return "受信あり．折り返しでない"
    return "受信なし．PC から送るか，TX と RX を短絡すると確かめられる"


def show(s):
    lo, hi = VDDA_RANGE_MV
    lines = [
        f"経過 {s['uptime_ms'] / 1000:.1f} s　{MODE_NAMES.get(s['mode'], s['mode'])}　周回 {s['cycle']}　"
        + f"{STEP_NAMES[s['step'] % 4]}",
        "",
        "      デューティ  エンコーダ  VIOUT    正転 Δ  逆転 Δ  判定                      VIOUT 停止/正転/逆転",
    ]
    for i in range(MOTORS):
        lines.append(
            f"M{i + 1}  {s['duty'][i]:>6} %  {s['encoder'][i]:>10}  {s['viout_mv'][i]:>4} mV"
            f"  {s['enc_forward'][i]:>7} {s['enc_reverse'][i]:>7}"
            f"  {motor_verdict(s, i):<24}"
            f"  {s['viout_stop_mv'][i]:>5}/{s['viout_forward_mv'][i]}/{s['viout_reverse_mv'][i]} mV {viout_verdict(s, i)}"
        )
    lines += [
        "",
        f"VDDA（TLV70233）  {s['vdda_mv']} mV  {'OK' if lo <= s['vdda_mv'] <= hi else 'NG'}（{lo}〜{hi} mV）",
        f"MCU 温度          {s['temp_c']} ℃",
        f"CAN（MCP2562）    送信成功 {s['can_tx_ok']}  失敗 {s['can_tx_fail']}  受信 {s['can_rx']}  "
        f"TEC {s['can_tec']}  REC {s['can_rec']}  バスオフ {s['can_bus_off']}  "
        f"LEC {LEC_NAMES.get(s['can_lec'], s['can_lec'])}  {can_verdict(s)}",
        f"UART（USART2）    送信 {s['uart_tx']}  受信 {s['uart_rx']}  折り返し一致 {s['uart_echo']}  {uart_verdict(s)}",
        f"IO_1, IO_2        レベル {s['io_level'][0]}, {s['io_level'][1]}  変化 {s['io_edges'][0]}, {s['io_edges'][1]}",
        f"SERVO_PWM         {s['servo_us']} µs（1000〜2000 µs を 4 s で往復）",
        f"故障解除          {s['fault_clears']} 回",
        "LED_1, LED_2      500 ms で交互に点滅．目視",
    ]
    print("\x1b[2J\x1b[H" + "\n".join(lines), flush=True)


def main(argv):
    if not argv:
        sys.exit(__doc__)
    address = symbol_address()
    command = argv[0]
    if command == "monitor":
        while True:
            show(read_status(address))
            time.sleep(1.0)
    elif command == "step":
        write_word(address, "mode", MODE_STEP)
    elif command == "sine":
        write_word(address, "mode", MODE_SINE)
    elif command == "stop":
        for i in range(MOTORS):
            write_word(address, "manual_duty", 0, i)
        write_word(address, "mode", MODE_MANUAL)
    elif command == "duty" and len(argv) in (2, 3):
        motor, percent = (0, int(argv[1])) if len(argv) == 2 else (int(argv[1]), int(argv[2]))
        if not 0 <= motor <= MOTORS or not -100 <= percent <= 100:
            sys.exit("M は 1〜4，PERCENT は -100〜100")
        for i in range(MOTORS):
            write_word(address, "manual_duty", percent if motor in (0, i + 1) else 0, i)
        write_word(address, "mode", MODE_MANUAL)
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main(sys.argv[1:])
