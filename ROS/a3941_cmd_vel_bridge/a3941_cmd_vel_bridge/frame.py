import struct

SOF = b"\xa5\x5a"
INT16_MIN = -32768
INT16_MAX = 32767


def crc8(data: bytes) -> int:
    """CRC-8/SMBUS: 多項式 0x07，初期値 0x00．FW の Frame_Crc8 と同じ."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def _to_int16(value: float) -> int:
    return max(INT16_MIN, min(INT16_MAX, round(value)))


def encode(vx_m_s: float, vy_m_s: float, wz_rad_s: float) -> bytes:
    payload = struct.pack("<hhh", _to_int16(vx_m_s * 1000), _to_int16(vy_m_s * 1000), _to_int16(wz_rad_s * 1000))
    return SOF + payload + bytes([crc8(payload)])
