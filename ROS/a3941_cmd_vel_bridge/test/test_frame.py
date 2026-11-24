from a3941_cmd_vel_bridge.frame import crc8, encode


def test_crc8_check_value():
    # CRC-8/SMBUS の check 値（入力 "123456789"）
    assert crc8(b"123456789") == 0xF4


def test_encode_matches_firmware_vectors():
    # FW/a3941_cmdvel/App/test/test_host.c と同じ値
    assert encode(0.5, -0.2, -1.0).hex() == "a55af40138ff18fcce"
    assert encode(-0.25, 0.0, 2.0).hex() == "a55a06ff0000d00760"
    assert encode(100.0, -100.0, 100.0).hex() == "a55aff7f0080ff7fa7"
