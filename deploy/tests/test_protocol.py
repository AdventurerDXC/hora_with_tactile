import math
import struct

from hongkong_deploy.protocol import Command, MotorResponse, StreamParser, TactileFrame, crc16, encode_motor_command


MOTOR = bytes.fromhex("5A 00 2A 00 40 00 00 C0 41 00 00 0C 42 05 BC 4F")


def motor_reply(motor, sequence, q15=0, status=5, voltage=24., temperature=35.):
    payload = struct.pack("<BBBhffB", 0x5A, motor, sequence, q15, voltage, temperature, status)
    return payload + struct.pack("<H", crc16(payload))


def tactile(payload):
    head = b"\xff\x66\x02\xff\xff"
    payload = head + payload.ljust(72, b"\0")
    return payload + struct.pack(">H", sum(payload) & 0xffff)


def test_golden_vectors():
    assert crc16(b"123456789") == 0x29B1
    assert encode_motor_command(0, Command.POSITION, 42, 30.) == bytes.fromhex("A500022A0000F0411771")
    assert encode_motor_command(255, Command.DISABLE, 43) == bytes.fromhex("A5FF072B000000001276")
    assert StreamParser().feed(MOTOR, 1.) == [MotorResponse(0, 42, 16384, 24., 35., 5, 1.)]


def test_mixed_stream_owns_valid_tactile_payload_and_recovers_from_corruption():
    invalid = bytearray(MOTOR)
    invalid[-1] ^= 1
    invalid_touch = bytearray(tactile(b""))
    invalid_touch[-1] ^= 1
    stream = b"noise" + bytes(invalid) + bytes(invalid_touch) + tactile(MOTOR) + MOTOR
    stream += motor_reply(17, 3) + motor_reply(1, 0, -32768)
    stream += motor_reply(5, 0, voltage=math.inf) + motor_reply(2, 0, -16384) + b"\xff"
    for size in (1, 3, 17, 79, 4096):
        parser = StreamParser()
        frames = []
        for offset in range(0, len(stream), size):
            frames.extend(parser.feed(stream[offset:offset+size], 1.))
        assert isinstance(frames[0], TactileFrame) and frames[0].counter == 65535
        assert [f.position_degrees for f in frames if isinstance(f, MotorResponse)] == [90., -180., -90.]
        assert parser.motor_errors >= 3 and parser.tactile_errors >= 1
        assert parser.buffer == b"\xff"
