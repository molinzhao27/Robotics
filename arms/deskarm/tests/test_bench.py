"""Exercise the bus reader using byte sequences only. No hardware access."""

import struct
from unittest.mock import patch

import pytest

from deskarm.bench import SYNC, decode, read_one, request


def reply(address, op, value):
    payload = struct.pack({26: "<B", 27: "<H", 28: "<h"}[op], value)
    body = bytes((address, len(payload) + 3, op)) + payload
    return SYNC + body + bytes([255 - sum(body) % 256])


@pytest.mark.parametrize("op,value", [(26, 36), (27, 11877), (28, -32)])
def test_packets(op, value):
    query = request(1, op)
    assert query == bytes([85, 85, 1, 3, op, 251 - op])
    answer = reply(1, op, value)
    for i in range(len(answer)):
        assert decode(query + answer[:i], 1, op) is None
    corrupt = answer[:-1] + bytes([answer[-1] ^ 1])
    assert decode(corrupt, 1, op) is None
    assert decode(answer, 2, op) is None
    assert decode(b"\x00\x55" + query + corrupt + answer, 1, op) == value


def test_whitelist():
    for op in range(256):
        if op in (26, 27, 28):
            continue
        with pytest.raises(ValueError):
            request(1, op)
    for wrong in (True, 1.5, 254, 255, -1, b"1", "1"):
        with pytest.raises(ValueError):
            request(wrong, 28)


class Loopback:
    def __init__(self):
        self.ops = []

    def reset_input_buffer(self):
        self.buffer = bytearray()

    def write(self, data):
        _, _, address, _, op, _ = data
        self.ops.append(op)
        self.buffer.extend(data + reply(address, op, {26: 30, 27: 11250, 28: 399}[op]))
        return len(data)

    def read(self, count):
        piece = self.buffer[:count]
        del self.buffer[:count]
        return piece


def test_isolated_queries():
    port = Loopback()
    assert read_one(port, 3) == dict(id=3, temperature_c=30, supply_mv=11250, position_ticks=399)
    assert port.ops == [26, 27, 28]
    with patch("deskarm.bench.time.monotonic", side_effect=[0.0, 1.0]):
        with pytest.raises(TimeoutError):
            read_one(port, 3)
    with patch.object(port, "write", return_value=1):
        with pytest.raises(OSError):
            read_one(port, 3)
