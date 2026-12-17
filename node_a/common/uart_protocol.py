import struct
from dataclasses import dataclass


HEADER = b"\xaa\x55"
REQ_CLASSIFY = 0x01
RESULT = 0x02
HEARTBEAT = 0x0E
ACK = 0x0F
NACK = 0x10
EMPTY = 0xFE
UNKNOWN = 0xFF

REQUEST_DATA = struct.Struct(">BH")
RESULT_DATA = struct.Struct(">BBH")
HEARTBEAT_DATA = struct.Struct(">H")


@dataclass(frozen=True)
class Frame:
    kind: int
    seq: int
    payload: bytes
    checksum_ok: bool


def encode(kind, seq, payload=b""):
    body = bytes((2 + len(payload), kind, seq)) + payload
    return HEADER + body + bytes((sum(body) & 0xFF,))


class FrameReader:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        while True:
            start = self.buffer.find(HEADER)
            if start < 0:
                del self.buffer[:-1]
                return
            del self.buffer[:start]
            if len(self.buffer) < 3:
                return
            length = self.buffer[2]
            if length < 2:
                del self.buffer[0]
                continue
            size = length + 4
            if len(self.buffer) < size:
                return
            body = self.buffer[2:size - 1]
            valid = sum(body) & 0xFF == self.buffer[size - 1]
            frame = Frame(body[1], body[2], bytes(body[3:]), valid)
            del self.buffer[:size if valid else 1]
            yield frame
