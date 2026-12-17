import struct
import time


# PBL 4.6 표준 메시지의 LEN = TYPE(1) + SEQ(1) + PAYLOAD
FRAME_LEN = {0x01: 5, 0x02: 6, 0x03: 4, 0x04: 4, 0x05: 10,
             0x06: 6, 0x07: 7, 0x0E: 4, 0x0F: 3, 0x10: 3}

GESTURE_ID = {
    "idle": 0,
    "shake": 1,
    "circle": 2,
    "tap": 3,
}


def encode_frame(msg_type, seq, payload):
    body = bytes([len(payload) + 2, msg_type, seq]) + payload
    return b"\xAA\x55" + body + bytes([sum(body) & 0xFF])


class UARTLink:
    def __init__(self, port="/dev/ttyAMA0", *, on_event=None,
                 transport=None, clock=time.monotonic):
        if transport is None:
            import serial
            transport = serial.Serial(port, 115200, timeout=0, write_timeout=0)
        self.ser = transport
        self.on_event = on_event
        self.clock = clock
        self.rx = bytearray()
        self.tx = bytearray()
        self.seq = 0
        self.pending = {}
        self.start = self.clock()
        self.last_hb = self.start
        self.last_rx_hb = self.start
        self.link_down = False
        self.last_status = None

    def send(self, msg_type, payload=b"", ack=False):
        while self.seq in self.pending:
            self.seq = (self.seq + 1) % 256

        seq = self.seq
        self.seq = (self.seq + 1) % 256
        packet = encode_frame(msg_type, seq, payload)
        self.tx.extend(packet)

        if ack:
            self.pending[seq] = [packet, self.clock(), 0]

    def send_gesture(self, gesture, confidence):
        payload = bytes([GESTURE_ID[gesture], round(confidence * 100)])
        self.send(0x03, payload, ack=True)

    def poll(self, now):
        waiting = self.ser.in_waiting
        if waiting:
            self.rx.extend(self.ser.read(waiting))

        while True:
            idx = self.rx.find(b"\xAA\x55")
            if idx < 0:
                del self.rx[:-1]
                break

            del self.rx[:idx]
            if len(self.rx) < 4:
                break

            length, msg_type = self.rx[2], self.rx[3]
            # 길이가 맞지 않으면 다음 헤더를 찾는다. 팀 확장 메시지는 가변 길이를 허용한다.
            extension = 0x20 <= msg_type <= 0x2F
            if length < 2 or (not extension and length != FRAME_LEN.get(msg_type)):
                del self.rx[0]
                continue

            total = length + 4
            if len(self.rx) < total:
                break
            packet = bytes(self.rx[:total])

            if (sum(packet[2:-1]) & 0xFF) != packet[-1]:
                self.send(0x10, bytes([packet[4]]))
                del self.rx[0]
                continue

            del self.rx[:total]
            payload = packet[5:-1]

            if msg_type == 0x0F and len(payload) == 1:
                self.pending.pop(payload[0], None)
                print(f"[UART] ACK {payload[0]}")

            elif msg_type == 0x10 and len(payload) == 1:
                if payload[0] in self.pending:
                    self.pending[payload[0]][1] = float("-inf")

            elif msg_type == 0x0E and len(payload) == 2:
                self.last_rx_hb = now
                if self.link_down:
                    print("[UART] 연결 복구")
                self.link_down = False

            elif msg_type == 0x06 and len(payload) == 4:
                self.last_status = struct.unpack(">BbH", payload)

            elif msg_type == 0x07 and len(payload) == 5:
                ref, cls, conf, latency = struct.unpack(">BBBH", payload)
                print(f"[EVENT] seq={ref} class={cls} conf={conf}% latency={latency}ms")
                if self.on_event is not None:
                    self.on_event(now, ref, cls, conf, latency)

        # ACK가 필요한 프레임은 동일한 SEQ로 최대 2회 재전송한다.
        for seq, (packet, sent, retries) in list(self.pending.items()):
            if now - sent >= 0.3:
                if retries >= 2:
                    print(f"[UART] ACK TIMEOUT seq={seq}")
                    del self.pending[seq]
                else:
                    self.tx.extend(packet)
                    self.pending[seq] = [packet, now, retries + 1]

        if now - self.last_hb >= 1:
            uptime = int(now - self.start) % 65536
            self.send(0x0E, struct.pack(">H", uptime))
            self.last_hb = now

        if now - self.last_rx_hb >= 3 and not self.link_down:
            self.link_down = True
            print("[UART] HEARTBEAT LOST")

        if self.tx:
            n = self.ser.write(self.tx)
            del self.tx[:n]

    def close(self):
        self.ser.close()
