"""COM-5 시험용 HEARTBEAT 100개 중 10개에 전송 오류를 재현한다."""

import argparse
import csv
from datetime import datetime
from pathlib import Path
import struct
import time

from uart_link import UARTLink, encode_frame


NODE_DIR = Path(__file__).resolve().parents[1]
FAULTS = ("bit_flip", "byte_loss", "bad_header")


def fixtures():
    for seq in range(100):
        frame = encode_frame(0x0E, seq, struct.pack(">H", seq // 10))
        if seq % 10 != 5:
            yield seq, "clean", frame
            continue
        fault = FAULTS[(seq // 10) % len(FAULTS)]
        if fault == "bit_flip":
            frame = frame[:6] + bytes([frame[6] ^ 1]) + frame[7:]
        elif fault == "byte_loss":
            frame = frame[:-1]
        else:
            frame = bytes([frame[0] ^ 1]) + frame[1:]
        yield seq, fault, frame


class MemorySerial:
    def __init__(self):
        self.received = b""

    @property
    def in_waiting(self):
        return len(self.received)

    def read(self, count):
        data, self.received = self.received[:count], self.received[count:]
        return data

    def write(self, data):
        return len(data)


def simulate(log):
    serial = MemorySerial()
    receiver = UARTLink(transport=serial, clock=lambda: 0.0)
    accepted_clean = accepted_fault = 0
    for seq, fault, frame in fixtures():
        now = (seq + 1) / 10
        serial.received = frame
        receiver.poll(now)
        accepted = receiver.last_rx_hb == now
        accepted_clean += accepted and fault == "clean"
        accepted_fault += accepted and fault != "clean"
        log.writerow(["sim", f"{now:.3f}", "TX", seq, fault, frame.hex(" "), int(accepted)])
    print(f"모의 수신 | 정상 수락 {accepted_clean}/90 | 손상 수락 {accepted_fault}/10")
    return 0 if accepted_clean == 90 and accepted_fault == 0 else 1


def send_to_board(log, port):
    import serial

    with serial.Serial(port, 115200, timeout=0, write_timeout=1) as uart:
        start = time.monotonic()
        for seq, fault, frame in fixtures():
            if uart.write(frame) != len(frame):
                raise OSError(f"SEQ {seq}: 프레임 일부만 전송됨")
            log.writerow(["bench", f"{time.monotonic() - start:.3f}",
                          "TX", seq, fault, frame.hex(" "), ""])
            time.sleep(0.1)
            response = uart.read(uart.in_waiting)
            if response:
                log.writerow(["bench", f"{time.monotonic() - start:.3f}",
                              "RX", "", "", response.hex(" "), ""])
        time.sleep(0.25)
        response = uart.read(uart.in_waiting)
        if response:
            log.writerow(["bench", f"{time.monotonic() - start:.3f}",
                          "RX", "", "", response.hex(" "), ""])
    print("정상 90개와 손상 10개 송신. 수신 판정은 상대 보드 로그에서 확인하세요.")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="팀 결선 시험용 포트. 생략하면 메모리에서 모의 수신")
    parser.add_argument("--report", type=Path, help="새 시험 CSV 경로")
    args = parser.parse_args()
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    report = args.report or NODE_DIR / "logs" / f"uart_fault_{stamp}.csv"
    try:
        report.parent.mkdir(parents=True, exist_ok=True)
        with report.open("x", newline="", encoding="utf-8") as file:
            log = csv.writer(file)
            log.writerow(["mode", "time_s", "direction", "seq", "fault", "frame_hex", "accepted"])
            result = send_to_board(log, args.port) if args.port else simulate(log)
    except (OSError, ImportError) as error:
        parser.exit(1, f"시험 실행 실패: {error}\n")
    print(f"시험 기록: {report}")
    return result


if __name__ == "__main__":
    raise SystemExit(main())
