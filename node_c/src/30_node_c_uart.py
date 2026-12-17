import argparse
from collections import Counter, deque
from contextlib import ExitStack
import csv
from datetime import datetime
from pathlib import Path
import time
import struct

import numpy as np

from gesture_features import FS, WIN, features
from mlp import MLP
from node_c_stats import OperationStats
from sensors import MPU6050, SIM
from uart_link import UARTLink


NODE_DIR = Path(__file__).resolve().parents[1]
COMMANDS = {"shake": "TOGGLE_MODE", "circle": "SHOW_STATS", "tap": "MARK_ERROR"}


IMU20_PERIOD_S = 0.20  # 5 Hz. 0 disables only the live IMU extension.


def encode_imu20(sample):
    # ax, ay, az (0.001 g), gx, gy, gz (0.01 deg/s), signed big-endian
    return struct.pack(">6h", *(round(v * scale) for v, scale in
                               zip(sample, (1000, 1000, 1000, 100, 100, 100))))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=Path, default=NODE_DIR / "models/gesture_mlp.npz")
    parser.add_argument("--th", type=float, default=0.8)
    parser.add_argument("--cooldown", type=float, default=1.0)
    parser.add_argument("--port", default="/dev/ttyAMA0")
    parser.add_argument("--no-uart", action="store_true", help="27번과 같은 IMU 단독 모드")
    args = parser.parse_args()
    imu20_period = IMU20_PERIOD_S
    next_imu20_sample = 1
    if SIM:
        raise SystemExit("실제 IMU 연결이 필요합니다.")

    net, classes = MLP.load(args.model)
    period = 1.0 / FS
    buf, votes = deque(maxlen=WIN), deque(maxlen=3)
    armed, last_event = True, float("-inf")
    prev = None
    intervals = []
    i = 0

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    log_dir = NODE_DIR / "logs"
    log_dir.mkdir(exist_ok=True)

    try:
        with ExitStack() as stack:
            imu = MPU6050()
            stack.callback(imu.close)
            def logfile(name):
                return stack.enter_context((log_dir / f"{name}_{stamp}.csv").open("x", newline=""))

            sf, ef = logfile("sampling"), logfile("events")
            start = time.monotonic()
            link = None
            if not args.no_uart:
                stats = OperationStats(logfile("classifications"), start)
                link = UARTLink(args.port, on_event=stats.receive_event)
                stack.callback(link.close)
            next_sample = time.monotonic()

            sample_log, event_log = csv.writer(sf), csv.writer(ef)
            sample_log.writerow(["time_s", "dt_ms"])
            event_log.writerow(["time_s", "gesture", "command", "confidence"])
            print("Node C 시작 | Ctrl+C 종료")

            while True:
                wait = next_sample - time.monotonic()
                if wait > 0:
                    time.sleep(wait)
                now = time.monotonic()
                if prev is not None:
                    dt = (now - prev) * 1000
                    intervals.append(dt)
                    sample_log.writerow([now - start, dt])
                prev = now
                next_sample += period

                buf.append(imu.read())
                if link is not None:
                    # One sample per interval. Drop telemetry when UART is backed up.
                    if imu20_period > 0 and i + 1 >= next_imu20_sample:
                        next_imu20_sample = i + 1 + max(1, round(imu20_period * FS))
                        if not link.tx:
                            try:
                                link.send(0x20, encode_imu20(buf[-1]), ack=False)
                            except (ArithmeticError, ValueError, TypeError, struct.error) as exc:
                                print(f"[IMU 0x20] 전송 중지 {exc}")
                                imu20_period = 0
                    link.poll(now)
                i += 1
                if len(buf) < WIN or i % 10:
                    continue

                prob = net.predict_proba(features(np.array(buf)))[0]
                k = int(prob.argmax())
                conf = float(prob[k])
                current = classes[k] if conf >= args.th else "?"
                votes.append(current)
                final, count = Counter(votes).most_common(1)[0]
                if len(votes) < 3 or count < 2:
                    final = "?"
                print(f"{final:8s} confidence={conf:.2f}")

                if final == "idle" and current == "idle":
                    armed = True
                if (armed and final in COMMANDS and current == final
                        and now - last_event >= args.cooldown):
                    command = COMMANDS[final]
                    print(f">>> COMMAND: {command}")
                    if link is not None:
                        link.send_gesture(final, conf)
                        if final == "tap":
                            stats.mark_last_error(now)
                        elif final == "circle":
                            stats.show()
                    event_log.writerow([now - start, final, command, conf])
                    ef.flush()
                    armed = False
                    last_event = now
    except KeyboardInterrupt:
        pass

    if intervals:
        dt = np.array(intervals)
        print("\n샘플링 주기 통계")
        print(f"평균: {dt.mean():.3f} ms")
        print(f"표준편차: {dt.std():.3f} ms")
        print(f"P95: {np.percentile(dt, 95):.3f} ms")
        print(f"실측 주파수: {1000 / dt.mean():.2f} Hz")


if __name__ == "__main__":
    main()
