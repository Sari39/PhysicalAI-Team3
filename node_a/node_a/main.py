import argparse
import csv
import logging
import sys
from datetime import datetime
from pathlib import Path
from time import monotonic, sleep

import cv2
import serial

from inference import Classifier

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from common.uart_protocol import (  # noqa: E402
    EMPTY, HEARTBEAT, HEARTBEAT_DATA, NACK, REQ_CLASSIFY, REQUEST_DATA,
    RESULT, RESULT_DATA, UNKNOWN, FrameReader, encode,
)

CLASS_NAMES = ("plastic_bottle", "can", "paper_cup", "empty")
PHOTO_DIR = ROOT / "logs" / "classify_photos"


def capture_frame(camera):
    # Drop a buffered frame before reading a frame for this request.
    if not camera.grab():
        raise RuntimeError("RealSense camera did not return a frame")
    ok, frame = camera.read()
    if not ok or frame.shape[:2] != (240, 424):
        raise RuntimeError("RealSense frame must be 424x240")
    return frame


class NodeA:
    def __init__(self, port, classify, camera, threshold, class_ids, log):
        self.port = port
        self.classify = classify
        self.camera = camera
        self.threshold = threshold
        self.class_ids = (*class_ids, EMPTY)
        self.log = log
        self.reader = FrameReader()
        self.last_sent_class_id = None
        self.started = monotonic()
        self.next_heartbeat = self.started
        self.heartbeat_seq = 0

    def handle(self, frame):
        if not frame.checksum_ok:
            self.port.write(encode(NACK, frame.seq, bytes((frame.seq,))))
            return
        if frame.kind == REQ_CLASSIFY:
            if len(frame.payload) != REQUEST_DATA.size:
                self.port.write(encode(NACK, frame.seq, bytes((frame.seq,))))
                return
            self.classify_request(frame.seq, *REQUEST_DATA.unpack(frame.payload))

    def classify_request(self, seq, trigger, light_adc):
        try:
            frame = capture_frame(self.camera)
            scores, infer_ms = self.classify(frame)
            index = int(scores.argmax())
            raw_class = CLASS_NAMES[index]
            score = float(scores[index])
            class_id = self.class_ids[index] if score >= self.threshold else UNKNOWN
            confidence = max(0, min(100, round(score * 100)))
            duration = max(0, min(65535, round(infer_ms)))
        except (RuntimeError, ValueError, cv2.error):
            logging.exception("Capture or inference failed for request %d", seq)
            raw_class, class_id, confidence, infer_ms, duration = "", UNKNOWN, 0, 0.0, 0

        self.log.writerow((datetime.now().astimezone().isoformat(timespec="milliseconds"),
                           seq, raw_class, class_id, confidence, f"{infer_ms:.3f}",
                           light_adc, trigger))
        if class_id == self.last_sent_class_id:
            return

        packet = encode(RESULT, seq, RESULT_DATA.pack(class_id, confidence, duration))
        self.port.write(packet)
        self.last_sent_class_id = class_id
        logging.info("REQ seq=%d light=%d -> RESULT id=0x%02X conf=%d%% infer=%.3f ms",
                     seq, light_adc, class_id, confidence, infer_ms)
        if class_id not in (EMPTY, UNKNOWN):
            self.save_photo(frame, seq, raw_class)

    def save_photo(self, frame, seq, raw_class):
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        path = PHOTO_DIR / f"{timestamp}_seq{seq}_{raw_class}.jpg"
        try:
            PHOTO_DIR.mkdir(parents=True, exist_ok=True)
            if not cv2.imwrite(str(path), frame):
                logging.warning("Could not save classification photo: %s", path)
        except (OSError, cv2.error):
            logging.exception("Could not save classification photo: %s", path)

    def poll(self):
        for frame in self.reader.feed(self.port.read(self.port.in_waiting or 1)):
            self.handle(frame)

        now = monotonic()
        if now >= self.next_heartbeat:
            uptime = int(now - self.started) & 0xFFFF
            self.port.write(encode(HEARTBEAT, self.heartbeat_seq, HEARTBEAT_DATA.pack(uptime)))
            self.heartbeat_seq = (self.heartbeat_seq + 1) & 0xFF
            self.next_heartbeat = now + 1.0


def main():
    parser = argparse.ArgumentParser(description="RealSense INT8 UART Node A")
    parser.add_argument("--device", default="/dev/video12")
    parser.add_argument("--port", default="/dev/ttyAMA0")
    parser.add_argument("--model", type=Path, default=ROOT / "models/node_a_v2/sorting_int8.tflite")
    parser.add_argument("--log", type=Path, default=ROOT / "logs/node_a_classify.csv")
    parser.add_argument("--threshold", type=float, default=0.60, help="Provisional UNKNOWN threshold")
    parser.add_argument("--class-ids", type=int, nargs=3, default=(0, 1, 2),
                        metavar=("BOTTLE", "CAN", "CUP"))
    args = parser.parse_args()
    if not 0.0 <= args.threshold <= 1.0:
        parser.error("--threshold must be in [0, 1]")
    if sorted(args.class_ids) != [0, 1, 2]:
        parser.error("--class-ids must be a permutation of 0 1 2")

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    classifier = Classifier(args.model)
    camera = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    try:
        if not camera.isOpened():
            raise RuntimeError(f"Cannot open {args.device}. Stop the camera preview first.")
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 424)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
        camera.set(cv2.CAP_PROP_FPS, 15)
        camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        capture_frame(camera)

        args.log.parent.mkdir(parents=True, exist_ok=True)
        with (
            serial.Serial(args.port, 115200, timeout=0, write_timeout=0.2, exclusive=True) as port,
            args.log.open("a", newline="", encoding="utf-8", buffering=1) as stream,
        ):
            log = csv.writer(stream)
            if stream.tell() == 0:
                log.writerow(("time", "seq", "raw_class", "class_id", "confidence_pct",
                              "infer_ms", "light_adc", "trigger"))
            node = NodeA(port, classifier.predict, camera, args.threshold, args.class_ids, log)
            logging.info("READY: %s at 115200 8N1", args.port)
            while True:
                node.poll()
                sleep(0.005)
    except KeyboardInterrupt:
        pass
    finally:
        camera.release()


if __name__ == "__main__":
    main()
