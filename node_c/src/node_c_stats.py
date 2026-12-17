"""Node B의 분류 결과와 Node C의 제스처 정정 기록을 같은 CSV에 남긴다."""

from collections import Counter
import csv
from dataclasses import dataclass


@dataclass(frozen=True)
class ClassificationEvent:
    number: int
    ref_seq: int
    class_id: int
    confidence_pct: int
    latency_ms: int


class OperationStats:
    def __init__(self, file, start):
        self.file = file
        self.writer = csv.writer(file)
        self.writer.writerow([
            "time_s", "kind", "event_no", "ref_seq", "class_id",
            "confidence_pct", "latency_ms",
        ])
        self.file.flush()
        self.start = start
        self.class_counts = Counter()
        self.total = 0
        self.marked = 0
        self.last_event = None
        self.last_marked = False

    def _record(self, now, kind, event):
        self.writer.writerow([
            f"{now - self.start:.6f}", kind, event.number, event.ref_seq,
            event.class_id, event.confidence_pct, event.latency_ms,
        ])
        self.file.flush()

    def receive_event(self, now, ref_seq, class_id, confidence_pct, latency_ms):
        self.total += 1
        self.class_counts[class_id] += 1
        self.last_event = ClassificationEvent(
            self.total, ref_seq, class_id, confidence_pct, latency_ms
        )
        self.last_marked = False
        self._record(now, "EVENT", self.last_event)

    def mark_last_error(self, now):
        if self.last_event is None:
            print("[통계] 오분류 표시할 EVENT가 아직 없습니다.")
            return
        if self.last_marked:
            print(f"[통계] ref_seq={self.last_event.ref_seq}는 이미 표시했습니다.")
            return
        self.last_marked = True
        self.marked += 1
        self._record(now, "MARK_ERROR", self.last_event)
        print(f"[통계] 오분류 표시 ref_seq={self.last_event.ref_seq}")

    def show(self):
        counts = " ".join(
            f"{(f'0x{cls:02X}' if cls >= 0xFE else cls)}:{count}"
            for cls, count in sorted(self.class_counts.items())
        )
        print(f"[통계] 분류 이벤트 {self.total}건 | "
              f"오분류 표시 {self.marked}건 | 클래스별 {counts or '기록 없음'}")
