from contextlib import contextmanager
from dataclasses import dataclass
import fcntl
import math
import os
import threading
import time
from gpiozero import Button
import spidev

ADC_MAX = 4095.0
CENTER_VAL = 2048.0

HIGH_TH = ADC_MAX * 0.90   # 90% 이상 구간 (~3686)
LOW_TH = ADC_MAX * 0.10    # 10% 이하 구간 (~409)

MAX_DIST = CENTER_VAL
ORIGIN_DIST_TH = MAX_DIST * 0.25
DIR_DEADZONE = 300.0
REALTIME_INTERVAL_S = 0.02  # 실시간 데이터 읽기/갱신 최소 간격 (20ms)
SPI_LOCK_PATH = "/tmp/mcp3208_spi0.lock"

DIRECTIONS_8 = [
    "UP", "UP-RIGHT", "RIGHT", "DOWN-RIGHT",
    "DOWN", "DOWN-LEFT", "LEFT", "UP-LEFT"
]


@contextmanager
def _nullcontext():
    yield


class SharedSpiLock:
    """같은 프로세스(스레드) 및 별도 프로세스 간 SPI 버스 동시 접근 방지"""

    _thread_locks: dict[str, threading.Lock] = {}
    _registry_lock = threading.Lock()

    def __init__(self, lock_path: str = SPI_LOCK_PATH):
        self.lock_path = lock_path
        with self._registry_lock:
            if lock_path not in self._thread_locks:
                self._thread_locks[lock_path] = threading.Lock()
            self._tlock = self._thread_locks[lock_path]

    @contextmanager
    def acquire(self):
        with self._tlock:
            os.makedirs(os.path.dirname(self.lock_path), exist_ok=True)
            fd = os.open(self.lock_path, os.O_CREAT | os.O_RDWR, 0o666)
            try:
                fcntl.flock(fd, fcntl.LOCK_EX)
                yield
            finally:
                try:
                    fcntl.flock(fd, fcntl.LOCK_UN)
                finally:
                    os.close(fd)


@dataclass
class RealtimeJoystickData:
    timestamp: float
    raw_x: int
    raw_y: int
    volt_x: float
    volt_y: float
    sw_status: str     # "ON" 또는 "OFF"
    pressed: bool
    hold_s: float      # 현재 홀드 경과 시간 (안 누르면 0.0)
    dir_str: str       # "CENTER" 또는 8방향 문자열
    angle: float
    distance: float
    at_origin: bool


@dataclass
class JoyEvent:
    mode: str
    detail: str
    log_line: str
    raw_x: int
    raw_y: int
    distance: float
    angle: float
    held_s: float
    side: str | None = None


def read_adc(spi, channel, spi_lock: SharedSpiLock | None = None):
    cmd = [6 | (channel >> 2), (channel & 3) << 6, 0]
    ctx = spi_lock.acquire() if spi_lock is not None else _nullcontext()
    with ctx:
        reply = spi.xfer2(cmd)
    return ((reply[1] & 0x0F) << 8) | reply[2]


def calc_vector(raw_x, raw_y):
    cx = raw_x - CENTER_VAL
    cy = raw_y - CENTER_VAL
    distance = math.hypot(cx, cy)

    if distance < DIR_DEADZONE:
        dir_str = "CENTER"
        angle = 0.0
    else:
        angle = math.degrees(math.atan2(cx, cy))
        if angle < 0:
            angle += 360.0
        index = int((angle + 22.5) // 45) % 8
        dir_str = DIRECTIONS_8[index]

    return distance, angle, dir_str


def render_bottom_line(text):
    print(f"\r{text}\033[K", end="", flush=True)


def emit_mode_event(log_line):
    print(f"\r\033[K{log_line}", flush=True)


class JoystickModeDetector:
    def __init__(
        self,
        bus=0,
        device=0,
        speed_hz=1350000,
        button_pin=17,
        debug_status=False,
        sample_interval_s=REALTIME_INTERVAL_S,
        lock_path: str = SPI_LOCK_PATH,
    ):
        self._bus_lock = SharedSpiLock(lock_path)
        self.spi = spidev.SpiDev()
        with self._bus_lock.acquire():
            self.spi.open(bus, device)
            self.spi.max_speed_hz = speed_hz
            self.spi.mode = 0
        self.button = Button(button_pin, pull_up=True)
        self.debug_status = debug_status
        self.sample_interval_s = sample_interval_s

        # 모드 및 스트링 로그 상태
        self.current_mode: str | None = None
        self.last_event: JoyEvent | None = None
        self.last_log: str = ""

        # 버튼 홀드 세션 상태
        self.holding = False
        self.started_at_origin = False
        self.press_start_time = 0.0
        self.hit_x_side = None
        self.last_status_time = 0.0

        # 실시간 원시 데이터 캐시 (20ms 간격 갱신)
        self._last_sample_time: float = float("-inf")
        self.latest_data: RealtimeJoystickData | None = None
        self._sample_realtime(time.monotonic())

    def _resolve_next_mode(self, detected_mode: str, detail: str) -> tuple[str | None, str]:
        """현재 모드(self.current_mode)와 감지된 동작에 따른 최종 전이 모드 결정."""
        cur = self.current_mode

        if detected_mode == "MODE3":
            if cur == "MODE3":
                return "MODE1", f"{detail} (MODE3 재감지 -> MODE1 전환)"
            return "MODE3", detail

        if detected_mode == "MODE2":
            if cur == "MODE3":
                return "MODE2", detail
            return None, f"{detail} [무시: 현재 모드={cur}, MODE3에서만 MODE2 허용]"

        if detected_mode == "MODE1":
            if cur == "MODE0":
                return "MODE1", detail
            return None, f"{detail} [무시: 현재 모드={cur}, MODE0에서만 MODE1 허용]"

        return detected_mode, detail

    def _sample_realtime(self, now: float) -> RealtimeJoystickData:
        raw_x = read_adc(self.spi, 0, self._bus_lock)
        raw_y = read_adc(self.spi, 1, self._bus_lock)
        volt_x = raw_x * 3.3 / 4096.0
        volt_y = raw_y * 3.3 / 4096.0

        pressed = self.button.is_pressed
        sw_status = "ON" if pressed else "OFF"
        hold_s = (now - self.press_start_time) if (pressed and self.holding) else 0.0

        distance, angle, dir_str = calc_vector(raw_x, raw_y)
        at_origin = distance <= ORIGIN_DIST_TH

        data = RealtimeJoystickData(
            timestamp=now,
            raw_x=raw_x,
            raw_y=raw_y,
            volt_x=volt_x,
            volt_y=volt_y,
            sw_status=sw_status,
            pressed=pressed,
            hold_s=hold_s,
            dir_str=dir_str,
            angle=angle,
            distance=distance,
            at_origin=at_origin,
        )
        self.latest_data = data
        self._last_sample_time = now
        return data

    def get_realtime_data(self, now: float | None = None) -> RealtimeJoystickData:
        """20ms 주기로 제한해 최신 실시간 데이터(SW, HOLD, DIR, Angle, Dist 등)를 반환합니다."""
        if now is None:
            now = time.monotonic()
        if self.latest_data is None or (now - self._last_sample_time) >= self.sample_interval_s:
            return self._sample_realtime(now)
        return self.latest_data

    def poll(self, now: float | None = None) -> JoyEvent | None:
        if now is None:
            now = time.monotonic()

        if (now - self._last_sample_time) >= self.sample_interval_s or self.latest_data is None:
            data = self._sample_realtime(now)
        else:
            data = self.latest_data

        raw_x = data.raw_x
        raw_y = data.raw_y
        pressed = data.pressed
        distance = data.distance
        angle = data.angle
        dir_str = data.dir_str
        at_origin = data.at_origin

        event = None

        if pressed and not self.holding:
            self.holding = True
            self.started_at_origin = at_origin
            self.press_start_time = now
            self.hit_x_side = None
            # 누른 직후 프레임의 hold_s(0.0s)를 즉시 반영
            data = self._sample_realtime(now)

        elif pressed and self.holding and self.started_at_origin:
            if raw_x <= LOW_TH:
                self.hit_x_side = "LEFT"
            elif raw_x >= HIGH_TH:
                self.hit_x_side = "RIGHT"

        elif not pressed and self.holding:
            held_duration = now - self.press_start_time
            released_y_down = raw_y <= LOW_TH
            released_y_up = raw_y >= HIGH_TH
            released_at_origin = at_origin

            detected_mode = None
            detail = ""
            metric_str = f"(Y={raw_y}, Dist={distance:.1f}, Angle={angle:5.1f}°)"

            if held_duration >= 1.0 and released_y_down:
                detected_mode = "MODE3"
                detail = "Y 축 아래로 1 초 유지"
            elif self.started_at_origin:
                if released_y_up:
                    detected_mode = "MODE2"
                    detail = "Y 축 위로 밀기"
                elif self.hit_x_side is not None:
                    side_kr = "왼쪽 끝(<=10%)" if self.hit_x_side == "LEFT" else "오른쪽 끝(>=90%)"
                    detected_mode = "MODE4"
                    detail = f"X 축 좌우 [{side_kr}]"
                    metric_str = f"(X={raw_x}, Dist={distance:.1f}, Angle={angle:5.1f}°)"
                elif held_duration >= 2.0 and released_at_origin:
                    detected_mode = "MODE1"
                    detail = "버튼 2 초 이상 길게 누름"
                    metric_str = f"(held={held_duration:.2f}s, Dist={distance:.1f}, Angle={angle:5.1f}°)"
                elif held_duration < 2.0 and released_at_origin:
                    detected_mode = "MODE0"
                    detail = "버튼(SW) 누름"
                    metric_str = f"(held={held_duration:.2f}s, Dist={distance:.1f}, Angle={angle:5.1f}°)"

            if detected_mode is not None:
                next_mode, resolved_detail = self._resolve_next_mode(detected_mode, detail)
                if next_mode is not None:
                    log_line = f"[DETECTED] {next_mode}: {resolved_detail} {metric_str}"
                    event = JoyEvent(
                        mode=next_mode,
                        detail=resolved_detail,
                        log_line=log_line,
                        raw_x=raw_x,
                        raw_y=raw_y,
                        distance=distance,
                        angle=angle,
                        held_s=held_duration,
                        side=self.hit_x_side if next_mode == "MODE4" else None,
                    )
                    self.current_mode = next_mode
                    self.last_event = event
                    self.last_log = log_line

                    if self.debug_status:
                        emit_mode_event(log_line)
                elif self.debug_status:
                    emit_mode_event(f"[IGNORED] {detected_mode}: {resolved_detail}")

            self.holding = False
            self.started_at_origin = False

        if self.debug_status and (now - self.last_status_time >= 0.05):
            self.last_status_time = now
            orig_tag = "ORIG" if at_origin else "MOVE"
            render_bottom_line(
                f"X={raw_x:4d}({data.volt_x:.2f}V) Y={raw_y:4d}({data.volt_y:.2f}V) "
                f"SW={data.sw_status} HOLD:{data.hold_s:4.1f}s DIR={dir_str:<10} "
                f"[{orig_tag} | Angle={angle:5.1f}°, Dist={distance:6.1f}]"
            )

        return event

    def close(self):
        try:
            with self._bus_lock.acquire():
                self.spi.close()
        except Exception:
            pass


def main():
    detector = JoystickModeDetector(debug_status=True, sample_interval_s=0.02)
    print(
        f"조이스틱 MODE0~MODE4 감지 시작 "
        f"(원점 Dist <= {ORIGIN_DIST_TH:.1f} / 샘플링 {detector.sample_interval_s*1000:.0f}ms, Ctrl+C 종료)"
    )
    try:
        while True:
            detector.poll(time.monotonic())
            time.sleep(0.02)
    except KeyboardInterrupt:
        print("\r\033[K종료합니다", flush=True)
    finally:
        detector.close()


if __name__ == "__main__":
    main()