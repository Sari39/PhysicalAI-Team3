from dataclasses import asdict, dataclass
import threading
import time
from joy_mode import JoystickModeDetector
from rpi_hardware_pwm import HardwarePWM

ADC_MAX = 4095.0
SERVO_MIN_DEG = -40.0
SERVO_MAX_DEG = 40.0

RESULT_ZERO_SETTLE_S = 0.15
RESULT_HOLD_S = 2.0

# 2차원 배열 형태로 (class_id, servo_angle_deg) 짝을 정의 (항목 수 증감 가능)
CLASS_ANGLE_TABLE: list[list[float]] = [
    [0, -40.0],
    [1, -20.0],
    [2, 20.0],
    [3, 40.0],
]


def build_class_angle_map(
    table: list[list[float]],
    min_deg: float = SERVO_MIN_DEG,
    max_deg: float = SERVO_MAX_DEG,
) -> dict[int, float]:
    """(class_id, servo_angle_deg) 2차원 테이블을 안전하게 딕셔너리로 변환."""
    mapping: dict[int, float] = {}
    for row in table:
        if not isinstance(row, (list, tuple)) or len(row) < 2:
            continue
        class_id = int(row[0])
        angle_deg = max(min_deg, min(max_deg, float(row[1])))
        mapping[class_id] = angle_deg
    return mapping


_CLASS_ANGLE_MAP: dict[int, float] = build_class_angle_map(CLASS_ANGLE_TABLE)


def angle_to_duty(angle_deg: float) -> float:
    return (10.0 / 180.0) * angle_deg + 7.5


def x_to_servo_angle(raw_x: int) -> float:
    ratio = max(0.0, min(1.0, raw_x / ADC_MAX))
    return SERVO_MIN_DEG + ratio * (SERVO_MAX_DEG - SERVO_MIN_DEG)


@dataclass
class SystemSnapshot:
    updated_at: float
    pwm_active: bool
    manual_x_active: bool
    servo_angle: float
    duty_cycle: float
    current_mode: str
    last_log: str
    raw_x: int
    raw_y: int
    volt_x: float
    volt_y: float
    sw_status: str
    hold_s: float
    dir_str: str
    joy_angle: float
    joy_distance: float
    at_origin: bool


class ServoJoyController:
    def __init__(self, pwm_channel=1, hz=50, chip=0, sample_interval_s=0.02):
        self.pwm = HardwarePWM(pwm_channel=pwm_channel, hz=hz, chip=chip)
        self.detector = JoystickModeDetector(
            debug_status=False, sample_interval_s=sample_interval_s
        )
        self.sample_interval_s = sample_interval_s

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

        self.current_angle = 0.0
        self.duty_cycle = angle_to_duty(self.current_angle)
        self.pwm.start(self.duty_cycle)
        self.pwm_active = True
        self.manual_x_active = False

        # 프로그램 최초 시작 모드: MODE_START
        self.current_mode = "MODE_START"
        self.last_log = "MODE_START: 시스템 시작"
        self._last_cmd_angle: float | None = None
        self._last_ui_time = 0.0

        # 0x02 RESULT 시퀀스(0도 정렬 -> id 각도 -> 2초 후 0도 복귀) 상태
        self._pending_result_angle: float | None = None
        self._pending_result_meta: tuple[int, int, int] | None = None
        self._result_move_to_target_at: float | None = None
        self._result_return_at: float | None = None

        # 외부 제스처(gesture_id=1)에 의한 MODE2 <-> MODE4 전환 요청 플래그
        self._pending_toggle_2_4: bool = False

        self._snapshot = self._build_snapshot(time.monotonic(), self.detector.get_realtime_data())

    def _build_snapshot(self, now: float, rt) -> SystemSnapshot:
        return SystemSnapshot(
            updated_at=now,
            pwm_active=self.pwm_active,
            manual_x_active=self.manual_x_active,
            servo_angle=round(self.current_angle, 2),
            duty_cycle=round(self.duty_cycle, 2),
            current_mode=self.current_mode,
            last_log=self.last_log,
            raw_x=rt.raw_x,
            raw_y=rt.raw_y,
            volt_x=round(rt.volt_x, 3),
            volt_y=round(rt.volt_y, 3),
            sw_status=rt.sw_status,
            hold_s=round(rt.hold_s, 2),
            dir_str=rt.dir_str,
            joy_angle=round(rt.angle, 1),
            joy_distance=round(rt.distance, 1),
            at_origin=rt.at_origin,
        )

    def _clear_result_sequence_locked(self):
        self._pending_result_angle = None
        self._pending_result_meta = None
        self._result_move_to_target_at = None
        self._result_return_at = None

    def _set_servo_angle_locked(self, target_angle: float):
        clamped = max(SERVO_MIN_DEG, min(SERVO_MAX_DEG, float(target_angle)))
        duty = angle_to_duty(clamped)
        if not self.pwm_active:
            self.pwm.start(duty)
            self.pwm_active = True
        else:
            self.pwm.change_duty_cycle(duty)
        self.current_angle = clamped
        self.duty_cycle = duty
        self._last_cmd_angle = clamped

    def _trigger_mode1(self, reason: str):
        self._clear_result_sequence_locked()
        self._set_servo_angle_locked(0.0)
        self.manual_x_active = False
        self.current_mode = "MODE1"
        self.last_log = f"{reason} -> MODE1 (PWM 활성[분류 대기 중..] / 0.0° 복귀)"
        print(f"\n[SERVO] {self.last_log}")

    def _enter_mode2_locked(self, reason: str):
        self._clear_result_sequence_locked()
        self.manual_x_active = False
        self._set_servo_angle_locked(0.0)
        self.current_mode = "MODE2"
        self.last_log = f"MODE2 -> 0.0° 정렬 및 0x02 RESULT 제어 대기 ({reason})"

    def _enter_mode4_locked(self, reason: str):
        self._clear_result_sequence_locked()
        self.manual_x_active = True
        if not self.pwm_active:
            self.pwm.start(self.duty_cycle)
            self.pwm_active = True
        self.current_mode = "MODE4"
        self.last_log = f"MODE4 -> X축 서보 제어 활성 ({reason})"

    def toggle_mode_2_4(self, reason: str = "GESTURE id=1") -> bool:
        """현재 모드가 MODE2면 MODE4로, MODE4면 MODE2로 전환 예약. 다른 모드는 유지."""
        with self._lock:
            if self.current_mode in ("MODE2", "MODE4"):
                self._pending_toggle_2_4 = True
                return True
            return False

    def _apply_toggle_2_4_locked(self, now: float, rt, print_cli: bool):
        if self.current_mode == "MODE2":
            self._enter_mode4_locked("GESTURE id=1")
            if print_cli:
                print(f"\n[SERVO] {self.last_log}")
        elif self.current_mode == "MODE4":
            self._enter_mode2_locked("GESTURE id=1")
            if print_cli:
                print(f"\n[SERVO] {self.last_log}")
        self._snapshot = self._build_snapshot(now, rt)

    def apply_result_02(self, class_id: int, conf: int = 0, infer_ms: int = 0) -> bool:
        """MODE2 상태일 때 0도 기준 -> id 각도 이동 -> 2초 뒤 0도 복귀 시퀀스 시작."""
        if class_id not in _CLASS_ANGLE_MAP:
            return False

        target_angle = max(SERVO_MIN_DEG, min(SERVO_MAX_DEG, _CLASS_ANGLE_MAP[class_id]))
        now = time.monotonic()

        with self._lock:
            if self.current_mode != "MODE2":
                return False

            self._clear_result_sequence_locked()
            self.manual_x_active = False

            if abs(self.current_angle) >= 0.2:
                self._set_servo_angle_locked(0.0)
                self._pending_result_angle = target_angle
                self._pending_result_meta = (int(class_id), int(conf), int(infer_ms))
                self._result_move_to_target_at = now + RESULT_ZERO_SETTLE_S
                self.last_log = (
                    f"MODE2 0x02(id={class_id}): 0.0° 정렬 -> "
                    f"{target_angle:+.1f}° 이동 예약"
                )
            else:
                self._set_servo_angle_locked(target_angle)
                self._result_return_at = now + RESULT_HOLD_S
                self.last_log = (
                    f"MODE2 0x02(id={class_id}, conf={conf}, infer={infer_ms}ms): "
                    f"{self.current_angle:+.1f}° 이동 (2.0s 후 0.0° 복귀)"
                )

            rt = self.detector.get_realtime_data(now)
            self._snapshot = self._build_snapshot(now, rt)
        return True

    def _process_result_timers_locked(self, now: float):
        if self.current_mode != "MODE2":
            self._clear_result_sequence_locked()
            return

        if (
            self._result_move_to_target_at is not None
            and now >= self._result_move_to_target_at
            and self._pending_result_angle is not None
        ):
            target_angle = self._pending_result_angle
            meta = self._pending_result_meta or (0, 0, 0)
            self._pending_result_angle = None
            self._pending_result_meta = None
            self._result_move_to_target_at = None

            self._set_servo_angle_locked(target_angle)
            self._result_return_at = now + RESULT_HOLD_S
            self.last_log = (
                f"MODE2 0x02(id={meta[0]}, conf={meta[1]}, infer={meta[2]}ms): "
                f"{self.current_angle:+.1f}° 이동 (2.0s 후 0.0° 복귀)"
            )

        elif self._result_return_at is not None and now >= self._result_return_at:
            self._result_return_at = None
            self._set_servo_angle_locked(0.0)
            self.last_log = "MODE2 0x02 완료 -> 2.0s 경과 후 0.0° 복귀"

    def step(self, now: float | None = None, print_cli: bool = True):
        if now is None:
            now = time.monotonic()

        ev = self.detector.poll(now)
        rt = self.detector.get_realtime_data(now)

        with self._lock:
            if self._pending_toggle_2_4:
                self._pending_toggle_2_4 = False
                self._apply_toggle_2_4_locked(now, rt, print_cli=print_cli)

            if ev is not None:
                if print_cli:
                    print(f"\n{ev.log_line}")

                if ev.mode == "MODE0":
                    self._clear_result_sequence_locked()
                    if self.pwm_active:
                        self.pwm.stop()
                        self.pwm_active = False
                    self.manual_x_active = False
                    self._last_cmd_angle = None
                    self.current_mode = "MODE0"
                    self.last_log = f"MODE0 -> PWM 정지 ({ev.detail})"
                    if print_cli:
                        print(f"[SERVO] {self.last_log}")

                elif ev.mode == "MODE1":
                    self._trigger_mode1("MODE1 입력")

                elif ev.mode == "MODE2":
                    self._enter_mode2_locked(ev.detail)
                    if print_cli:
                        print(f"[SERVO] {self.last_log}")

                elif ev.mode == "MODE3":
                    self._clear_result_sequence_locked()
                    self.manual_x_active = False
                    self._last_cmd_angle = None
                    self.current_mode = "MODE3"
                    self.last_log = f"MODE3 -> X축 수동 제어 해제 ({ev.detail})"
                    if print_cli:
                        print(f"[SERVO] {self.last_log}")

                elif ev.mode == "MODE4":
                    self._clear_result_sequence_locked()
                    if self.manual_x_active:
                        self._trigger_mode1("MODE4 중 MODE4 재입력")
                    else:
                        self._enter_mode4_locked(ev.detail)
                        if print_cli:
                            print(f"[SERVO] {self.last_log}")

                else:
                    self._clear_result_sequence_locked()
                    self.manual_x_active = False
                    self.current_mode = ev.mode
                    self.last_log = f"{ev.mode}: {ev.detail} (서보 미사용)"

            self._process_result_timers_locked(now)

            if self.pwm_active and self.manual_x_active and self.current_mode == "MODE4":
                target_angle = x_to_servo_angle(rt.raw_x)
                if self._last_cmd_angle is None or abs(target_angle - self._last_cmd_angle) >= 0.2:
                    self._set_servo_angle_locked(target_angle)

            snap = self._build_snapshot(now, rt)
            self._snapshot = snap
            cur_mode = self.current_mode
            pwm_act = self.pwm_active
            man_x = self.manual_x_active
            cur_ang = self.current_angle

        if print_cli and (now - self._last_ui_time) >= 0.05:
            self._last_ui_time = now
            state_str = "RUN" if pwm_act else "STOP"
            x_ctrl_str = "ON" if (pwm_act and man_x) else "OFF"
            line = (
                f"MODE={cur_mode:<10} PWM={state_str:<4} X_CTRL={x_ctrl_str:<3} "
                f"SERVO={cur_ang:+6.1f}° | "
                f"X={rt.raw_x:4d} SW={rt.sw_status} HOLD:{rt.hold_s:4.1f}s "
                f"DIR={rt.dir_str:<10} [Angle={rt.angle:5.1f}°, Dist={rt.distance:6.1f}]"
            )
            print(f"\r{line}\033[K", end="", flush=True)

        return snap

    def get_snapshot(self) -> dict:
        with self._lock:
            return asdict(self._snapshot)

    def start_background(self, print_cli: bool = False):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()

        def _worker():
            while not self._stop_event.is_set():
                self.step(time.monotonic(), print_cli=print_cli)
                time.sleep(self.sample_interval_s)

        self._thread = threading.Thread(target=_worker, daemon=True)
        self._thread.start()

    def close(self):
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        with self._lock:
            self._clear_result_sequence_locked()
            try:
                if self.pwm_active:
                    self.pwm.stop()
                    self.pwm_active = False
            except Exception:
                pass
        self.detector.close()


def main():
    ctrl = ServoJoyController()
    print("서보 + 조이스틱 제어 시작 (Ctrl+C 종료)")
    try:
        while True:
            ctrl.step(time.monotonic(), print_cli=True)
            time.sleep(0.02)
    except KeyboardInterrupt:
        print("\r\033[K종료합니다", flush=True)
    finally:
        ctrl.close()


if __name__ == "__main__":
    main()