from contextlib import contextmanager
from dataclasses import asdict, dataclass
import fcntl
import os
import threading
import time
import spidev

try:
    from gpiozero import LED, PWMLED
except ImportError:  # 비-라즈베리파이 환경에서 문법/로직 테스트 시 대비
    LED = None
    PWMLED = None

ADC_MAX = 4095.0
CDS_CHANNEL = 2
SPI_LOCK_PATH = "/tmp/mcp3208_spi0.lock"

RED_LED_PIN = 27
GREEN_PWM_PIN = 18
GREEN_PWM_FREQ_HZ = 1000
RED_BLINK_INTERVAL_S = 0.5

# 초록색 LED PWM 매핑 범위 (밝음 기준=100%, 어두움 기준=15%)
GREEN_PWM_BRIGHT_DUTY = 1.00
GREEN_PWM_DARK_EDGE_DUTY = 0.10

# [분압/PCB 모듈 참고]
# - PCB에 납땜된 조도센서 모듈을 사용하므로 고정저항 값은 별도 추정하지 않고 ADC RAW 기준으로 판정합니다.
# - 어두워질수록 RAW 값이 커지고, 밝아질수록 RAW 값이 작아지는 모듈 특성 기준입니다.
# - 가장 밝을 때 RAW(하한) / 가장 어두울 때 RAW(상한) — 실측값에 맞게 조정하세요.
BRIGHT_RAW_MIN = 600
DARK_RAW_MAX = 3500

# 밝음 판정 임계값 (clamped_raw가 이 값 이하이면 충분히 밝음 -> GLED_BRT 100%)
BRIGHT_RAW_THRESHOLD = 1200

# 어두움 경고 임계값 (clamped_raw가 이 값 이상이면 기준보다 어두움 -> RLED_BRT "ON" 점멸)
DARK_RAW_THRESHOLD = 2800


def format_cds_line(
    raw: int,
    clamped_raw: int,
    voltage: float,
    bright_ratio: float,
    gled_brt: float,
    rled_brt: str,
    light_state: str,
) -> str:
    return (
        f"RAW={raw:4d}(rng:{clamped_raw:4d}) "
        f"{voltage:4.2f}V BRT={bright_ratio:5.1f}% "
        f"GLED_BRT={gled_brt:5.1f}% RLED_BRT={rled_brt:3s} | {light_state}"
    )


@dataclass
class CdsStatus:
    raw: int
    clamped_raw: int
    voltage: float
    bright_ratio: float
    gled_brt: float        # 초록색 LED PWM 퍼센트 (0.0 ~ 100.0)
    rled_brt: str          # 적색 LED 상태 ("ON" 또는 "OFF")
    is_bright: bool
    is_dark: bool
    light_state: str       # "BRIGHT", "NORMAL", "LOW_LIGHT"
    red_led_on: bool
    green_pwm_duty: float  # 0.0 ~ 1.0
    yellow_led_on: bool    # 기존 호환용
    status_line: str
    req_classify_payload: dict

    def to_dict(self) -> dict:
        return asdict(self)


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


class CdsLightMonitor:
    def __init__(
        self,
        bus: int = 0,
        device: int = 0,
        channel: int = CDS_CHANNEL,
        vref: float = 3.3,
        bright_raw_min: int = BRIGHT_RAW_MIN,
        dark_raw_max: int = DARK_RAW_MAX,
        bright_threshold: int = BRIGHT_RAW_THRESHOLD,
        dark_threshold: int = DARK_RAW_THRESHOLD,
        red_pin: int = RED_LED_PIN,
        green_pwm_pin: int = GREEN_PWM_PIN,
        green_pwm_freq: int = GREEN_PWM_FREQ_HZ,
        blink_interval_s: float = RED_BLINK_INTERVAL_S,
        max_speed_hz: int = 1_000_000,
        lock_path: str = SPI_LOCK_PATH,
        enable_gpio: bool = True,
    ):
        if dark_raw_max <= bright_raw_min:
            raise ValueError("dark_raw_max는 bright_raw_min보다 커야 합니다.")
        if bright_threshold >= dark_threshold:
            raise ValueError("bright_threshold는 dark_threshold보다 작아야 합니다.")

        self.channel = channel
        self.vref = vref
        self.bright_raw_min = bright_raw_min
        self.dark_raw_max = dark_raw_max
        self.bright_threshold = bright_threshold
        self.dark_threshold = dark_threshold
        self.blink_interval_s = blink_interval_s
        self._bus_lock = SharedSpiLock(lock_path)
        self._state_lock = threading.Lock()
        self._latest: CdsStatus | None = None

        self.red_led = None
        self.green_pwm = None
        if enable_gpio and LED is not None and PWMLED is not None:
            self.red_led = LED(red_pin)
            self.green_pwm = PWMLED(green_pwm_pin, frequency=green_pwm_freq)

        self.spi = spidev.SpiDev()
        with self._bus_lock.acquire():
            self.spi.open(bus, device)
            self.spi.max_speed_hz = max_speed_hz
            self.spi.mode = 0

    def read_adc_raw(self) -> int:
        cmd = [6 | (self.channel >> 2), (self.channel & 3) << 6, 0]
        with self._bus_lock.acquire():
            reply = self.spi.xfer2(cmd)
        return ((reply[1] & 0x0F) << 8) | reply[2]

    def _calc_green_pwm_duty(self, clamped_raw: int, is_bright: bool, is_dark: bool) -> float:
        if is_dark:
            return 0.0
        if is_bright or clamped_raw <= self.bright_threshold:
            return GREEN_PWM_BRIGHT_DUTY
        if clamped_raw >= self.dark_threshold:
            return GREEN_PWM_DARK_EDGE_DUTY

        # bright_threshold(100%) -> dark_threshold(15%) 선형 보간
        ratio = (clamped_raw - self.bright_threshold) / float(
            self.dark_threshold - self.bright_threshold
        )
        duty = GREEN_PWM_BRIGHT_DUTY - ratio * (
            GREEN_PWM_BRIGHT_DUTY - GREEN_PWM_DARK_EDGE_DUTY
        )
        return max(GREEN_PWM_DARK_EDGE_DUTY, min(GREEN_PWM_BRIGHT_DUTY, duty))

    def _apply_led_outputs(self, red_led_on: bool, green_duty: float):
        if self.red_led is not None:
            if red_led_on:
                self.red_led.on()
            else:
                self.red_led.off()

        if self.green_pwm is not None:
            self.green_pwm.value = max(0.0, min(1.0, green_duty))

    def poll(self, now: float | None = None) -> CdsStatus:
        if now is None:
            now = time.monotonic()

        raw = self.read_adc_raw()
        clamped_raw = max(self.bright_raw_min, min(self.dark_raw_max, raw))
        voltage = (raw / ADC_MAX) * self.vref

        # RAW가 작을수록 밝고(100%), 클수록 어두움(0%)
        span = float(self.dark_raw_max - self.bright_raw_min)
        bright_ratio = (1.0 - (clamped_raw - self.bright_raw_min) / span) * 100.0
        bright_ratio = max(0.0, min(100.0, bright_ratio))

        is_bright = clamped_raw <= self.bright_threshold
        is_dark = clamped_raw >= self.dark_threshold

        if is_dark:
            light_state = "LOW_LIGHT"
            red_led_on = (int(now / self.blink_interval_s) % 2) == 0
        else:
            light_state = "BRIGHT" if is_bright else "NORMAL"
            red_led_on = False

        green_pwm_duty = self._calc_green_pwm_duty(
            clamped_raw=clamped_raw,
            is_bright=is_bright,
            is_dark=is_dark,
        )
        gled_brt = round(green_pwm_duty * 100.0, 1)
        rled_brt = "ON" if red_led_on else "OFF"

        self._apply_led_outputs(red_led_on=red_led_on, green_duty=green_pwm_duty)

        status_line = format_cds_line(
            raw=raw,
            clamped_raw=clamped_raw,
            voltage=voltage,
            bright_ratio=bright_ratio,
            gled_brt=gled_brt,
            rled_brt=rled_brt,
            light_state=light_state,
        )

        payload = {
            "type": "REQ_CLASSIFY",
            "cds_raw": clamped_raw,
            "cds_voltage": round(voltage, 3),
            "bright_ratio": round(bright_ratio, 1),
            "rled_brt": rled_brt,
            "warning": "LOW_LIGHT" if is_dark else "OK",
            "red_led_on": red_led_on,
            "status_line": status_line,
        }

        status = CdsStatus(
            raw=raw,
            clamped_raw=clamped_raw,
            voltage=voltage,
            bright_ratio=bright_ratio,
            gled_brt=gled_brt,
            rled_brt=rled_brt,
            is_bright=is_bright,
            is_dark=is_dark,
            light_state=light_state,
            red_led_on=red_led_on,
            green_pwm_duty=green_pwm_duty,
            yellow_led_on=red_led_on,
            status_line=status_line,
            req_classify_payload=payload,
        )
        with self._state_lock:
            self._latest = status
        return status

    def get_snapshot(self) -> dict | None:
        with self._state_lock:
            return self._latest.to_dict() if self._latest is not None else None

    def close(self):
        try:
            self._apply_led_outputs(red_led_on=False, green_duty=0.0)
        except Exception:
            pass
        if self.red_led is not None:
            try:
                self.red_led.close()
            except Exception:
                pass
        if self.green_pwm is not None:
            try:
                self.green_pwm.close()
            except Exception:
                pass
        try:
            with self._bus_lock.acquire():
                self.spi.close()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()


def main():
    print(
        f"CH{CDS_CHANNEL} 조도센서 모니터 시작 "
        f"[범위 {BRIGHT_RAW_MIN}(밝음)~{DARK_RAW_MAX}(어두움) | "
        f"밝음<={BRIGHT_RAW_THRESHOLD}(GLED_BRT 100%), 어두움>={DARK_RAW_THRESHOLD}(RLED_BRT ON/OFF 0.5s) | "
        f"RED=GPIO{RED_LED_PIN}, GRN_PWM=GPIO{GREEN_PWM_PIN}({GREEN_PWM_FREQ_HZ}Hz)]"
    )
    with CdsLightMonitor(channel=CDS_CHANNEL) as monitor:
        try:
            while True:
                st = monitor.poll()
                print(f"\rCH{CDS_CHANNEL} {st.status_line}\033[K", end="", flush=True)
                time.sleep(0.05)
        except KeyboardInterrupt:
            print("\n종료합니다.")


if __name__ == "__main__":
    main()