import re
import time
from pathlib import Path

BUZZER_BCM_PIN = 19
DEFAULT_BPM = 120
DEFAULT_DUTY = 0.50  # 0.0 ~ 0.5

SONG_DEFAULT_BPM: dict[int, float] = {
    4: 90.0,
    5: 75.0,
    6: 150.0,
    7: 95.0,
}

BASE_DIR = Path(__file__).resolve().parent
BUZZER_DIR = BASE_DIR / "buzzer"


def _strip_c_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\r\n]*", "", text)
    return text


def _extract_int_list(block_text: str) -> list[int]:
    return [int(x) for x in re.findall(r"-?\d+", block_text)]


def load_song_from_txt(song_index: int) -> tuple[list[int], list[int]]:
    txt_path = BUZZER_DIR / f"note{song_index}.txt"
    if not txt_path.exists():
        raise FileNotFoundError(f"파일을 찾을 수 없습니다: {txt_path}")

    raw_content = txt_path.read_text(encoding="utf-8")
    cleaned = _strip_c_comments(raw_content)

    notes_match = re.search(r"notes_\w*\s*\[\s*\]\s*=\s*\{([^}]*)\}", cleaned, re.S)
    delay_match = re.search(r"delay_\w*\s*\[\s*\]\s*=\s*\{([^}]*)\}", cleaned, re.S)

    if notes_match and delay_match:
        notes = _extract_int_list(notes_match.group(1))
        delays = _extract_int_list(delay_match.group(1))
    else:
        braces = re.findall(r"\{([^}]*)\}", cleaned, re.S)
        if len(braces) < 2:
            raise ValueError(f"notes / delay 배열 형식을 찾지 못했습니다: {txt_path}")
        notes = _extract_int_list(braces[0])
        delays = _extract_int_list(braces[1])

    if not notes or len(notes) != len(delays):
        raise ValueError(
            f"notes({len(notes)})와 delay({len(delays)}) 길이가 맞지 않습니다: {txt_path}"
        )

    return notes, delays


def get_song_bpm(song_index: int) -> float:
    return SONG_DEFAULT_BPM.get(song_index, float(DEFAULT_BPM))


def get_note_speeds(song_index: int, note_count: int) -> list[float]:
    speeds = [1.0] * note_count

    if song_index == 4:
        for idx in range(note_count):
            speeds[idx] = 1.0

    return speeds


def get_playlist_for_request(song_index: int) -> list[int]:
    if song_index == 4:
        return [4, 5, 6, 7]
    return [song_index]


class BuzzerPlayer:
    def __init__(self, pin: int = BUZZER_BCM_PIN, duty: float = DEFAULT_DUTY):
        self.pin = pin
        self.duty = max(0.0, min(0.5, duty))
        self._mode = None
        self._pwm = None

        try:
            import RPi.GPIO as GPIO  # type: ignore

            self._gpio = GPIO
            GPIO.setwarnings(False)
            GPIO.setmode(GPIO.BCM)
            GPIO.setup(self.pin, GPIO.OUT)
            self._pwm = GPIO.PWM(self.pin, 440)
            self._pwm.start(0)
            self._mode = "rpi_gpio"
        except ImportError:
            from gpiozero import PWMOutputDevice  # type: ignore

            self._pwm = PWMOutputDevice(self.pin, frequency=440, initial_value=0)
            self._mode = "gpiozero"

    def play_freq(self, freq: int, duration_sec: float) -> None:
        if duration_sec <= 0:
            return

        if freq <= 0 or self.duty <= 0:
            self.stop()
            time.sleep(duration_sec)
            return

        if self._mode == "rpi_gpio":
            self._pwm.ChangeFrequency(freq)
            self._pwm.ChangeDutyCycle(self.duty * 100.0)
        else:
            self._pwm.frequency = freq
            self._pwm.value = self.duty

        time.sleep(duration_sec)
        self.stop()

    def stop(self) -> None:
        if self._mode == "rpi_gpio" and self._pwm is not None:
            self._pwm.ChangeDutyCycle(0)
        elif self._mode == "gpiozero" and self._pwm is not None:
            self._pwm.value = 0

    def close(self) -> None:
        self.stop()
        if self._mode == "rpi_gpio":
            self._pwm.stop()
            self._gpio.cleanup(self.pin)
        elif self._mode == "gpiozero":
            self._pwm.close()


def play_single_song(
    player: BuzzerPlayer,
    song_index: int,
    user_speed: float = 1.0,
) -> None:
    if user_speed <= 0:
        raise ValueError("배속은 0보다 커야 합니다.")

    notes, delays = load_song_from_txt(song_index)
    base_bpm = get_song_bpm(song_index)
    note_speeds = get_note_speeds(song_index, len(notes))

    print(
        f"[재생 시작] note{song_index}.txt "
        f"(음표 {len(notes)}개, 기본 BPM {base_bpm:g}, 사용자 배속 {user_speed}x)"
    )

    try:
        for idx, (freq, note_div) in enumerate(zip(notes, delays)):
            if note_div <= 0:
                note_div = 4

            effective_speed = note_speeds[idx] * user_speed
            if effective_speed <= 0:
                effective_speed = 1.0

            beat_sec = ((60.0 / base_bpm) * (4.0 / note_div)) / effective_speed
            sound_sec = beat_sec * 0.875
            rest_sec = beat_sec - sound_sec

            if freq > 0:
                player.play_freq(freq, sound_sec)
            else:
                player.stop()
                time.sleep(sound_sec)

            if rest_sec > 0:
                player.stop()
                time.sleep(rest_sec)
    finally:
        player.stop()

    print(f"[곡 종료] note{song_index}.txt")


def play_request(
    player: BuzzerPlayer,
    song_index: int,
    user_speed: float = 1.0,
    infinite: bool = False,
) -> None:
    playlist = get_playlist_for_request(song_index)
    loop_count = 0

    try:
        while True:
            loop_count += 1
            if infinite:
                print(f"\n[무한 반복 {loop_count}회차]")

            for idx_in_list, cur_song in enumerate(playlist):
                play_single_song(player, cur_song, user_speed=user_speed)
                if idx_in_list < len(playlist) - 1:
                    time.sleep(0.05)

            if not infinite:
                break
            time.sleep(0.1)

        print("[전체 재생 완료]")
    except KeyboardInterrupt:
        player.stop()
        print("\n[재생 중지] 곡 선택 모드로 돌아갑니다.")


def main() -> None:
    player = BuzzerPlayer(pin=BUZZER_BCM_PIN, duty=DEFAULT_DUTY)
    print(f"기준 폴더: {BUZZER_DIR}")
    print("곡별 기본 BPM -> 4: 90, 5: 75, 6: 150, 7: 95 (기타: 120)")
    print("4번 입력 시 note4 -> note5 -> note6 -> note7 순서로 재생됩니다.")
    print("재생 중 Ctrl+C: 곡 선택 모드로 복귀 | 곡 선택 모드에서 Ctrl+C 또는 q: 프로그램 종료")

    try:
        while True:
            try:
                raw = input("\n곡 번호 [배속] [i] > ").strip()
            except KeyboardInterrupt:
                print("\n[프로그램 종료]")
                break

            if not raw:
                continue
            if raw.lower() in ("q", "quit", "exit"):
                print("[프로그램 종료]")
                break

            parts = raw.split()
            try:
                song_idx = int(parts[0])
                user_speed = float(parts[1]) if len(parts) >= 2 else 1.0
                infinite = False
                if len(parts) >= 3:
                    if parts[2].lower() == "i":
                        infinite = True
                    else:
                        print("세 번째 인자는 무한 반복용 'i'만 지원합니다. (예: 4 1 i)")
                        continue
                if len(parts) > 3:
                    print("인자가 너무 많습니다. 형식: <곡번호> [배속] [i]")
                    continue
            except ValueError:
                print("형식이 올바르지 않습니다. 예: 4 1 또는 4 1 i")
                continue

            try:
                play_request(player, song_idx, user_speed=user_speed, infinite=infinite)
            except FileNotFoundError as e:
                print(e)
            except ValueError as e:
                print(f"데이터 오류: {e}")
    finally:
        player.close()


if __name__ == "__main__":
    main()