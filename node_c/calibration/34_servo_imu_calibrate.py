"""Pi 5 GPIO12(PWM0 채널 0) + MPU6050 Z축으로 서보를 실측 보정한다."""

import csv
import math
import sys
import time
from datetime import datetime
from pathlib import Path
from statistics import mean

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from sensors import MPU6050, SIM


CHANNEL = 0
PERIOD_NS = 20_000_000   # 50 Hz
SAMPLE_S = 0.02
TAU_S = 0.5
PULSES = range(1100, 1901, 100)
CENTER = 1500


def wrap(angle):
    return (angle + 180) % 360 - 180


def read_samples(imu, count):
    deadline = time.monotonic()
    for _ in range(count):
        time.sleep(max(0.0, deadline - time.monotonic()))
        sample = imu.read()
        now = time.monotonic()
        yield now, sample
        deadline += SAMPLE_S
        if deadline <= now:
            deadline = now + SAMPLE_S


def get_pwm_chip():
    for chip in Path("/sys/class/pwm").glob("pwmchip*"):
        if chip.resolve().parent.parent.name == "1f00098000.pwm":
            return chip
    raise SystemExit("RP1 PWM0을 찾지 못했습니다. Pi 5의 PWM 설정을 확인하세요.")


def fit_gd(pulses, angles, rate):
    # 입력을 -1~1로 바꿔 기울기와 절편의 경사하강을 안정화한다.
    x = (pulses - CENTER) / 400
    weight = bias = 0.0
    for _ in range(300):
        error = weight * x + bias - angles
        weight -= rate * 2 * np.mean(error * x)
        bias -= rate * 2 * np.mean(error)
    slope = weight / 400
    return slope, bias - slope * CENTER


def calibrate(imu, duty_cycle):
    def move(pulse):
        if not 1100 <= pulse <= 1900:
            raise ValueError(f"보정 범위 밖 펄스 {pulse} µs")
        duty_cycle.write_text(str(pulse * 1000), encoding="ascii")
        time.sleep(0.65)  # 서보가 움직인 뒤 정착을 기다린다.

    print("중앙 1500µs입니다. IMU가 팔과 같이 움직이도록 고정한 뒤 Enter.", flush=True)
    input()
    rest = [s for _, s in read_samples(imu, 100)]
    ax0, ay0, gz_bias = (mean(row[i] for row in rest) for i in (0, 1, 5))
    if math.hypot(ax0, ay0) < 0.2:
        raise SystemExit("IMU X·Y축의 중력 성분이 부족합니다. IMU Z축이 수평인지 확인하세요.")
    zero = math.degrees(math.atan2(-ay0, ax0))

    def angle_at(pulse):
        move(pulse)
        # 정착 후 약 0.5초 동안 필터를 안정화하고 다음 1초(50샘플)를 평균낸다.
        estimates = []
        last = None
        for now, (ax, ay, _, _, _, gz) in read_samples(imu, 75):
            if math.hypot(ax, ay) < 0.2:
                raise SystemExit("측정 중 IMU 장착 방향이 틀어졌습니다.")
            accel = wrap(math.degrees(math.atan2(-ay, ax)) - zero)
            if last is None:
                angle = accel
            else:
                dt = now - last
                predicted = angle + (gz - gz_bias) * dt
                angle = wrap(predicted + dt / (TAU_S + dt) * wrap(accel - predicted))
            estimates.append(angle)
            last = now
        return mean(estimates[-50:])

    preview = [angle_at(pulse) for pulse in (1400, 1600)]
    move(CENTER)
    print(f"예비 확인 1400µs={preview[0]:+.2f}°, 1600µs={preview[1]:+.2f}°")
    if abs(preview[1] - preview[0]) < 3:
        raise SystemExit("예비 각도 변화가 3° 미만입니다. PWM 신호와 IMU 고정을 확인하세요.")
    input("팔과 점퍼선이 걸리지 않으면 Enter로 본 측정 (Ctrl+C로 취소). ")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output = ROOT / "logs" / f"servo_calibration_{stamp}.csv"
    output.parent.mkdir(exist_ok=True)
    print(f"측정 CSV: {output}", flush=True)
    with output.open("x", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["stage", "repeat", "pulse_us", "target_deg", "measured_deg"])
        measured = []
        for repeat in range(1, 4):
            for pulse in PULSES:
                angle = angle_at(pulse)
                measured.append(angle)
                writer.writerow(["fit", repeat, pulse, "", f"{angle:.4f}"])
                file.flush()
                print(f"측정 {repeat}/3 | {pulse}µs | {angle:+.2f}°", flush=True)

        pulses = np.tile(list(PULSES), 3)
        angles = np.array(measured)
        slope, intercept = np.polyfit(pulses, angles, 1)
        print(f"polyfit: slope={slope:+.6f} deg/µs, intercept={intercept:+.4f} deg")
        gd_fits = []
        for rate in (0.005, 0.05, 0.2):
            gd_slope, gd_intercept = fit_gd(pulses, angles, rate)
            rmse = np.sqrt(np.mean((gd_slope * pulses + gd_intercept - angles) ** 2))
            gd_fits.append((rmse, gd_slope, gd_intercept))
            print(f"GD lr={rate:g}: slope={gd_slope:+.6f}, intercept={gd_intercept:+.4f}, fit RMSE={rmse:.3f}°")
        _, slope, intercept = min(gd_fits)
        print(f"적용 계수: slope={slope:+.6f} deg/µs, intercept={intercept:+.4f} deg")
        edge_angles = sorted((slope * 1100 + intercept, slope * 1900 + intercept))
        extent = min(40.0, -edge_angles[0], edge_angles[1])
        if extent < 5:
            raise SystemExit("보정 후 좌우 각도 범위가 좁습니다. CSV와 장착 상태를 확인하세요.")

        directions = math.copysign(1, slope)
        before_errors, after_errors = [], []
        # 기준 모델은 중앙 1500µs·10µs/°, 목표 5개는 별도 구동해 실측한다.
        for fraction in (-0.875, -0.625, -0.125, 0.375, 0.875):
            target = round(fraction * extent, 2)
            before = round(CENTER + directions * 10 * target)
            after = round((target - intercept) / slope)
            for stage, pulse, errors in (("before", before, before_errors),
                                         ("after", after, after_errors)):
                angle = angle_at(pulse)
                errors.append((angle - target) ** 2)
                writer.writerow([stage, "", pulse, f"{target:.2f}", f"{angle:.4f}"])
                file.flush()
            print(f"검증 목표 {target:+.2f}° | 전 {before}µs → 후 {after}µs", flush=True)

        print(f"검증 RMSE: 보정 전 {math.sqrt(mean(before_errors)):.3f}°"
              f" → 보정 후 {math.sqrt(mean(after_errors)):.3f}°")
        move(CENTER)


def main():
    if SIM:
        raise SystemExit("실제 MPU6050이 필요합니다. AILAB_SIM을 해제하세요.")
    chip = get_pwm_chip()
    pwm = chip / f"pwm{CHANNEL}"
    if pwm.exists():
        raise SystemExit("PWM 채널 0이 사용 중입니다. 서보 테스트 프로그램을 먼저 종료하세요.")

    imu = MPU6050()
    try:
        (chip / "export").write_text(str(CHANNEL), encoding="ascii")
        try:
            for _ in range(50):
                if (pwm / "enable").exists():
                    break
                time.sleep(0.02)
            else:
                raise SystemExit("PWM 채널을 열지 못했습니다.")
            (pwm / "period").write_text(str(PERIOD_NS), encoding="ascii")
            (pwm / "duty_cycle").write_text(str(CENTER * 1000), encoding="ascii")
            (pwm / "enable").write_text("1", encoding="ascii")
            calibrate(imu, pwm / "duty_cycle")
        finally:
            try:
                if (pwm / "enable").exists():
                    (pwm / "enable").write_text("0", encoding="ascii")
            finally:
                (chip / "unexport").write_text(str(CHANNEL), encoding="ascii")
    except (KeyboardInterrupt, EOFError):
        print("\n측정을 중단했습니다. 저장한 CSV는 보존됩니다.")
    finally:
        imu.close()


if __name__ == "__main__":
    main()
