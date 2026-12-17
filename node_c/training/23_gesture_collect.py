"""
23_gesture_collect.py — [2차시 실습 3-①] 동작(제스처) 원시 데이터 수집
=====================================================================
센서를 손에 쥐고 각 동작을 '계속 반복'하는 동안 50Hz 로 6축 데이터를 기록한다.
    idle   : 가만히 들고 있기
    shake  : 좌우로 빠르게 흔들기
    circle : 허공에 큰 원 그리기
    tap    : 책상을 톡톡 두드리기
  $ ./run_node_c.sh --collect --sec 30          # 동작당 30초
결과 : data/gesture_raw.csv  (label, t, ax, ay, az, gx, gy, gz)
"""
import argparse
import csv
import os
import time

from sensors import MPU6050, SIM
from gesture_features import FS

LABELS = ["idle", "shake", "circle", "tap"]

p = argparse.ArgumentParser()
p.add_argument("--sec", type=float, default=30.0)
p.add_argument("--out", default="data/gesture_raw.csv")
a = p.parse_args()

if os.path.exists(a.out):
    p.error(f"기존 파일이 있습니다. --out에 새 경로를 지정하세요. {a.out}")
imu = MPU6050()
rows = []
period = 1.0 / FS
for lab in LABELS:
    if SIM:
        imu.sim_mode = lab
    else:
        input(f"\n▶ '{lab}' 동작 준비 → Enter 후 3초 뒤 {a.sec:.0f}초간 기록 ")
        for c in (3, 2, 1):
            print(f"  {c}...")
            time.sleep(1)
        print("  기록 중! (동작을 계속 반복하세요)")
    n = int(a.sec * FS)
    t0 = time.perf_counter()
    late = 0
    for i in range(n):
        target = t0 + i * period            # 절대 시각 기준 스케줄 → 누적 지연 없음
        if not SIM:
            wait = target - time.perf_counter()
            if wait > 0:
                time.sleep(wait)
            else:
                late += 1
        rows.append([lab, round(i * period, 3), *[round(v, 5) for v in imu.read()]])
    print(f"  {lab:7s}: {n} 샘플 기록 (주기 지연 {late}회)")
imu.close()

os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
with open(a.out, "x", newline="") as f:
    w = csv.writer(f)
    w.writerow(["label", "t", "ax", "ay", "az", "gx", "gy", "gz"])
    w.writerows(rows)
print(f"\n총 {len(rows)}개 샘플 저장 → {a.out}")
