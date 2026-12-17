"""
gesture_features.py — IMU 시계열 → 특징 벡터 (2차시 동작 인식 공용)
===================================================================
윈도우 : 50 샘플(50Hz × 1초) × 6축 (ax, ay, az, gx, gy, gz)
특징   : 축마다 [평균, 표준편차, 최대-최소, 평균 절대 변화량] → 6 × 4 = 24 차원
"""
import numpy as np

FS = 50            # 샘플링 주파수 [Hz]
WIN = 50           # 윈도우 길이 [샘플] = 1초
HOP = 25           # 윈도우 이동 간격 [샘플] = 50% 겹침
AXES = ["ax", "ay", "az", "gx", "gy", "gz"]
FEAT_NAMES = [f"{a}_{f}" for a in AXES for f in ("mean", "std", "ptp", "mad")]


def features(win):
    """win : (50, 6) 배열 → (24,) 특징 벡터"""
    win = np.asarray(win, dtype=float)
    mean = win.mean(axis=0)
    std = win.std(axis=0)
    ptp = win.max(axis=0) - win.min(axis=0)
    mad = np.abs(np.diff(win, axis=0)).mean(axis=0)   # 신호가 얼마나 '빠르게' 변하는가
    return np.stack([mean, std, ptp, mad], axis=1).ravel()


def windows(stream, win=WIN, hop=HOP):
    """연속 신호 (T, 6) → 윈도우 목록 (슬라이딩)"""
    return [stream[s: s + win] for s in range(0, len(stream) - win + 1, hop)]
