"""Node C MPU-6050 드라이버 (I²C 버스 1, 주소 0x68)."""
import math
import os
import random
import time

SIM = os.environ.get("AILAB_SIM", "0") == "1"


class MPU6050:
    ADDR = 0x68
    REG_SMPLRT_DIV = 0x19
    REG_CONFIG = 0x1A
    REG_GYRO_CONFIG = 0x1B
    REG_ACCEL_CONFIG = 0x1C
    REG_ACCEL_XOUT_H = 0x3B
    REG_PWR_MGMT_1 = 0x6B
    REG_WHO_AM_I = 0x75
    ACC_LSB = 16384.0   # ±2g
    GYR_LSB = 131.0     # ±250 °/s

    def __init__(self, bus=1, addr=ADDR):
        self.addr = addr
        self._t0 = time.perf_counter()
        self.sim_mode = "flat"            # 시뮬레이션 상태(자세/동작 이름)
        self._sim_t = 0.0                 # 시뮬레이션 가상 시계 [s]
        self.sim_dt = 0.02                # read() 1회당 가상 시간 증가 (50Hz)
        if SIM:
            self.bus = None
            return
        from smbus2 import SMBus
        self.bus = SMBus(bus)             # /dev/i2c-1
        who = self.bus.read_byte_data(addr, self.REG_WHO_AM_I)
        if who not in (0x68, 0x71):
            raise RuntimeError(f"MPU-6050 이 아님: WHO_AM_I=0x{who:02X}")
        w = self.bus.write_byte_data
        w(addr, self.REG_PWR_MGMT_1, 0x01)    # SLEEP 해제, PLL(X gyro) 클럭
        w(addr, self.REG_CONFIG, 0x03)        # DLPF 44Hz → 내부 샘플 1kHz
        w(addr, self.REG_SMPLRT_DIV, 19)      # 1kHz/(1+19) = 50Hz
        w(addr, self.REG_GYRO_CONFIG, 0x00)   # ±250 °/s
        w(addr, self.REG_ACCEL_CONFIG, 0x00)  # ±2 g
        time.sleep(0.1)

    @staticmethod
    def _s16(hi, lo):
        v = (hi << 8) | lo
        return v - 65536 if v & 0x8000 else v

    def read(self):
        """(ax, ay, az [g], gx, gy, gz [°/s]) 튜플을 돌려준다."""
        if self.bus is None:
            return self._sim_read()
        d = self.bus.read_i2c_block_data(self.addr, self.REG_ACCEL_XOUT_H, 14)
        ax = self._s16(d[0], d[1]) / self.ACC_LSB
        ay = self._s16(d[2], d[3]) / self.ACC_LSB
        az = self._s16(d[4], d[5]) / self.ACC_LSB
        # d[6], d[7] = 온도 (이번 실습에서는 사용하지 않음)
        gx = self._s16(d[8], d[9]) / self.GYR_LSB
        gy = self._s16(d[10], d[11]) / self.GYR_LSB
        gz = self._s16(d[12], d[13]) / self.GYR_LSB
        return ax, ay, az, gx, gy, gz

    # ---------------- 시뮬레이션 ----------------
    def _sim_read(self):
        self._sim_t += self.sim_dt
        t = self._sim_t
        n = lambda s: random.gauss(0, s)
        m = self.sim_mode
        # (1) 정적 자세 : 중력 벡터의 방향만 다르다
        tilt = {
            "flat":     (0.00, 0.00, 1.00),
            "forward":  (0.64, 0.00, 0.77),
            "backward": (-0.64, 0.00, 0.77),
            "left":     (0.00, 0.64, 0.77),
            "right":    (0.00, -0.64, 0.77),
            "upside":   (0.00, 0.00, -1.00),
        }
        if m in tilt:
            ax, ay, az = tilt[m]
            jitter = random.uniform(-0.08, 0.08)
            return (ax + jitter + n(0.02), ay + n(0.02) - jitter / 2, az + n(0.02),
                    n(0.8), n(0.8), n(0.8))
        # (2) 동작(제스처) : 시간에 따라 변하는 신호
        if m == "idle":
            return (n(0.02), n(0.02), 1 + n(0.02), n(1.0), n(1.0), n(1.0))
        if m == "shake":      # 좌우 흔들기 : x축 가속도 빠른 진동
            f = 4.0 + random.uniform(-0.5, 0.5)
            return (1.2 * math.sin(2 * math.pi * f * t) + n(0.1), n(0.08), 1 + n(0.08),
                    n(15), n(15), 120 * math.cos(2 * math.pi * f * t) + n(10))
        if m == "circle":     # 원 그리기 : x, y 가 90° 위상차
            f = 1.0
            return (0.6 * math.cos(2 * math.pi * f * t) + n(0.05),
                    0.6 * math.sin(2 * math.pi * f * t) + n(0.05), 1 + n(0.05),
                    40 * math.sin(2 * math.pi * f * t) + n(5),
                    40 * math.cos(2 * math.pi * f * t) + n(5), n(5))
        if m == "tap":        # 두드리기 : z축 짧은 충격
            phase = (t * 2.0) % 1.0
            spike = 2.0 if phase < 0.04 else 0.0
            return (n(0.05), n(0.05), 1 + spike + n(0.05), n(3), n(3), n(3))
        return (n(0.02), n(0.02), 1 + n(0.02), n(1), n(1), n(1))

    def close(self):
        if self.bus is not None:
            self.bus.close()
