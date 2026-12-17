from collections import deque
import threading
import time

try:
    import lgpio
except Exception:
    lgpio = None


class EstopScopeMonitor:
    def __init__(
        self,
        pwm_gpio: int = 22,
        sw_gpio: int = 23,
        chip: int = 4,
        no_signal_timeout: float = 0.5,
        one_period_timeout: float = 0.035,
        mode0_window_s: float = 0.1,
        recovery_valid_cycles: int = 10,
        window_half_us: float = 25_000.0,
        edge_history_max: int = 400,
    ):
        self.pwm_gpio = pwm_gpio
        self.sw_gpio = sw_gpio
        self.chip = chip
        self.no_signal_timeout = no_signal_timeout
        self.one_period_timeout = one_period_timeout
        self.mode0_window_s = mode0_window_s
        self.recovery_valid_cycles = recovery_valid_cycles
        self.window_half_us = window_half_us

        self.duty_center = 7.5
        self.duty_span = 10.0
        self.angle_span = 180.0
        self.angle_min = -40.0
        self.angle_max = 40.0

        self._lock = threading.Lock()
        self._chip_handle = None
        self._pwm_cb = None
        self._sw_cb = None

        now_mono = time.monotonic()
        self._last_rising_ns: int | None = None
        self._high_time_ns: int | None = None
        self._last_valid_seen: float = now_mono
        self._valid_cycle_streak: int = 0
        self._edge_history: deque[tuple[int, int]] = deque(maxlen=edge_history_max)
        self.e_stop: bool = False

        # SW(GPIO23) 뗌 -> GPIO22 E-stop & MODE0(±100ms) 측정 상태
        self._sw_pressed: bool = False
        self._sw_released_at: float | None = None
        self._awaiting_sw_estop: bool = False
        self._estop_detected_at: float | None = None
        self._prev_mode_norm: str | None = None
        self._last_mode0_at: float | None = None

        self.estop_response_ms: float | None = None
        self.sw_to_estop_ms: float | None = None
        self.sw_to_mode0_ms: float | None = None
        self.mode0_offset_ms: float | None = None

        self._latest_scope: dict = {
            "active": False,
            "e_stop": False,
            "estop_response_ms": None,
            "sw_to_estop_ms": None,
            "sw_to_mode0_ms": None,
            "mode0_offset_ms": None,
            "mode0_to_estop_active": False,
            "pulse_us": 0.0,
            "duty_pct": 0.0,
            "angle_deg": 0.0,
            "period_ms": 0.0,
            "initial_level": 0,
            "edges": [],
        }

        self._init_gpio()

    @staticmethod
    def _normalize_mode_name(mode_val) -> str:
        return str(mode_val or "").strip().upper().replace("_", "")

    def _duty_to_angle(self, duty_pct: float) -> float:
        angle = (duty_pct - self.duty_center) * (self.angle_span / self.duty_span)
        return max(self.angle_min, min(self.angle_max, angle))

    def _build_trigger_window(
        self,
        edges_snapshot: list[tuple[int, int]],
    ) -> tuple[int, list[tuple[float, int]]]:
        if len(edges_snapshot) < 2:
            return 0, []

        rising_indices = [i for i, (_, lvl) in enumerate(edges_snapshot) if lvl == 1]
        if not rising_indices:
            return 0, []

        pick_pos = max(0, len(rising_indices) - 3)
        trig_idx = rising_indices[pick_pos]
        trig_ns, _ = edges_snapshot[trig_idx]

        initial_level = 0
        window_edges: list[tuple[float, int]] = []

        for ts_ns, lvl in edges_snapshot:
            rel_us = (ts_ns - trig_ns) / 1_000.0
            if rel_us < -self.window_half_us:
                initial_level = lvl
            elif rel_us <= self.window_half_us:
                window_edges.append((round(rel_us, 2), int(lvl)))

        return initial_level, window_edges

    def _on_pwm_edge(self, chip, gpio, level, timestamp_ns):
        now_mono = time.monotonic()
        with self._lock:
            self._edge_history.append((int(timestamp_ns), int(level)))

            if level == 1:
                if self._last_rising_ns is not None and self._high_time_ns is not None:
                    period_ns = timestamp_ns - self._last_rising_ns
                    if 15_000_000 <= period_ns <= 25_000_000:
                        pulse_us = self._high_time_ns / 1_000.0
                        duty_pct = (self._high_time_ns / period_ns) * 100.0
                        angle_deg = self._duty_to_angle(duty_pct)
                        period_ms = period_ns / 1_000_000.0

                        self._last_valid_seen = now_mono
                        self._valid_cycle_streak += 1
                        if self._valid_cycle_streak >= self.recovery_valid_cycles:
                            self.e_stop = False

                        init_lvl, win_edges = self._build_trigger_window(list(self._edge_history))
                        self._latest_scope.update(
                            {
                                "active": True,
                                "e_stop": self.e_stop,
                                "pulse_us": round(pulse_us, 1),
                                "duty_pct": round(duty_pct, 2),
                                "angle_deg": round(angle_deg, 1),
                                "period_ms": round(period_ms, 2),
                                "initial_level": init_lvl,
                                "edges": win_edges,
                            }
                        )
                    else:
                        self._valid_cycle_streak = 0

                self._last_rising_ns = timestamp_ns
                self._high_time_ns = None

            elif level == 0:
                if self._last_rising_ns is not None:
                    dt_high = timestamp_ns - self._last_rising_ns
                    if dt_high >= 10_000:
                        self._high_time_ns = dt_high

    def _on_sw_edge(self, chip, gpio, level, timestamp_ns):
        now_mono = time.monotonic()
        lvl = int(level)
        with self._lock:
            if lvl == 0:
                self._sw_pressed = True
            elif lvl == 1:
                if self._sw_pressed or self._sw_released_at is None:
                    self._sw_released_at = now_mono
                    self._awaiting_sw_estop = True
                    self._estop_detected_at = None
                    self._sw_pressed = False
                    self._latest_scope["mode0_to_estop_active"] = True

    def _init_gpio(self):
        if lgpio is None:
            print("[WARN] lgpio 미설치: PWM 루프백 모니터 비활성")
            return
        try:
            h = lgpio.gpiochip_open(self.chip)
            lgpio.gpio_claim_alert(h, self.pwm_gpio, lgpio.BOTH_EDGES)
            pwm_cb = lgpio.callback(h, self.pwm_gpio, lgpio.BOTH_EDGES, self._on_pwm_edge)

            sw_cb = None
            try:
                lgpio.gpio_claim_alert(h, self.sw_gpio, lgpio.BOTH_EDGES, lgpio.SET_PULL_UP)
                sw_cb = lgpio.callback(h, self.sw_gpio, lgpio.BOTH_EDGES, self._on_sw_edge)
                print(f"[INFO] SW 모니터 시작 (gpiochip{self.chip}, GPIO {self.sw_gpio})")
            except TypeError:
                try:
                    lgpio.gpio_claim_alert(h, self.sw_gpio, lgpio.BOTH_EDGES)
                    sw_cb = lgpio.callback(h, self.sw_gpio, lgpio.BOTH_EDGES, self._on_sw_edge)
                    print(f"[INFO] SW 모니터 시작 (gpiochip{self.chip}, GPIO {self.sw_gpio})")
                except Exception as sw_err:
                    print(f"[WARN] SW(GPIO {self.sw_gpio}) 초기화 실패: {sw_err}")
            except Exception as sw_err:
                print(f"[WARN] SW(GPIO {self.sw_gpio}) 초기화 실패: {sw_err}")

            self._chip_handle = h
            self._pwm_cb = pwm_cb
            self._sw_cb = sw_cb
            self._last_valid_seen = time.monotonic()
            self._valid_cycle_streak = 0
            self.e_stop = False
            self._latest_scope["e_stop"] = False
            print(f"[INFO] PWM 루프백 모니터 시작 (gpiochip{self.chip}, GPIO {self.pwm_gpio})")
        except Exception as e:
            print(f"[WARN] PWM 루프백 모니터 초기화 실패: {e}")

    def record_mode(self, mode_val, now: float | None = None):
        ts = time.monotonic() if now is None else now
        norm_mode = self._normalize_mode_name(mode_val)
        if not norm_mode:
            return
        with self._lock:
            if self._prev_mode_norm != "MODE0" and norm_mode == "MODE0":
                self._last_mode0_at = ts
            self._prev_mode_norm = norm_mode

    def step(self, now: float | None = None):
        ts = time.monotonic() if now is None else now
        with self._lock:
            elapsed = ts - self._last_valid_seen
            if elapsed >= self.one_period_timeout:
                self._valid_cycle_streak = 0
                self.e_stop = True

            if self._awaiting_sw_estop and self._sw_released_at is not None:
                if self.e_stop and self._estop_detected_at is None:
                    self._estop_detected_at = ts

                if self._estop_detected_at is not None:
                    mode0_in_window = (
                        self._last_mode0_at is not None
                        and abs(self._last_mode0_at - self._estop_detected_at) <= self.mode0_window_s
                    )
                    if mode0_in_window and self._last_mode0_at is not None:
                        calc_offset = round((self._last_mode0_at - self._estop_detected_at) * 1000.0, 2)
                        calc_sw_estop = round(max(0.0, (self._estop_detected_at - self._sw_released_at) * 1000.0), 2)
                        calc_sw_mode0 = round((self._last_mode0_at - self._sw_released_at) * 1000.0, 2)

                        self.sw_to_estop_ms = calc_sw_estop
                        self.sw_to_mode0_ms = calc_sw_mode0
                        self.mode0_offset_ms = calc_offset
                        self.estop_response_ms = calc_sw_estop

                        self._awaiting_sw_estop = False
                        self._estop_detected_at = None
                        self._latest_scope["sw_to_estop_ms"] = self.sw_to_estop_ms
                        self._latest_scope["sw_to_mode0_ms"] = self.sw_to_mode0_ms
                        self._latest_scope["mode0_offset_ms"] = self.mode0_offset_ms
                        self._latest_scope["estop_response_ms"] = self.estop_response_ms
                        self._latest_scope["mode0_to_estop_active"] = False
                        print(
                            f"[SW->E-STOP(MODE0 ±100ms)] GPIO{self.sw_gpio} 뗌 -> MODE0: {self.sw_to_mode0_ms:+.2f} ms, "
                            f"GPIO{self.sw_gpio} 뗌 -> GPIO{self.pwm_gpio} E-stop: {self.sw_to_estop_ms:.2f} ms "
                            f"(MODE0 차이: {self.mode0_offset_ms:+.2f} ms)"
                        )
                    elif (ts - self._estop_detected_at) > self.mode0_window_s:
                        self._awaiting_sw_estop = False
                        self._estop_detected_at = None
                        self._latest_scope["mode0_to_estop_active"] = False

            self._latest_scope["e_stop"] = self.e_stop
            self._latest_scope["estop_response_ms"] = self.estop_response_ms
            self._latest_scope["sw_to_estop_ms"] = self.sw_to_estop_ms
            self._latest_scope["sw_to_mode0_ms"] = self.sw_to_mode0_ms
            self._latest_scope["mode0_offset_ms"] = self.mode0_offset_ms

            if elapsed >= self.no_signal_timeout:
                self._edge_history.clear()
                self._last_rising_ns = None
                self._high_time_ns = None
                self._last_valid_seen = ts
                self._latest_scope.update(
                    {
                        "active": False,
                        "e_stop": self.e_stop,
                        "estop_response_ms": self.estop_response_ms,
                        "sw_to_estop_ms": self.sw_to_estop_ms,
                        "sw_to_mode0_ms": self.sw_to_mode0_ms,
                        "mode0_offset_ms": self.mode0_offset_ms,
                        "pulse_us": 0.0,
                        "duty_pct": 0.0,
                        "angle_deg": 0.0,
                        "period_ms": 0.0,
                        "initial_level": 0,
                        "edges": [],
                    }
                )

    def get_scope_snapshot(self, now: float | None = None) -> dict:
        self.step(now)
        with self._lock:
            return {
                **self._latest_scope,
                "edges": list(self._latest_scope["edges"]),
            }

    def get_state_summary(self, now: float | None = None) -> dict:
        snap = self.get_scope_snapshot(now)
        return {
            "active": snap["active"],
            "e_stop": snap["e_stop"],
            "estop_response_ms": snap["estop_response_ms"],
            "sw_to_estop_ms": snap["sw_to_estop_ms"],
            "sw_to_mode0_ms": snap["sw_to_mode0_ms"],
            "mode0_offset_ms": snap["mode0_offset_ms"],
            "mode0_to_estop_active": snap["mode0_to_estop_active"],
            "pulse_us": snap["pulse_us"],
            "duty_pct": snap["duty_pct"],
            "angle_deg": snap["angle_deg"],
            "period_ms": snap["period_ms"],
        }

    def close(self):
        if self._sw_cb is not None:
            try:
                self._sw_cb.cancel()
            except Exception:
                pass
            self._sw_cb = None
        if self._pwm_cb is not None:
            try:
                self._pwm_cb.cancel()
            except Exception:
                pass
            self._pwm_cb = None
        if self._chip_handle is not None and lgpio is not None:
            try:
                lgpio.gpiochip_close(self._chip_handle)
            except Exception:
                pass
            self._chip_handle = None