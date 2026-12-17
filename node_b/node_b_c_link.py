from dataclasses import asdict, dataclass
import queue
import struct
import threading
import time
import serial

try:
    from servo_joy_ctrl import ServoJoyController
except ImportError:
    ServoJoyController = None  # type: ignore[assignment,misc]

PORT = "/dev/ttyAMA2"
BAUDRATE = 115200
MSG_STATUS = 0x06
MSG_EVENT = 0x07
MSG_EXT_IMU = 0x20

# -40~40도 서보 각도에 대응하는 pulse_us 허용 범위 (프로젝트 서보 스펙에 맞게 조정)
CAL_PULSE_MIN_US = 1000
CAL_PULSE_MAX_US = 2000

# 0x20 IMU(12바이트: ax, ay, az, gx, gy, gz 각 int16) 물리 단위 환산 계수
IMU_ACCEL_LSB_PER_G = 16384.0    # 예: +-2g -> 16384 LSB/g
IMU_GYRO_LSB_PER_DPS = 131.0     # 예: +-250 dps -> 131 LSB/(deg/s)

DIR_TX = 0
DIR_RX = 1
_DIR_LABELS = {
    DIR_TX: "TX",
    DIR_RX: "RX",
}

GESTURE_NAMES = {0: "idle", 1: "shake", 2: "circle", 3: "tap"}
MODE_STATE_MAP = {
    "MODE_START": 0,
    "MODE0": 0,
    "MODE1": 1,
    "MODE2": 2,
    "MODE3": 3,
    "MODE4": 4,
}

_MSG_NAMES = {
    0x01: "REQ_CLASSIFY",
    0x02: "RESULT",
    0x03: "GESTURE",
    0x04: "CAL_SET",
    0x05: "CAL_COEF",
    0x06: "STATUS",
    0x07: "EVENT",
    0x0E: "HB",
    0x0F: "ACK",
    0x10: "NACK",
    0x20: "IMU_RAW",
}


def _msg_label(msg_type: int) -> str:
    if msg_type in _MSG_NAMES:
        return _MSG_NAMES[msg_type]
    if 0x20 <= msg_type <= 0x2F:
        return f"EXT_0x{msg_type:02X}"
    return f"0x{msg_type:02X}"


def _normalize_dir_code(direction) -> int | None:
    if direction is None:
        return None
    if isinstance(direction, int):
        return direction if direction in (DIR_TX, DIR_RX) else None
    s = str(direction).strip().upper()
    if s in ("0", "TX"):
        return DIR_TX
    if s in ("1", "RX"):
        return DIR_RX
    return None


def mode_to_state(mode_value) -> int:
    """모드 문자열 또는 숫자를 state(uint8)로 변환."""
    if isinstance(mode_value, bool):
        return 1 if mode_value else 0
    if isinstance(mode_value, (int, float)):
        return max(0, min(255, int(mode_value)))
    key = str(mode_value or "").strip().upper()
    if key in MODE_STATE_MAP:
        return MODE_STATE_MAP[key]
    if key.startswith("MODE") and key[4:].isdigit():
        return max(0, min(255, int(key[4:])))
    return 0


def build_status_payload(state: int, angle_deg: float, pot_adc: int) -> bytes:
    """STATUS(0x06) 페이로드 생성: state(uint8) + angle(int8, -40..40) + pot_adc(uint16) = 4 bytes"""
    state_u8 = max(0, min(255, int(state)))
    angle_i8 = max(-40, min(40, int(round(float(angle_deg)))))
    pot_u16 = max(0, min(65535, int(pot_adc)))
    return struct.pack(">BbH", state_u8, angle_i8, pot_u16)


def build_event_payload(ref_seq: int, class_id: int, conf: int, latency_ms: int) -> bytes:
    """EVENT(0x07) 페이로드 생성: ref_seq(uint8) + class_id(uint8) + conf(uint8) + latency_ms(uint16) = 5 bytes"""
    return struct.pack(
        ">BBBH",
        int(ref_seq) & 0xFF,
        int(class_id) & 0xFF,
        max(0, min(100, int(conf))),
        max(0, min(65535, int(latency_ms))),
    )


def parse_imu_0x20_payload(payload: bytes) -> dict:
    """0x20 페이로드(12바이트: ax, ay, az, gx, gy, gz 각 int16)를 raw 및 가공 데이터로 변환."""
    if len(payload) != 12:
        raise ValueError(f"0x20 페이로드 길이는 12바이트여야 합니다 (현재 {len(payload)}B)")

    ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw = struct.unpack(">hhhhhh", payload)
    accel_g = {
        "x": round(ax_raw / IMU_ACCEL_LSB_PER_G, 4),
        "y": round(ay_raw / IMU_ACCEL_LSB_PER_G, 4),
        "z": round(az_raw / IMU_ACCEL_LSB_PER_G, 4),
    }
    gyro_dps = {
        "x": round(gx_raw / IMU_GYRO_LSB_PER_DPS, 3),
        "y": round(gy_raw / IMU_GYRO_LSB_PER_DPS, 3),
        "z": round(gz_raw / IMU_GYRO_LSB_PER_DPS, 3),
    }
    return {
        "ax_raw": ax_raw,
        "ay_raw": ay_raw,
        "az_raw": az_raw,
        "gx_raw": gx_raw,
        "gy_raw": gy_raw,
        "gz_raw": gz_raw,
        "accel_raw": {"x": ax_raw, "y": ay_raw, "z": az_raw},
        "gyro_raw": {"x": gx_raw, "y": gy_raw, "z": gz_raw},
        "accel_g": accel_g,
        "gyro_dps": gyro_dps,
    }


def calc_checksum(body: bytes) -> int:
    return sum(body) & 0xFF


def encode_frame(msg_type: int, seq: int, payload: bytes = b"") -> bytes:
    body = bytes([len(payload) + 2, msg_type & 0xFF, seq & 0xFF]) + payload
    return b"\xAA\x55" + body + bytes([calc_checksum(body)])


def _decode_fields(msg_type: int, payload: bytes) -> dict:
    """메시지 타입별 파싱 결과(JSON 직렬화 가능한 값만 포함)."""
    info: dict = {"raw_hex": payload.hex()}
    if msg_type == 0x01 and len(payload) == 3:
        trigger, light_adc = struct.unpack(">BH", payload)
        info.update({"trigger": trigger, "light_adc": light_adc})
    elif msg_type == 0x02 and len(payload) == 4:
        class_id, conf, infer_ms = struct.unpack(">BBH", payload)
        info.update({"class_id": class_id, "conf": conf, "infer_ms": infer_ms})
    elif msg_type == 0x03 and len(payload) == 2:
        gesture_id, prob = struct.unpack(">BB", payload)
        info.update({
            "gesture_id": gesture_id,
            "gesture_name": GESTURE_NAMES.get(gesture_id, f"unknown({gesture_id})"),
            "prob": prob,
        })
    elif msg_type == 0x04 and len(payload) == 2:
        (pulse_us,) = struct.unpack(">H", payload)
        info.update({"pulse_us": pulse_us})
    elif msg_type == 0x05 and len(payload) == 8:
        slope, intercept = struct.unpack(">ii", payload)
        info.update({"slope": slope, "intercept": intercept})
    elif msg_type == 0x06 and len(payload) == 4:
        state, angle, pot_adc = struct.unpack(">BbH", payload)
        info.update({"state": state, "angle": angle, "pot_adc": pot_adc})
    elif msg_type == 0x07 and len(payload) == 5:
        ref_seq, class_id, conf, latency_ms = struct.unpack(">BBBH", payload)
        info.update({
            "ref_seq": ref_seq,
            "class_id": class_id,
            "conf": conf,
            "conf_pct": conf,
            "latency_ms": latency_ms,
        })
    elif msg_type == 0x0E and len(payload) == 2:
        (uptime_s,) = struct.unpack(">H", payload)
        info.update({"uptime_s": uptime_s})
    elif msg_type in (0x0F, 0x10) and len(payload) == 1:
        info.update({"target_seq": payload[0]})
    elif msg_type == MSG_EXT_IMU and len(payload) == 12:
        info.update(parse_imu_0x20_payload(payload))
    return info


def _copy_record(item: dict | None) -> dict | None:
    if item is None:
        return None
    copied = dict(item)
    copied["fields"] = dict(item.get("fields") or {})
    return copied


@dataclass
class LinkBCSnapshot:
    port: str
    baudrate: int
    link_down: bool
    peer_uptime_s: int | None
    self_uptime_s: int
    gesture_count: int
    rx_frames: int
    tx_frames: int
    checksum_errors: int
    last_tx: str
    last_rx: str
    last_event: dict | None
    last_cal_set: dict | None
    last_cal_coef: dict | None
    last_imu: dict | None


class NodeBReceiver:
    def __init__(
        self,
        port: str = PORT,
        baudrate: int = BAUDRATE,
        *,
        transport=None,
        on_extension=None,
        on_gesture=None,
        servo_ctrl=None,
        gesture_queue_maxsize: int = 256,
    ):
        self.port = port
        self.baudrate = baudrate
        if transport is None:
            transport = serial.Serial(port, baudrate=baudrate, timeout=0, write_timeout=0)
        self.ser = transport
        self.on_extension = on_extension
        self.on_gesture = on_gesture
        self.servo_ctrl = servo_ctrl
        self.gesture_queue: queue.Queue[dict] = queue.Queue(maxsize=gesture_queue_maxsize)
        self._latest_gesture: dict | None = None
        self._latest_imu: dict | None = None
        self.rx = bytearray()
        self.tx = bytearray()
        self.seq = 0
        self.start = time.monotonic()
        self.last_hb = self.start
        self.last_rx_hb = self.start
        self.link_down = False
        self.peer_uptime_s: int | None = None
        self.gesture_count = 0
        self.rx_frames = 0
        self.tx_frames = 0
        self.checksum_errors = 0
        self.last_tx: str = "NONE"
        self.last_rx: str = "NONE"
        self.last_event: dict | None = None
        self.last_cal_set: dict | None = None
        self.last_cal_coef: dict | None = None

        # 0x01~0x10 및 0x20~0x2F 저장소: 방향(0=TX, 1=RX)별로 최근 레코드 보관
        self._slots_01_10: dict[int, dict[int, dict | None]] = {
            t: {DIR_TX: None, DIR_RX: None} for t in range(0x01, 0x11)
        }
        self._slots_20_2f: dict[int, dict[int, dict | None]] = {
            t: {DIR_TX: None, DIR_RX: None} for t in range(0x20, 0x30)
        }
        self._lock = threading.Lock()

    def get_latest_gesture(self) -> dict | None:
        """가장 최근 수신된 제스처 정보({'gesture_id', 'gesture_name', 'prob', 'seq', 'timestamp'}) 반환."""
        with self._lock:
            return dict(self._latest_gesture) if self._latest_gesture else None

    def get_latest_imu(self) -> dict | None:
        """가장 최근 수신된 0x20 IMU 가공 데이터 반환."""
        with self._lock:
            if not self._latest_imu:
                return None
            out = dict(self._latest_imu)
            out["accel_raw"] = dict(self._latest_imu["accel_raw"])
            out["gyro_raw"] = dict(self._latest_imu["gyro_raw"])
            out["accel_g"] = dict(self._latest_imu["accel_g"])
            out["gyro_dps"] = dict(self._latest_imu["gyro_dps"])
            return out

    def pop_gesture(self, block: bool = False, timeout: float | None = None) -> dict | None:
        """수신 큐에서 제스처 이벤트 1건을 꺼냄. 비어 있으면 None 반환."""
        try:
            return self.gesture_queue.get(block=block, timeout=timeout)
        except queue.Empty:
            return None

    def _next_seq(self) -> int:
        s = self.seq
        self.seq = (self.seq + 1) % 256
        return s

    def _store_message(
        self,
        now: float,
        dir_code: int,
        msg_type: int,
        seq: int,
        payload: bytes,
    ) -> dict:
        code = DIR_TX if dir_code == DIR_TX else DIR_RX
        record = {
            "dir": code,              # 0 = TX, 1 = RX
            "dir_label": _DIR_LABELS[code],
            "type": msg_type,
            "type_hex": f"0x{msg_type:02X}",
            "label": _msg_label(msg_type),
            "seq": seq,
            "len": len(payload),
            "fields": _decode_fields(msg_type, payload),
            "timestamp": now,
        }
        with self._lock:
            if 0x01 <= msg_type <= 0x10:
                self._slots_01_10[msg_type][code] = record
            elif 0x20 <= msg_type <= 0x2F:
                self._slots_20_2f[msg_type][code] = record
        return record

    def queue(self, msg_type: int, payload: bytes = b"") -> int:
        now = time.monotonic()
        with self._lock:
            seq = self._next_seq()
            self.tx.extend(encode_frame(msg_type, seq, payload))
            self.tx_frames += 1
            self.last_tx = f"{_msg_label(msg_type)} (seq={seq})"
        self._store_message(now, DIR_TX, msg_type, seq, payload)
        return seq

    def send_status(self, state, angle_deg: float, pot_adc: int) -> int:
        """STATUS(0x06) 프레임 전송: state(uint8), angle(int8: -40..40), pot_adc(uint16)"""
        state_u8 = mode_to_state(state)
        angle_i8 = max(-40, min(40, int(round(float(angle_deg)))))
        pot_u16 = max(0, min(65535, int(pot_adc)))
        payload = build_status_payload(state_u8, angle_i8, pot_u16)
        seq = self.queue(MSG_STATUS, payload)
        with self._lock:
            self.last_tx = f"STATUS (seq={seq}, state={state_u8}, angle={angle_i8}, adc={pot_u16})"
        return seq

    def send_ack(self, ack_seq: int):
        s = self.queue(0x0F, bytes([ack_seq & 0xFF]))
        print(f"  [TX ACK] seq={s} -> ack_seq={ack_seq & 0xFF}")

    def send_nack(self, nack_seq: int):
        s = self.queue(0x10, bytes([nack_seq & 0xFF]))
        print(f"  [TX NACK] seq={s} -> nack_seq={nack_seq & 0xFF}")

    def send_event(
        self,
        ref_seq: int,
        class_id: int,
        conf: int | None = None,
        latency_ms: int = 33,
        *,
        conf_pct: int | None = None,
    ) -> int:
        """EVENT(0x07) 프레임 전송: ref_seq(uint8) + class_id(uint8) + conf(uint8) + latency_ms(uint16)"""
        cls_u8 = int(class_id) & 0xFF
        if cls_u8 in (254, 255):
            return -1

        raw_conf = conf if conf is not None else (conf_pct if conf_pct is not None else 0)
        ref_u8 = int(ref_seq) & 0xFF
        conf_u8 = max(0, min(100, int(raw_conf)))
        lat_u16 = max(0, min(65535, int(latency_ms)))

        payload = build_event_payload(ref_u8, cls_u8, conf_u8, lat_u16)
        s = self.queue(MSG_EVENT, payload)
        ev = {
            "ref_seq": ref_u8,
            "class_id": cls_u8,
            "conf": conf_u8,
            "conf_pct": conf_u8,
            "latency_ms": lat_u16,
            "timestamp": time.monotonic(),
        }
        with self._lock:
            self.last_event = ev
            self.last_tx = (
                f"EVENT (seq={s}, ref_seq={ref_u8}, class={cls_u8}, "
                f"conf={conf_u8}%, latency={lat_u16}ms)"
            )
        print(
            f"  [TX EVENT] seq={s} ref_seq={ref_u8} class={cls_u8} "
            f"conf={conf_u8}% latency={lat_u16}ms"
        )
        return s

    def send_extension(self, ext_msg_type: int, payload: bytes = b"") -> int:
        if not (0x20 <= ext_msg_type <= 0x2F):
            raise ValueError("확장 메시지 타입은 0x20~0x2F 범위여야 합니다.")
        return self.queue(ext_msg_type, payload)

    def get_message(self, msg_type: int, direction=None) -> dict | None:
        """0x01~0x10 또는 0x20~0x2F의 최근 레코드 반환(direction: 0=TX, 1=RX, None=더 최근)."""
        dir_code = _normalize_dir_code(direction)
        with self._lock:
            if 0x01 <= msg_type <= 0x10:
                slot = self._slots_01_10.get(msg_type)
            elif 0x20 <= msg_type <= 0x2F:
                slot = self._slots_20_2f.get(msg_type)
            else:
                return None
            if not slot:
                return None
            if dir_code is not None:
                return _copy_record(slot.get(dir_code))

            tx_rec = slot.get(DIR_TX)
            rx_rec = slot.get(DIR_RX)
            if tx_rec and rx_rec:
                chosen = tx_rec if tx_rec["timestamp"] >= rx_rec["timestamp"] else rx_rec
                return _copy_record(chosen)
            return _copy_record(rx_rec or tx_rec)

    def get_range_01_10(self) -> dict[str, dict]:
        """0x01~0x10 전체를 {'latest': ..., 'tx': ..., 'rx': ...} 형태로 반환."""
        with self._lock:
            out = {}
            for t, slot in self._slots_01_10.items():
                tx_c = _copy_record(slot.get(DIR_TX))
                rx_c = _copy_record(slot.get(DIR_RX))
                if tx_c and rx_c:
                    latest = tx_c if tx_c["timestamp"] >= rx_c["timestamp"] else rx_c
                else:
                    latest = rx_c or tx_c
                out[f"0x{t:02X}"] = {
                    "latest": _copy_record(latest),
                    "tx": tx_c,   # dir = 0
                    "rx": rx_c,   # dir = 1
                }
            return out

    def get_range_20_2f(self) -> dict[str, dict]:
        """0x20~0x2F 확장 슬롯 전체를 {'latest': ..., 'tx': ..., 'rx': ...} 형태로 반환."""
        with self._lock:
            out = {}
            for t, slot in self._slots_20_2f.items():
                tx_c = _copy_record(slot.get(DIR_TX))
                rx_c = _copy_record(slot.get(DIR_RX))
                if tx_c and rx_c:
                    latest = tx_c if tx_c["timestamp"] >= rx_c["timestamp"] else rx_c
                else:
                    latest = rx_c or tx_c
                out[f"0x{t:02X}"] = {
                    "latest": _copy_record(latest),
                    "tx": tx_c,   # dir = 0
                    "rx": rx_c,   # dir = 1
                }
            return out

    def _apply_gesture_to_servo(self, gesture_id: int, conf_pct: int, g_name: str, seq: int):
        if self.servo_ctrl is None or gesture_id != 1:
            return
        if not hasattr(self.servo_ctrl, "toggle_mode_2_4"):
            return
        changed = self.servo_ctrl.toggle_mode_2_4(
            reason=f"GESTURE id={gesture_id}({g_name}) prob={conf_pct}% seq={seq}"
        )
        cur_mode = getattr(self.servo_ctrl, "current_mode", "UNKNOWN")
        if changed:
            print(f"[LINK->SERVO] gesture_id=1 수신 -> MODE2/MODE4 전환 예약 (현재={cur_mode})")
        else:
            print(f"[LINK->SERVO] gesture_id=1 수신 -> 모드 유지 (현재={cur_mode})")

    def handle_frame(self, now: float, msg_type: int, seq: int, payload: bytes):
        with self._lock:
            self.rx_frames += 1
            self.last_rx = f"{_msg_label(msg_type)} (seq={seq}, {len(payload)}B)"

        record = self._store_message(now, DIR_RX, msg_type, seq, payload)
        fields = record["fields"]

        if msg_type == 0x03:
            if len(payload) != 2:
                print(f"[WARN] GESTURE(0x03) 길이 오류 seq={seq} len={len(payload)}")
                self.send_nack(seq)
                return

            gesture_id = fields["gesture_id"]
            conf_pct = fields["prob"]
            if gesture_id not in GESTURE_NAMES or not (0 <= conf_pct <= 100):
                print(
                    f"[WARN] GESTURE(0x03) 값 범위 오류 seq={seq} "
                    f"gesture_id={gesture_id} prob={conf_pct}"
                )
                self.send_nack(seq)
                return

            g_name = fields["gesture_name"]
            gesture_data = {
                "gesture_id": gesture_id,
                "gesture_name": g_name,
                "prob": conf_pct,
                "seq": seq,
                "timestamp": now,
            }
            with self._lock:
                self.gesture_count += 1
                cnt = self.gesture_count
                self._latest_gesture = dict(gesture_data)

            if self.gesture_queue.full():
                try:
                    self.gesture_queue.get_nowait()
                except queue.Empty:
                    pass
            try:
                self.gesture_queue.put_nowait(dict(gesture_data))
            except queue.Full:
                pass

            print(
                f"[RX GESTURE #{cnt}] seq={seq} "
                f"gesture_id={gesture_id}, gesture_name={g_name}, prob={conf_pct}"
            )

            self._apply_gesture_to_servo(gesture_id, conf_pct, g_name, seq)

            if self.on_gesture is not None:
                self.on_gesture(gesture_id, conf_pct, g_name, seq, now)

            self.send_ack(seq)

        elif msg_type == 0x04:
            if len(payload) != 2:
                print(f"[WARN] CAL_SET(0x04) 길이 오류 seq={seq} len={len(payload)}")
                self.send_nack(seq)
                return

            pulse_us = fields["pulse_us"]
            if not (CAL_PULSE_MIN_US <= pulse_us <= CAL_PULSE_MAX_US):
                print(
                    f"[WARN] CAL_SET(0x04) pulse_us 범위 오류 seq={seq} "
                    f"pulse_us={pulse_us} (허용: {CAL_PULSE_MIN_US}~{CAL_PULSE_MAX_US}us)"
                )
                self.send_nack(seq)
                return

            cal_set = {
                "seq": seq,
                "pulse_us": pulse_us,
                "timestamp": now,
            }
            with self._lock:
                self.last_cal_set = cal_set
            print(f"[RX CAL_SET] seq={seq} pulse_us={pulse_us}")
            self.send_ack(seq)

        elif msg_type == 0x05:
            if len(payload) != 8:
                print(f"[WARN] CAL_COEF(0x05) 길이 오류 seq={seq} len={len(payload)}")
                self.send_nack(seq)
                return

            slope = fields["slope"]
            intercept = fields["intercept"]
            cal_coef = {
                "seq": seq,
                "slope": slope,
                "intercept": intercept,
                "timestamp": now,
            }
            with self._lock:
                self.last_cal_coef = cal_coef
            print(f"[RX CAL_COEF] seq={seq} slope={slope} intercept={intercept}")
            self.send_ack(seq)

        elif msg_type == MSG_EVENT and len(payload) == 5:
            ev = {
                "ref_seq": fields["ref_seq"],
                "class_id": fields["class_id"],
                "conf": fields["conf"],
                "conf_pct": fields["conf"],
                "latency_ms": fields["latency_ms"],
                "timestamp": now,
            }
            with self._lock:
                self.last_event = ev
            print(
                f"[RX EVENT] ref_seq={ev['ref_seq']} class={ev['class_id']} "
                f"conf={ev['conf']}% latency={ev['latency_ms']}ms"
            )

        elif msg_type == 0x0E and len(payload) == 2:
            uptime = fields["uptime_s"]
            recovered = False
            with self._lock:
                self.last_rx_hb = now
                self.peer_uptime_s = uptime
                if self.link_down:
                    self.link_down = False
                    recovered = True
            if recovered:
                print("[LINK] Node C 연결 복구됨")
            print(f"[RX HB] seq={seq} arduino_uptime={uptime}s (OK)")

        elif msg_type == 0x0F and len(payload) == 1:
            print(f"[RX ACK] seq={seq} ack_seq={fields['target_seq']}")

        elif msg_type == 0x10 and len(payload) == 1:
            print(f"[RX NACK] seq={seq} nack_seq={fields['target_seq']}")

        elif msg_type == MSG_EXT_IMU:
            if len(payload) != 12:
                print(f"[WARN] EXT 0x20(IMU) 길이 오류 seq={seq} len={len(payload)} (기대: 12B)")
                return

            imu_data = {
                "seq": seq,
                "timestamp": now,
                "ax_raw": fields["ax_raw"],
                "ay_raw": fields["ay_raw"],
                "az_raw": fields["az_raw"],
                "gx_raw": fields["gx_raw"],
                "gy_raw": fields["gy_raw"],
                "gz_raw": fields["gz_raw"],
                "accel_raw": dict(fields["accel_raw"]),
                "gyro_raw": dict(fields["gyro_raw"]),
                "accel_g": dict(fields["accel_g"]),
                "gyro_dps": dict(fields["gyro_dps"]),
            }
            with self._lock:
                self._latest_imu = imu_data

            if self.on_extension is not None:
                self.on_extension(now, msg_type, seq, payload)

        elif 0x21 <= msg_type <= 0x2F:
            # 기타 0x21~0x2F 확장 슬롯용: 슬롯 저장 및 콜백 호출
            if self.on_extension is not None:
                self.on_extension(now, msg_type, seq, payload)

    def poll(self, now: float):
        waiting = self.ser.in_waiting
        if waiting:
            self.rx.extend(self.ser.read(waiting))

        while True:
            idx = self.rx.find(b"\xAA\x55")
            if idx < 0:
                del self.rx[:-1]
                break

            del self.rx[:idx]
            if len(self.rx) < 4:
                break

            length, msg_type = self.rx[2], self.rx[3]
            if length < 2:
                del self.rx[0]
                continue

            total = length + 4
            if len(self.rx) < total:
                break

            packet = bytes(self.rx[:total])
            seq = packet[4]
            payload = packet[5:-1]

            if calc_checksum(packet[2:-1]) != packet[-1]:
                with self._lock:
                    self.checksum_errors += 1
                print(f"[WARN] 체크섬 불일치 seq={seq} msg_type=0x{msg_type:02X}")
                self.send_nack(seq)
                del self.rx[0]
                continue

            del self.rx[:total]
            self.handle_frame(now, msg_type, seq, payload)

        if now - self.last_hb >= 1.0:
            uptime = int(now - self.start) % 65536
            self.queue(0x0E, struct.pack(">H", uptime))
            self.last_hb = now

        warn_hb = False
        with self._lock:
            if (now - self.last_rx_hb) >= 3.0 and not self.link_down:
                self.link_down = True
                warn_hb = True
        if warn_hb:
            print("[WARN] Node C 하트비트 미수신 (3s 경과)")

        with self._lock:
            if self.tx:
                written = self.ser.write(self.tx)
                if written:
                    del self.tx[:written]

    def get_snapshot(self) -> dict:
        now = time.monotonic()
        with self._lock:
            snap = LinkBCSnapshot(
                port=self.port,
                baudrate=self.baudrate,
                link_down=self.link_down,
                peer_uptime_s=self.peer_uptime_s,
                self_uptime_s=int(now - self.start) % 65536,
                gesture_count=self.gesture_count,
                rx_frames=self.rx_frames,
                tx_frames=self.tx_frames,
                checksum_errors=self.checksum_errors,
                last_tx=self.last_tx,
                last_rx=self.last_rx,
                last_event=dict(self.last_event) if self.last_event else None,
                last_cal_set=dict(self.last_cal_set) if self.last_cal_set else None,
                last_cal_coef=dict(self.last_cal_coef) if self.last_cal_coef else None,
                last_imu=dict(self._latest_imu) if self._latest_imu else None,
            )
            return asdict(snap)

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


def main():
    servo_ctrl = None
    if ServoJoyController is not None:
        servo_ctrl = ServoJoyController()
        servo_ctrl.start_background(print_cli=False)
        print("[INFO] ServoJoyController 백그라운드 시작")

    link = NodeBReceiver(PORT, BAUDRATE, servo_ctrl=servo_ctrl)
    print(f"[INFO] Node B 수신기 시작 -> {PORT} @ {BAUDRATE} (Ctrl+C 종료)")
    try:
        while True:
            link.poll(time.monotonic())
            time.sleep(0.005)
    except KeyboardInterrupt:
        print("\n[INFO] 종료")
    finally:
        link.close()
        if servo_ctrl is not None:
            servo_ctrl.close()


if __name__ == "__main__":
    main()