from dataclasses import asdict, dataclass
import json
import struct
import threading
import time
import serial

PORT = "/dev/ttyAMA0"
BAUDRATE = 115200
MSG_REQ_CLASSIFY = 0x01  # REQ_CLASSIFY 메시지 타입
MSG_STATUS = 0x06        # STATUS 메시지 타입
MSG_EVENT = 0x07         # EVENT 메시지 타입

DIR_TX = 0
DIR_RX = 1
_DIR_LABELS = {
    DIR_TX: "TX",
    DIR_RX: "RX",
}

# 최근 조도/LED 상태 상위 변수
GLED_BRT: float = 0.0
RLED_BRT: str = "OFF"

GESTURE_NAMES = {0: "idle", 1: "shake", 2: "circle", 3: "tap"}
COMMANDS = {1: "TOGGLE_MODE", 2: "SHOW_STATS", 3: "MARK_ERROR"}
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


def calc_checksum(body: bytes) -> int:
    return sum(body) & 0xFF


def encode_frame(msg_type: int, seq: int, payload: bytes = b"") -> bytes:
    frame_len = len(payload) + 2
    if frame_len > 255:
        raise ValueError(f"프레임 길이 초과({frame_len} > 255): payload_len={len(payload)}")
    body = bytes([frame_len, msg_type & 0xFF, seq & 0xFF]) + payload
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
        gesture_id, conf_pct = payload[0], payload[1]
        info.update({
            "gesture_id": gesture_id,
            "gesture_name": GESTURE_NAMES.get(gesture_id, f"unknown({gesture_id})"),
            "conf_pct": conf_pct,
            "cmd": COMMANDS.get(gesture_id, "NONE"),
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
    return info


def build_req_classify_payload(
    cds_status,
    *,
    trigger: int = 1,
    light_adc: int | None = None,
    as_json: bool = False,
) -> bytes:
    """REQ_CLASSIFY(0x01) 페이로드 생성: trigger(uint8) + light_adc(uint16) = 3 bytes"""
    if isinstance(cds_status, dict):
        data = dict(cds_status)
    elif cds_status is not None and hasattr(cds_status, "req_classify_payload"):
        data = dict(cds_status.req_classify_payload)
    elif cds_status is not None:
        data = {}
    else:
        data = {}

    if cds_status is not None:
        if hasattr(cds_status, "gled_brt"):
            data.setdefault("gled_brt", cds_status.gled_brt)
        if hasattr(cds_status, "rled_brt"):
            data.setdefault("rled_brt", cds_status.rled_brt)
        if light_adc is None:
            light_adc = getattr(cds_status, "clamped_raw", None)
            if light_adc is None:
                light_adc = getattr(cds_status, "raw", data.get("cds_raw", 0))

    if light_adc is None:
        light_adc = data.get("cds_raw", 0)

    trig_byte = 0 if int(trigger) == 0 else 1
    adc_u16 = max(0, min(65535, int(light_adc)))

    if as_json:
        out = dict(data)
        out["trigger"] = trig_byte
        out["light_adc"] = adc_u16
        return json.dumps(out, ensure_ascii=False, separators=(",", ":")).encode("utf-8")

    return struct.pack(">BH", trig_byte, adc_u16)


@dataclass
class LinkSnapshot:
    port: str
    baudrate: int
    link_down: bool
    peer_uptime_s: int | None
    self_uptime_s: int
    gesture_count: int
    req_classify_count: int
    rx_frames: int
    tx_frames: int
    checksum_errors: int
    gled_brt: float
    rled_brt: str
    last_tx: str
    last_rx: str
    last_event: dict | None
    last_req_classify: dict | None


def _copy_record(item: dict | None) -> dict | None:
    if item is None:
        return None
    copied = dict(item)
    copied["fields"] = dict(item.get("fields") or {})
    return copied


class NodeABLink:
    def __init__(
        self,
        port: str = PORT,
        baudrate: int = BAUDRATE,
        *,
        on_gesture=None,
        on_event=None,
        on_extension=None,
        transport=None,
    ):
        self.port = port
        self.baudrate = baudrate
        if transport is None:
            transport = serial.Serial(port, baudrate=baudrate, timeout=0, write_timeout=0)
        self.ser = transport
        self.on_gesture = on_gesture
        self.on_event = on_event
        self.on_extension = on_extension

        self.rx = bytearray()
        self.tx = bytearray()
        self.seq = 0
        self.start = time.monotonic()
        self.last_hb = self.start
        self.last_rx_hb = self.start
        self.link_down = False
        self.peer_uptime_s: int | None = None

        self.gesture_count = 0
        self.req_classify_count = 0
        self.rx_frames = 0
        self.tx_frames = 0
        self.checksum_errors = 0
        self.gled_brt: float = 0.0
        self.rled_brt: str = "OFF"
        self.last_tx: str = "NONE"
        self.last_rx: str = "NONE"
        self.last_event: dict | None = None
        self.last_req_classify: dict | None = None

        # 0x01~0x10 및 0x20~0x2F 저장소: 방향(0=TX, 1=RX)별로 최근 레코드 보관
        self._slots_01_10: dict[int, dict[int, dict | None]] = {
            t: {DIR_TX: None, DIR_RX: None} for t in range(0x01, 0x11)
        }
        self._slots_20_2f: dict[int, dict[int, dict | None]] = {
            t: {DIR_TX: None, DIR_RX: None} for t in range(0x20, 0x30)
        }
        self._lock = threading.Lock()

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

    def _emit_event(self, now: float, ref_seq: int, class_id: int, conf: int, latency_ms: int) -> dict:
        ev = {
            "ref_seq": int(ref_seq) & 0xFF,
            "class_id": int(class_id) & 0xFF,
            "conf": max(0, min(100, int(conf))),
            "conf_pct": max(0, min(100, int(conf))),
            "latency_ms": max(0, min(65535, int(latency_ms))),
            "timestamp": now,
        }
        with self._lock:
            self.last_event = ev

        if self.on_event is not None:
            try:
                self.on_event(
                    now,
                    ev["ref_seq"],
                    ev["class_id"],
                    ev["conf"],
                    ev["latency_ms"],
                    dict(ev),
                )
            except TypeError:
                self.on_event(
                    now,
                    ev["ref_seq"],
                    ev["class_id"],
                    ev["conf"],
                    ev["latency_ms"],
                )
        return ev

    def get_latest_event(self) -> dict | None:
        """상위(app.py 등)에서 BC로 전달할 최근 EVENT(0x07) 딕셔너리 반환."""
        with self._lock:
            return dict(self.last_event) if self.last_event is not None else None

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

    def send_gesture(self, gesture_id: int, conf_pct: int) -> int:
        payload = bytes([gesture_id & 0xFF, max(0, min(100, int(conf_pct)))])
        return self.queue(0x03, payload)

    def send_event(self, ref_seq: int, class_id: int, conf: int, latency_ms: int) -> int:
        """EVENT(0x07) 프레임 전송: ref_seq(uint8), class_id(uint8), conf(uint8), latency_ms(uint16)"""
        cls_u8 = int(class_id) & 0xFF
        if cls_u8 in (254, 255):
            return -1

        ref_u8 = int(ref_seq) & 0xFF
        conf_u8 = max(0, min(100, int(conf)))
        lat_u16 = max(0, min(65535, int(latency_ms)))
        payload = build_event_payload(ref_u8, cls_u8, conf_u8, lat_u16)
        s = self.queue(MSG_EVENT, payload)
        with self._lock:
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

    def update_led_state(self, gled_brt: float, rled_brt: str):
        global GLED_BRT, RLED_BRT
        with self._lock:
            self.gled_brt = float(gled_brt)
            self.rled_brt = str(rled_brt)
            GLED_BRT = self.gled_brt
            RLED_BRT = self.rled_brt

    def send_req_classify(
        self,
        cds_status,
        *,
        trigger: int = 1,
        light_adc: int | None = None,
        as_json: bool = False,
    ) -> int:
        """REQ_CLASSIFY(0x01) 프레임 전송: trigger(uint8: 0=MODE2/3 CHECK, 1=자동/확장) + light_adc(uint16)"""
        if cds_status is not None and hasattr(cds_status, "gled_brt") and hasattr(cds_status, "rled_brt"):
            self.update_led_state(cds_status.gled_brt, cds_status.rled_brt)

        payload = build_req_classify_payload(
            cds_status,
            trigger=trigger,
            light_adc=light_adc,
            as_json=as_json,
        )
        seq = self.queue(MSG_REQ_CLASSIFY, payload)

        trig_byte = 0 if int(trigger) == 0 else 1
        adc_u16 = max(
            0,
            min(
                65535,
                int(
                    light_adc
                    if light_adc is not None
                    else (
                        getattr(cds_status, "clamped_raw", None)
                        if cds_status is not None and getattr(cds_status, "clamped_raw", None) is not None
                        else (cds_status.get("cds_raw", 0) if isinstance(cds_status, dict) else 0)
                    )
                ),
            ),
        )
        info = (
            dict(cds_status.req_classify_payload)
            if cds_status is not None and hasattr(cds_status, "req_classify_payload")
            else (dict(cds_status) if isinstance(cds_status, dict) else {})
        )
        info["seq"] = seq
        info["trigger"] = trig_byte
        info["light_adc"] = adc_u16
        info["format"] = "json" if as_json else "bin3"
        with self._lock:
            self.req_classify_count += 1
            self.last_req_classify = info
            self.last_tx = f"REQ_CLASSIFY (seq={seq}, trig={trig_byte}, adc={adc_u16}, {len(payload)}B)"
        return seq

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

    def handle_frame(self, now: float, msg_type: int, seq: int, payload: bytes):
        with self._lock:
            self.rx_frames += 1
            self.last_rx = f"{_msg_label(msg_type)} (seq={seq}, {len(payload)}B)"

        record = self._store_message(now, DIR_RX, msg_type, seq, payload)
        fields = record["fields"]

        if msg_type == 0x02 and len(payload) == 4:
            ref_seq = seq & 0xFF
            class_id = int(fields["class_id"]) & 0xFF
            conf = max(0, min(100, int(fields["conf"])))
            latency_ms = max(0, min(65535, int(fields["infer_ms"])))

            print(
                f"[RX RESULT] seq={ref_seq} class={class_id} "
                f"conf={conf}% infer_ms/latency={latency_ms}ms"
            )
            if class_id not in (254, 255):
                self.send_event(
                    ref_seq=ref_seq,
                    class_id=class_id,
                    conf=conf,
                    latency_ms=latency_ms,
                )
                self._emit_event(
                    now=now,
                    ref_seq=ref_seq,
                    class_id=class_id,
                    conf=conf,
                    latency_ms=latency_ms,
                )

        elif msg_type == 0x03 and len(payload) == 2:
            pass

        elif msg_type == MSG_EVENT and len(payload) == 5:
            ref = fields["ref_seq"]
            cls = fields["class_id"]
            conf = fields["conf"]
            latency = fields["latency_ms"]
            self._emit_event(now, ref, cls, conf, latency)
            print(f"[RX EVENT] ref_seq={ref} class={cls} conf={conf}% latency={latency}ms")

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
                print(f"[LINK] {self.port} 상대 노드 연결 복구됨")
            print(f"[RX HB] seq={seq} peer_uptime={uptime}s (OK)")

        elif msg_type == 0x0F and len(payload) == 1:
            print(f"[RX ACK] ack_seq={fields['target_seq']}")

        elif msg_type == 0x10 and len(payload) == 1:
            print(f"[RX NACK] nack_seq={fields['target_seq']}")

        elif msg_type == MSG_REQ_CLASSIFY:
            print(f"[RX REQ_CLASSIFY] seq={seq} len={len(payload)}")
            if self.on_extension is not None:
                self.on_extension(now, msg_type, seq, payload)

        elif 0x20 <= msg_type <= 0x2F:
            # 향후 확장 기능용: 현재는 슬롯에만 저장하고 콜백이 있으면 호출
            print(f"[RX EXT 0x{msg_type:02X}] seq={seq} len={len(payload)}")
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
                print(f"[WARN] 체크섬 불일치 seq={seq}")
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
            print(f"[WARN] {self.port} 상대 노드 하트비트 미수신 (3s 경과)")

        with self._lock:
            if self.tx:
                written = self.ser.write(self.tx)
                if written:
                    del self.tx[:written]

    def get_snapshot(self) -> dict:
        now = time.monotonic()
        with self._lock:
            snap = LinkSnapshot(
                port=self.port,
                baudrate=self.baudrate,
                link_down=self.link_down,
                peer_uptime_s=self.peer_uptime_s,
                self_uptime_s=int(now - self.start) % 65536,
                gesture_count=self.gesture_count,
                req_classify_count=self.req_classify_count,
                rx_frames=self.rx_frames,
                tx_frames=self.tx_frames,
                checksum_errors=self.checksum_errors,
                gled_brt=self.gled_brt,
                rled_brt=self.rled_brt,
                last_tx=self.last_tx,
                last_rx=self.last_rx,
                last_event=dict(self.last_event) if self.last_event else None,
                last_req_classify=dict(self.last_req_classify) if self.last_req_classify else None,
            )
            return asdict(snap)

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


def main():
    link = NodeABLink(PORT, BAUDRATE)
    cds_monitor = None
    try:
        from cds_monitor import CdsLightMonitor
        cds_monitor = CdsLightMonitor()
        print("[INFO] CdsLightMonitor 초기화 성공")
    except Exception as e:
        print(f"[ERROR] CdsLightMonitor 초기화 실패: {e}")

    last_req_tx = 0.0
    last_status_tx = 0.0
    last_dbg = 0.0
    print(f"[INFO] Node A-B UART 링크 시작 -> {PORT} @ {BAUDRATE} (Ctrl+C 종료)")
    try:
        while True:
            now = time.monotonic()
            st = None
            if cds_monitor is not None:
                st = cds_monitor.poll(now)
                link.update_led_state(st.gled_brt, st.rled_brt)

                if (now - last_dbg) >= 1.0:
                    print(
                        f"[CDS] {st.status_line} "
                        f"GLED_BRT={GLED_BRT:.1f}% RLED_BRT={RLED_BRT} is_dark={st.is_dark}"
                    )
                    last_dbg = now

                # 어두울 때(LOW_LIGHT) 0.5초 주기로 REQ_CLASSIFY 전송
                if st.is_dark and (now - last_req_tx) >= 0.5:
                    try:
                        seq = link.send_req_classify(st, as_json=False)
                        print(
                            f"[TX REQ_CLASSIFY] seq={seq} "
                            f"GLED_BRT={GLED_BRT:.1f}% RLED_BRT={RLED_BRT} | {st.status_line}"
                        )
                    except ValueError as e:
                        print(f"[WARN] REQ_CLASSIFY 전송 생략: {e}")
                    last_req_tx = now

            if (now - last_status_tx) >= 0.5:
                adc_val = 0
                if st is not None:
                    adc_val = getattr(st, "clamped_raw", None)
                    if adc_val is None:
                        adc_val = getattr(st, "raw", 0)
                link.send_status("MODE_START", 0.0, adc_val)
                last_status_tx = now

            link.poll(now)
            time.sleep(0.005)
    except KeyboardInterrupt:
        print("\n[INFO] 종료")
    finally:
        if cds_monitor is not None:
            cds_monitor.close()
        link.close()


if __name__ == "__main__":
    main()