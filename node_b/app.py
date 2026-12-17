import atexit
from dataclasses import dataclass
import json
import os
from pathlib import Path
import queue
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from estop_scope_monitor import EstopScopeMonitor
from flask import Flask, jsonify, render_template, request, send_file
from servo_joy_ctrl import ServoJoyController

try:
    from cds_monitor import CdsLightMonitor
except Exception:
    CdsLightMonitor = None

try:
    from node_a_b_link import NodeABLink, PORT as PORT_AB, BAUDRATE as BAUD_AB
except Exception:
    NodeABLink = None
    PORT_AB = "/dev/ttyAMA0"
    BAUD_AB = 115200

try:
    from node_b_c_link import NodeBReceiver, PORT as PORT_BC, BAUDRATE as BAUD_BC
except Exception:
    NodeBReceiver = None
    PORT_BC = "/dev/ttyAMA2"
    BAUD_BC = 115200


IMU_STALE_TIMEOUT_S = 2.0
IMU_ACCEL_LSB_PER_G = 16384.0
IMU_GYRO_LSB_PER_DPS = 131.0

CNN_CLASS_LABELS: dict[int, str] = {
    0: "페트병(bottle)",
    1: "캔(can)",
    2: "종이컵(paper cup)",
}

# Companion receiver server auto-launch settings
IMG_RECV_SERVER_FILENAME = "img_recv_server.py"
IMG_RECV_AUTO_START = True
IMG_RECV_SKIP_IF_ALREADY_RUNNING = True

# Bluetooth RFCOMM photo retrieval settings
BT_SENDER_MAC = "2C:CF:67:80:66:39"  # 보내는 쪽(2022271169-rpi5) 컨트롤러 MAC 주소로 맞추세요
BT_CHANNEL = 4
BT_RETRY_INTERVAL_S = 0.1  # 송신 측 미저장(ER) 응답 시 재시도 간격(초)
BT_RETRY_WINDOW_S = 1.5  # 0x02 수신 시점부터 최대 재시도 허용 시간(초)
BT_SAVE_MODE = 0  # 1: 디스크(Bluetooth_pictures/) 저장, 0: RAM(50개 링 버퍼) 저장
BT_MAX_RAM_PHOTOS = 50
BT_DISK_SAVE_SUBDIR = "Bluetooth_pictures"
BT_RAM_TEMP_DIR_CANDIDATES = [
    Path("/dev/shm") / "bt_photo_temp",
    Path("/tmp") / "bt_photo_temp",
]
BT_LATEST_RAM_FILENAME = "latest.jpg"
BT_IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp", ".gif"}
BT_CLASS_NAMES: dict[int, str] = {
    0: "plastic_bottle",
    1: "can",
    2: "paper_cup",
}

BASE_NAMES = {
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

EXT_NAMES = {
    0x20: "EXT_0x20 | (가속도/자이로)",
}


class _PeerNotReadyError(Exception):
    """송신 측에 아직 해당 이미지가 저장되지 않아 ER을 반환한 경우."""


@dataclass
class _BtPhotoTask:
    keyword: str
    deadline: float
    attempt: int = 1


_proc_lock = threading.Lock()
_img_recv_proc: subprocess.Popen | None = None
_img_recv_started_by_app = False

_stop_event = threading.Event()
_cnn_lock = threading.Lock()
_bt_lock = threading.Lock()
_bt_queue: queue.Queue[_BtPhotoTask] = queue.Queue(maxsize=32)
_bt_inflight_keyword: str | None = None
_last_req_tx = 0.0
_last_status_tx = 0.0
_last_result_02_key = None
_last_event_07_key = None
_latest_cnn_result: dict = {
    "active": False,
    "class_id": None,
    "label": "NONE",
    "confidence": 0.0,
    "inference_ms": 0.0,
    "bt_keyword": None,
    "bt_saved_path": None,
    "bt_photo_matched": False,
    "bt_not_saved": False,
    "bt_error": None,
}
_last_mode23_cnn_result: dict | None = None


def _get_bt_save_mode() -> int:
    with _bt_lock:
        return int(BT_SAVE_MODE)


def _set_bt_save_mode(mode_val: int) -> int:
    global BT_SAVE_MODE
    if mode_val not in (0, 1):
        raise ValueError("BT_SAVE_MODE must be 0 or 1")
    with _bt_lock:
        BT_SAVE_MODE = int(mode_val)
        return BT_SAVE_MODE


def _normalize_mode_name(mode_val) -> str:
    return str(mode_val or "").strip().upper().replace("_", "")


def _is_mode_2_or_3(mode_val) -> bool:
    return _normalize_mode_name(mode_val) in ("MODE2", "MODE3")


def _resolve_img_recv_script() -> Path | None:
    base_dir = Path(__file__).resolve().parent
    candidates = [
        base_dir / IMG_RECV_SERVER_FILENAME,
        base_dir.parent / IMG_RECV_SERVER_FILENAME,
    ]
    for path in candidates:
        if path.is_file():
            return path
    return None


def _is_img_recv_already_running(script_path: Path) -> bool:
    try:
        res = subprocess.run(
            ["pgrep", "-f", str(script_path)],
            capture_output=True,
            text=True,
            check=False,
        )
        my_pid = str(os.getpid())
        pids = [
            line.strip()
            for line in res.stdout.splitlines()
            if line.strip() and line.strip() != my_pid
        ]
        return len(pids) > 0
    except Exception:
        return False


def _start_img_recv_server() -> None:
    global _img_recv_proc, _img_recv_started_by_app
    if not IMG_RECV_AUTO_START:
        return

    with _proc_lock:
        if _img_recv_proc is not None and _img_recv_proc.poll() is None:
            return

        script_path = _resolve_img_recv_script()
        if script_path is None:
            print(f"[WARN] {IMG_RECV_SERVER_FILENAME} 파일을 찾지 못해 자동 실행을 건너뜁니다.", flush=True)
            return

        if IMG_RECV_SKIP_IF_ALREADY_RUNNING and _is_img_recv_already_running(script_path):
            _img_recv_started_by_app = False
            print(f"[INFO] {script_path.name} 이미 실행 중이어서 중복 실행을 건너뜁니다.", flush=True)
            return

        try:
            proc = subprocess.Popen(
                [sys.executable, str(script_path)],
                cwd=str(script_path.parent),
                start_new_session=True,
            )
            _img_recv_proc = proc
            _img_recv_started_by_app = True
            print(f"[AUTO START] {script_path.name} 시작됨 (pid={proc.pid})", flush=True)
        except Exception as exc:
            _img_recv_proc = None
            _img_recv_started_by_app = False
            print(f"[WARN] {script_path.name} 자동 실행 실패: {exc}", flush=True)


def _stop_img_recv_server() -> None:
    global _img_recv_proc, _img_recv_started_by_app
    with _proc_lock:
        proc = _img_recv_proc
        started_by_app = _img_recv_started_by_app
        _img_recv_proc = None
        _img_recv_started_by_app = False

    if proc is None or not started_by_app:
        return
    if proc.poll() is not None:
        return

    try:
        proc.terminate()
        proc.wait(timeout=2.0)
        print(f"[AUTO STOP] img_recv_server.py 종료 완료 (pid={proc.pid})", flush=True)
    except subprocess.TimeoutExpired:
        try:
            proc.kill()
            proc.wait(timeout=1.0)
            print(f"[AUTO KILL] img_recv_server.py 강제 종료 완료 (pid={proc.pid})", flush=True)
        except Exception:
            pass
    except Exception as exc:
        print(f"[WARN] img_recv_server.py 종료 중 오류: {exc}", flush=True)


def _format_cnn_label(class_id: int) -> str:
    return CNN_CLASS_LABELS.get(class_id, f"CLASS_{class_id}")


def _build_bt_keyword(seq_val, class_id: int) -> str:
    class_slug = BT_CLASS_NAMES.get(int(class_id), f"class_{int(class_id)}")
    if seq_val is not None:
        try:
            seq_num = int(seq_val)
            return f"seq{seq_num}_{class_slug}"
        except (TypeError, ValueError):
            pass
    return class_slug


def _get_bt_ram_dir() -> Path:
    for candidate in BT_RAM_TEMP_DIR_CANDIDATES:
        parent = candidate.parent
        if parent.is_dir() and os.access(parent, os.W_OK):
            candidate.mkdir(parents=True, exist_ok=True)
            return candidate
    fallback = Path(__file__).resolve().parent / "temp"
    fallback.mkdir(parents=True, exist_ok=True)
    return fallback


def _atomic_write_bytes(target_path: Path, data: bytes) -> None:
    tmp_path = target_path.parent / f".tmp_{os.getpid()}_{target_path.name}"
    tmp_path.write_bytes(data)
    os.replace(tmp_path, target_path)


def _prune_bt_ram_buffer(ram_dir: Path, max_keep: int) -> list[Path]:
    removed: list[Path] = []
    entries: list[tuple[float, str, Path]] = []
    with os.scandir(ram_dir) as it:
        for entry in it:
            if not entry.is_file():
                continue
            name = entry.name
            if name.startswith(".tmp_") or name == BT_LATEST_RAM_FILENAME:
                continue
            dot_idx = name.rfind(".")
            ext = name[dot_idx:].lower() if dot_idx != -1 else ""
            if ext not in BT_IMAGE_EXTS:
                continue
            st = entry.stat()
            entries.append((st.st_mtime, name, Path(entry.path)))

    overflow = len(entries) - max_keep
    if overflow > 0:
        entries.sort(key=lambda item: (item[0], item[1]))
        for _, _, old_path in entries[:overflow]:
            try:
                old_path.unlink(missing_ok=True)
                removed.append(old_path)
            except OSError:
                pass
    return removed


def _save_bt_image(
    safe_name: str,
    img_data: bytes,
    disk_dir: Path,
    ram_dir: Path,
    save_mode: int | None = None,
) -> str:
    mode = _get_bt_save_mode() if save_mode is None else int(save_mode)
    if mode == 1:
        disk_dir.mkdir(parents=True, exist_ok=True)
        out_path = disk_dir / safe_name
        out_path.write_bytes(img_data)
        return str(out_path)
    if mode == 0:
        ram_dir.mkdir(parents=True, exist_ok=True)
        named_ram_path = ram_dir / safe_name
        latest_ram_path = ram_dir / BT_LATEST_RAM_FILENAME
        _atomic_write_bytes(named_ram_path, img_data)
        _atomic_write_bytes(latest_ram_path, img_data)
        _prune_bt_ram_buffer(ram_dir, BT_MAX_RAM_PHOTOS)
        return str(latest_ram_path)
    raise ValueError(f"Unsupported BT_SAVE_MODE: {mode}")


def _recv_exact(conn: socket.socket, size: int) -> bytes:
    buf = bytearray()
    while len(buf) < size:
        chunk = conn.recv(size - len(buf))
        if not chunk:
            raise ConnectionError("RFCOMM peer disconnected")
        buf.extend(chunk)
    return bytes(buf)


def _fetch_bt_photo_by_keyword(keyword: str) -> str:
    save_mode = _get_bt_save_mode()
    script_dir = Path(__file__).resolve().parent
    disk_dir = script_dir / BT_DISK_SAVE_SUBDIR
    ram_dir = _get_bt_ram_dir() if save_mode == 0 else disk_dir

    client = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    client.settimeout(30.0)
    try:
        client.connect((BT_SENDER_MAC, BT_CHANNEL))
        req_bytes = keyword.encode("utf-8")
        client.sendall(struct.pack("!H", len(req_bytes)) + req_bytes)

        status = _recv_exact(client, 2).decode("ascii", errors="replace")
        if status == "ER":
            err_len = struct.unpack("!H", _recv_exact(client, 2))[0]
            err_msg = _recv_exact(client, err_len).decode("utf-8", errors="replace")
            raise _PeerNotReadyError(err_msg)

        if status != "OK":
            raise RuntimeError(f"BAD_STATUS:{status}")

        name_len, img_len = struct.unpack("!HI", _recv_exact(client, 6))
        raw_name = _recv_exact(client, name_len).decode("utf-8", errors="replace")
        safe_name = Path(raw_name).name
        img_data = _recv_exact(client, img_len)

        return _save_bt_image(safe_name, img_data, disk_dir, ram_dir, save_mode=save_mode)
    finally:
        client.close()


def _resolve_current_bt_photo_path() -> Path | None:
    with _cnn_lock:
        matched = bool(_latest_cnn_result.get("bt_photo_matched"))
        saved_path_str = _latest_cnn_result.get("bt_saved_path")

    if not matched or not saved_path_str:
        return None

    p = Path(saved_path_str)
    if p.is_file():
        return p
    return None


def _backup_cnn_result_locked() -> None:
    global _last_mode23_cnn_result
    if _latest_cnn_result.get("class_id") is not None or _latest_cnn_result.get("bt_saved_path"):
        _last_mode23_cnn_result = dict(_latest_cnn_result)


def _restore_cnn_result_if_needed_locked() -> None:
    global _latest_cnn_result
    if _latest_cnn_result.get("active"):
        return
    if _last_mode23_cnn_result:
        restored = dict(_last_mode23_cnn_result)
        saved_path = restored.get("bt_saved_path")
        restored["active"] = True
        restored["bt_photo_matched"] = bool(saved_path and Path(saved_path).is_file())
        restored["bt_not_saved"] = False
        _latest_cnn_result = restored


def _type_label(msg_type: int) -> str:
    if msg_type in BASE_NAMES:
        return BASE_NAMES[msg_type]
    if msg_type in EXT_NAMES:
        return EXT_NAMES[msg_type]
    if 0x20 <= msg_type <= 0x2F:
        return f"EXT_0x{msg_type:02X}"
    return f"0x{msg_type:02X}"


def _format_fields(fields: dict | None, msg_type: int | None = None) -> str:
    if not fields:
        return "-"
    if msg_type == 0x20 and "accel_g" in fields and "gyro_dps" in fields:
        ag = fields["accel_g"]
        gd = fields["gyro_dps"]
        return (
            f"acc_g=({ag.get('x', 0.0)}, {ag.get('y', 0.0)}, {ag.get('z', 0.0)}), "
            f"gyro_dps=({gd.get('x', 0.0)}, {gd.get('y', 0.0)}, {gd.get('z', 0.0)})"
        )
    skip_keys = {"raw_hex", "accel_raw", "gyro_raw", "ax_raw", "ay_raw", "az_raw", "gx_raw", "gy_raw", "gz_raw"}
    items = [f"{k}={v}" for k, v in fields.items() if k not in skip_keys]
    if items:
        return ", ".join(items)
    raw = fields.get("raw_hex", "")
    return f"raw={raw}" if raw else "-"


def _extract_dir_code(rec: dict | None) -> int | None:
    if not rec:
        return None
    d = rec.get("dir")
    if d in (0, 1):
        return d
    label = str(rec.get("dir_label") or "").strip().upper()
    if label == "TX":
        return 0
    if label == "RX":
        return 1
    return None


def _init_bc_link(servo_ctrl):
    if NodeBReceiver is None:
        return None
    try:
        return NodeBReceiver(PORT_BC, BAUD_BC, servo_ctrl=servo_ctrl)
    except TypeError:
        try:
            link = NodeBReceiver(PORT_BC, BAUD_BC)
            setattr(link, "servo_ctrl", servo_ctrl)
            return link
        except Exception as e:
            print(f"[WARN] node_b_c_link 초기화 실패({PORT_BC}): {e}")
            return None
    except Exception as e:
        print(f"[WARN] node_b_c_link 초기화 실패({PORT_BC}): {e}")
        return None


_start_img_recv_server()

app = Flask(__name__)
controller = ServoJoyController(sample_interval_s=0.02)
controller.start_background(print_cli=False)

cds_monitor = CdsLightMonitor() if CdsLightMonitor is not None else None
uart_link = NodeABLink(PORT_AB, BAUD_AB) if NodeABLink is not None else None
uart_link_bc = _init_bc_link(controller)
scope_monitor = EstopScopeMonitor(pwm_gpio=22, sw_gpio=23, chip=4)


def _clear_bt_pending_queue() -> None:
    while True:
        try:
            _bt_queue.get_nowait()
            _bt_queue.task_done()
        except queue.Empty:
            break


def _push_bt_task(task: _BtPhotoTask) -> None:
    try:
        _bt_queue.put_nowait(task)
    except queue.Full:
        try:
            _bt_queue.get_nowait()
            _bt_queue.task_done()
        except queue.Empty:
            pass
        try:
            _bt_queue.put_nowait(task)
        except queue.Full:
            pass


def _start_bt_photo_task(keyword: str, now: float) -> None:
    global _bt_inflight_keyword
    with _bt_lock:
        if _bt_inflight_keyword == keyword:
            return
    task = _BtPhotoTask(
        keyword=keyword,
        deadline=now + max(0.0, float(BT_RETRY_WINDOW_S)),
        attempt=1,
    )
    _push_bt_task(task)


def _bt_worker() -> None:
    global _bt_inflight_keyword, _last_mode23_cnn_result
    while not _stop_event.is_set():
        try:
            task = _bt_queue.get(timeout=0.1)
        except queue.Empty:
            continue

        ctrl_snap = controller.get_snapshot() if controller is not None else {}
        if not _is_mode_2_or_3(ctrl_snap.get("current_mode")):
            _bt_queue.task_done()
            continue

        now = time.monotonic()
        if now > task.deadline:
            with _cnn_lock:
                _latest_cnn_result["bt_keyword"] = task.keyword
                _latest_cnn_result["bt_photo_matched"] = False
                _latest_cnn_result["bt_not_saved"] = True
                _latest_cnn_result["bt_error"] = "NOT_SAVED_TIMEOUT_1.5S"
                _last_mode23_cnn_result = dict(_latest_cnn_result)
            print(f"[BT PHOTO MISS] keyword={task.keyword} attempts={task.attempt} (이미지 저장 안 됨)", flush=True)
            _bt_queue.task_done()
            continue

        with _bt_lock:
            _bt_inflight_keyword = task.keyword

        try:
            saved_path = _fetch_bt_photo_by_keyword(task.keyword)
            with _cnn_lock:
                _latest_cnn_result["bt_keyword"] = task.keyword
                _latest_cnn_result["bt_saved_path"] = saved_path
                _latest_cnn_result["bt_photo_matched"] = True
                _latest_cnn_result["bt_not_saved"] = False
                _latest_cnn_result["bt_error"] = None
                cur_mode_now = controller.get_snapshot().get("current_mode") if controller else ""
                if _is_mode_2_or_3(cur_mode_now):
                    _last_mode23_cnn_result = dict(_latest_cnn_result)
            print(
                f"[BT PHOTO OK] keyword={task.keyword} attempt={task.attempt} -> {saved_path}",
                flush=True,
            )
        except _PeerNotReadyError as exc:
            after_fetch = time.monotonic()
            if after_fetch + BT_RETRY_INTERVAL_S <= task.deadline:
                _stop_event.wait(BT_RETRY_INTERVAL_S)
                if _stop_event.is_set():
                    break
                cur_after_wait = controller.get_snapshot() if controller is not None else {}
                if _is_mode_2_or_3(cur_after_wait.get("current_mode")) and time.monotonic() <= task.deadline:
                    _push_bt_task(
                        _BtPhotoTask(
                            keyword=task.keyword,
                            deadline=task.deadline,
                            attempt=task.attempt + 1,
                        )
                    )
                else:
                    with _cnn_lock:
                        _latest_cnn_result["bt_keyword"] = task.keyword
                        _latest_cnn_result["bt_photo_matched"] = False
                        _latest_cnn_result["bt_not_saved"] = True
                        _latest_cnn_result["bt_error"] = f"NOT_SAVED_TIMEOUT_1.5S:{exc}"
                        _last_mode23_cnn_result = dict(_latest_cnn_result)
                    print(
                        f"[BT PHOTO MISS] keyword={task.keyword} attempts={task.attempt} "
                        f"(이미지 저장 안 됨, peer={exc})",
                        flush=True,
                    )
            else:
                with _cnn_lock:
                    _latest_cnn_result["bt_keyword"] = task.keyword
                    _latest_cnn_result["bt_photo_matched"] = False
                    _latest_cnn_result["bt_not_saved"] = True
                    _latest_cnn_result["bt_error"] = f"NOT_SAVED_TIMEOUT_1.5S:{exc}"
                    _last_mode23_cnn_result = dict(_latest_cnn_result)
                print(
                    f"[BT PHOTO MISS] keyword={task.keyword} attempts={task.attempt} "
                    f"(이미지 저장 안 됨, peer={exc})",
                    flush=True,
                )
        except Exception as exc:
            err_text = f"{type(exc).__name__}:{exc}"
            with _cnn_lock:
                _latest_cnn_result["bt_keyword"] = task.keyword
                _latest_cnn_result["bt_photo_matched"] = False
                _latest_cnn_result["bt_error"] = err_text
            print(f"[BT PHOTO ERR] keyword={task.keyword} attempt={task.attempt} err={err_text}", flush=True)
        finally:
            with _bt_lock:
                if _bt_inflight_keyword == task.keyword:
                    _bt_inflight_keyword = None
            _bt_queue.task_done()


_bt_thread = threading.Thread(target=_bt_worker, name="bt-photo-worker", daemon=True)
_bt_thread.start()


def _sync_scope_with_controller(now: float):
    ctrl_snap = controller.get_snapshot() if controller is not None else {}
    scope_monitor.record_mode(ctrl_snap.get("current_mode"), now)
    scope_monitor.step(now)
    return ctrl_snap


def _extract_pot_adc(st) -> int:
    if st is None:
        return 0
    adc_val = getattr(st, "clamped_raw", None)
    if adc_val is None:
        adc_val = getattr(st, "raw", 0)
    try:
        return int(adc_val)
    except Exception:
        return 0


def _safe_get_message(link, msg_type: int, direction: int | None = None) -> dict | None:
    if link is None or not hasattr(link, "get_message"):
        return None
    try:
        if direction is not None:
            return link.get_message(msg_type, direction=direction)
        return link.get_message(msg_type)
    except TypeError:
        try:
            rec = link.get_message(msg_type)
            if direction is None:
                return rec
            if rec and _extract_dir_code(rec) == direction:
                return rec
            return None
        except Exception:
            return None
    except Exception:
        return None


def _get_latest_ab_event() -> dict | None:
    if uart_link is not None and hasattr(uart_link, "get_latest_event"):
        try:
            direct_ev = uart_link.get_latest_event()
            if isinstance(direct_ev, dict) and "ref_seq" in direct_ev and "class_id" in direct_ev:
                return {
                    "ref_seq": int(direct_ev.get("ref_seq", 0)) & 0xFF,
                    "class_id": int(direct_ev.get("class_id", 0)) & 0xFF,
                    "conf": int(direct_ev.get("conf", direct_ev.get("conf_pct", 0))),
                    "latency_ms": int(direct_ev.get("latency_ms", 0)),
                    "timestamp": direct_ev.get("timestamp"),
                }
        except Exception:
            pass

    rec_07 = _safe_get_message(uart_link, 0x07, direction=1)
    if not rec_07:
        return None
    fields = rec_07.get("fields") or {}
    if "ref_seq" not in fields and "class_id" not in fields:
        return None
    return {
        "ref_seq": int(fields.get("ref_seq", 0)) & 0xFF,
        "class_id": int(fields.get("class_id", 0)) & 0xFF,
        "conf": int(fields.get("conf", fields.get("conf_pct", 0))),
        "latency_ms": int(fields.get("latency_ms", 0)),
        "timestamp": rec_07.get("timestamp"),
    }


def _forward_event_to_bc(ev: dict) -> bool:
    if uart_link_bc is None:
        return False

    ref_seq = int(ev["ref_seq"]) & 0xFF
    class_id = int(ev["class_id"]) & 0xFF
    if class_id in (254, 255):
        return False
    conf = max(0, min(100, int(ev["conf"])))
    latency_ms = max(0, min(65535, int(ev["latency_ms"])))

    if hasattr(uart_link_bc, "send_event"):
        try:
            uart_link_bc.send_event(ref_seq, class_id, conf, latency_ms)
            return True
        except TypeError:
            uart_link_bc.send_event(
                ref_seq=ref_seq,
                class_id=class_id,
                conf_pct=conf,
                latency_ms=latency_ms,
            )
            return True
        except Exception as e:
            print(f"[WARN] bc.send_event 전송 실패: {e}")
            return False

    if hasattr(uart_link_bc, "queue"):
        try:
            payload = struct.pack(">BBBH", ref_seq, class_id, conf, latency_ms)
            uart_link_bc.queue(0x07, payload)
            return True
        except Exception as e:
            print(f"[WARN] bc.queue(0x07) 전송 실패: {e}")
            return False

    return False


def _build_imu_state_payload(now: float) -> dict:
    empty = {
        "connected": False,
        "seq": None,
        "age_s": None,
        "accel": {"x": 0.0, "y": 0.0, "z": 0.0},
        "gyro": {"x": 0.0, "y": 0.0, "z": 0.0},
        "accel_raw": {"x": 0, "y": 0, "z": 0},
        "gyro_raw": {"x": 0, "y": 0, "z": 0},
    }
    if uart_link_bc is None:
        return empty

    imu = None
    if hasattr(uart_link_bc, "get_latest_imu"):
        try:
            imu = uart_link_bc.get_latest_imu()
        except Exception:
            imu = None

    if not imu:
        rec_20 = _safe_get_message(uart_link_bc, 0x20, direction=1)
        if not rec_20:
            return empty
        fields = rec_20.get("fields") or {}
        ax = int(fields.get("ax_raw", 0))
        ay = int(fields.get("ay_raw", 0))
        az = int(fields.get("az_raw", 0))
        gx = int(fields.get("gx_raw", 0))
        gy = int(fields.get("gy_raw", 0))
        gz = int(fields.get("gz_raw", 0))
        imu = {
            "seq": rec_20.get("seq"),
            "timestamp": rec_20.get("timestamp", now),
            "accel_raw": {"x": ax, "y": ay, "z": az},
            "gyro_raw": {"x": gx, "y": gy, "z": gz},
            "accel_g": fields.get(
                "accel_g",
                {
                    "x": round(ax / IMU_ACCEL_LSB_PER_G, 4),
                    "y": round(ay / IMU_ACCEL_LSB_PER_G, 4),
                    "z": round(az / IMU_ACCEL_LSB_PER_G, 4),
                },
            ),
            "gyro_dps": fields.get(
                "gyro_dps",
                {
                    "x": round(gx / IMU_GYRO_LSB_PER_DPS, 3),
                    "y": round(gy / IMU_GYRO_LSB_PER_DPS, 3),
                    "z": round(gz / IMU_GYRO_LSB_PER_DPS, 3),
                },
            ),
        }

    age_s = round(max(0.0, now - float(imu.get("timestamp", now))), 2)
    accel_g = imu.get("accel_g") or {}
    gyro_dps = imu.get("gyro_dps") or {}
    accel_raw = imu.get("accel_raw") or {}
    gyro_raw = imu.get("gyro_raw") or {}

    return {
        "connected": age_s <= IMU_STALE_TIMEOUT_S,
        "seq": imu.get("seq"),
        "age_s": age_s,
        "accel": {
            "x": float(accel_g.get("x", 0.0)),
            "y": float(accel_g.get("y", 0.0)),
            "z": float(accel_g.get("z", 0.0)),
        },
        "gyro": {
            "x": float(gyro_dps.get("x", 0.0)),
            "y": float(gyro_dps.get("y", 0.0)),
            "z": float(gyro_dps.get("z", 0.0)),
        },
        "accel_raw": {
            "x": int(accel_raw.get("x", 0)),
            "y": int(accel_raw.get("y", 0)),
            "z": int(accel_raw.get("z", 0)),
        },
        "gyro_raw": {
            "x": int(gyro_raw.get("x", 0)),
            "y": int(gyro_raw.get("y", 0)),
            "z": int(gyro_raw.get("z", 0)),
        },
    }


def _io_worker():
    global _last_req_tx, _last_status_tx, _last_result_02_key, _last_event_07_key, _latest_cnn_result, _last_mode23_cnn_result
    while not _stop_event.is_set():
        now = time.monotonic()
        ctrl_snap = _sync_scope_with_controller(now)

        st = None
        cur_mode = ctrl_snap.get("current_mode", "MODE_START")
        is_mode_2_or_3 = _is_mode_2_or_3(cur_mode)

        if not is_mode_2_or_3:
            _clear_bt_pending_queue()
            with _cnn_lock:
                _backup_cnn_result_locked()
                if _latest_cnn_result.get("active") or _latest_cnn_result.get("bt_photo_matched"):
                    _latest_cnn_result["active"] = False
                    _latest_cnn_result["bt_photo_matched"] = False
        else:
            with _cnn_lock:
                _restore_cnn_result_if_needed_locked()

        if cds_monitor is not None:
            try:
                st = cds_monitor.poll(now)
            except Exception as e:
                print(f"[WARN] cds_monitor poll 오류: {e}")

        pot_adc = _extract_pot_adc(st)
        cur_angle = ctrl_snap.get("servo_angle", 0.0)

        if uart_link is not None:
            try:
                if st is not None:
                    uart_link.update_led_state(st.gled_brt, st.rled_brt)

                if is_mode_2_or_3 and (now - _last_req_tx) >= 0.5:
                    is_dark = bool(st.is_dark) if st is not None else False
                    trigger = 1 if is_dark else 0
                    uart_link.send_req_classify(
                        st,
                        trigger=trigger,
                        light_adc=pot_adc,
                        as_json=False,
                    )
                    _last_req_tx = now

                if (now - _last_status_tx) >= 0.5 and hasattr(uart_link, "send_status"):
                    uart_link.send_status(cur_mode, cur_angle, pot_adc)

                uart_link.poll(now)

                ev_07 = _get_latest_ab_event()
                if ev_07 is not None:
                    ev_key = (
                        ev_07.get("timestamp"),
                        ev_07["ref_seq"],
                        ev_07["class_id"],
                        ev_07["conf"],
                        ev_07["latency_ms"],
                    )
                    if ev_key != _last_event_07_key:
                        _last_event_07_key = ev_key
                        if _forward_event_to_bc(ev_07):
                            print(
                                f"[FWD AB->BC EVENT] ref_seq={ev_07['ref_seq']} "
                                f"class={ev_07['class_id']} conf={ev_07['conf']}% "
                                f"latency={ev_07['latency_ms']}ms"
                            )

                rec_02 = _safe_get_message(uart_link, 0x02, direction=1)
                if rec_02:
                    res_key = (rec_02.get("timestamp"), rec_02.get("seq"))
                    if res_key != _last_result_02_key:
                        _last_result_02_key = res_key
                        fields = rec_02.get("fields") or {}
                        if "class_id" in fields and is_mode_2_or_3:
                            cid = int(fields["class_id"])
                            seq_val = fields.get("seq", rec_02.get("seq"))
                            raw_conf = float(fields.get("conf", 0))
                            conf_val = max(0.0, min(100.0, raw_conf))
                            infer_val = float(fields.get("infer_ms", 0))
                            bt_kw = _build_bt_keyword(seq_val, cid)
                            with _cnn_lock:
                                _latest_cnn_result = {
                                    "active": True,
                                    "class_id": cid,
                                    "label": _format_cnn_label(cid),
                                    "confidence": conf_val,
                                    "inference_ms": infer_val,
                                    "bt_keyword": bt_kw,
                                    "bt_saved_path": _latest_cnn_result.get("bt_saved_path"),
                                    "bt_photo_matched": False,
                                    "bt_not_saved": False,
                                    "bt_error": None,
                                }
                                _last_mode23_cnn_result = dict(_latest_cnn_result)
                            _start_bt_photo_task(bt_kw, now)
                            if controller is not None and hasattr(controller, "apply_result_02"):
                                controller.apply_result_02(
                                    class_id=cid,
                                    conf=int(round(conf_val)),
                                    infer_ms=int(round(infer_val)),
                                )

                            if cid not in (254, 255):
                                ref_seq_u8 = int(seq_val if seq_val is not None else 0) & 0xFF
                                ev_from_02 = {
                                    "msg_type": 0x07,
                                    "ref_seq": ref_seq_u8,
                                    "class_id": cid & 0xFF,
                                    "conf": int(round(conf_val)),
                                    "latency_ms": max(0, min(65535, int(round(infer_val)))),
                                    "timestamp": now,
                                }
                                if _forward_event_to_bc(ev_from_02):
                                    print(
                                        f"[FWD 0x02->BC 0x07] ref_seq={ev_from_02['ref_seq']} "
                                        f"class={ev_from_02['class_id']} conf={ev_from_02['conf']}% "
                                        f"latency={ev_from_02['latency_ms']}ms"
                                    )
            except Exception as e:
                print(f"[WARN] node_a_b_link poll 오류: {e}")

        if uart_link_bc is not None:
            try:
                if (now - _last_status_tx) >= 0.5 and hasattr(uart_link_bc, "send_status"):
                    uart_link_bc.send_status(cur_mode, cur_angle, pot_adc)

                uart_link_bc.poll(now)
            except Exception as e:
                print(f"[WARN] node_b_c_link poll 오류: {e}")

        if (now - _last_status_tx) >= 0.5:
            _last_status_tx = now

        _stop_event.wait(0.02)


_io_thread = threading.Thread(target=_io_worker, name="cds-uart-worker", daemon=True)
_io_thread.start()


def _safe_link_down(link) -> bool:
    if link is None or not hasattr(link, "get_snapshot"):
        return True
    try:
        return bool(link.get_snapshot().get("link_down", True))
    except Exception:
        return True


def _hb_slot_info(link, direction: int, now: float, link_down: bool) -> dict:
    rec = _safe_get_message(link, 0x0E, direction=direction)
    if not rec:
        return {
            "active": False,
            "seq": None,
            "age_s": None,
            "uptime_s": None,
            "alert_3s": bool(direction == 1 and link_down),
        }

    age_s = round(max(0.0, now - float(rec.get("timestamp", now))), 2)
    fields = rec.get("fields") or {}
    return {
        "active": True,
        "seq": rec.get("seq"),
        "age_s": age_s,
        "uptime_s": fields.get("uptime_s"),
        "alert_3s": bool(direction == 1 and (link_down or age_s >= 3.0)),
    }


def _make_row_dict(msg_type: int, rec: dict | None, source: str, now: float, is_ext: bool) -> dict:
    type_hex = f"0x{msg_type:02X}"
    if rec is not None:
        fields = rec.get("fields") or {}
        age_s = round(max(0.0, now - float(rec.get("timestamp", now))), 2)
        dir_code = _extract_dir_code(rec)
        dir_label = "TX" if dir_code == 0 else ("RX" if dir_code == 1 else "-")
        dir_text = f"{dir_code} ({dir_label})" if dir_code in (0, 1) else dir_label
        stale_10s = (0x01 <= msg_type <= 0x0D) and (age_s >= 10.0)
        summary = _format_fields(fields, msg_type=msg_type)
        if stale_10s:
            summary = f"{summary} (10s 이상 무응답)"

        return {
            "row_id": f"{type_hex}-{source}" if msg_type == 0x06 else type_hex,
            "type_hex": type_hex,
            "type_int": msg_type,
            "is_ext": is_ext,
            "name": _type_label(msg_type),
            "received": True,
            "source": source,
            "dir_code": dir_code,
            "direction": dir_text,
            "seq": rec.get("seq"),
            "len": rec.get("len", 0),
            "age_s": age_s,
            "stale_10s": stale_10s,
            "summary": summary,
            "raw_hex": fields.get("raw_hex", ""),
        }

    return {
        "row_id": f"{type_hex}-{source}" if msg_type == 0x06 else type_hex,
        "type_hex": type_hex,
        "type_int": msg_type,
        "is_ext": is_ext,
        "name": _type_label(msg_type),
        "received": False,
        "source": source if msg_type == 0x06 else "-",
        "dir_code": None,
        "direction": "-",
        "seq": None,
        "len": 0,
        "age_s": None,
        "stale_10s": False,
        "summary": "확장 슬롯 대기 중" if is_ext else "미수신",
        "raw_hex": "",
    }


def _build_uart_table_payload(now: float) -> dict:
    msg_types = list(range(0x01, 0x11)) + list(range(0x20, 0x30))
    rows = []

    for t in msg_types:
        is_ext = 0x20 <= t <= 0x2F
        m_ab = _safe_get_message(uart_link, t)
        m_bc = _safe_get_message(uart_link_bc, t)

        if t == 0x06:
            rows.append(_make_row_dict(t, m_ab, "A-B", now, is_ext))
            rows.append(_make_row_dict(t, m_bc, "B-C", now, is_ext))
            continue

        chosen = None
        source = "-"
        if m_ab and m_bc:
            if float(m_ab.get("timestamp", 0.0)) >= float(m_bc.get("timestamp", 0.0)):
                chosen, source = m_ab, "A-B"
            else:
                chosen, source = m_bc, "B-C"
        elif m_ab:
            chosen, source = m_ab, "A-B"
        elif m_bc:
            chosen, source = m_bc, "B-C"

        rows.append(_make_row_dict(t, chosen, source, now, is_ext))

    ab_down = _safe_link_down(uart_link)
    bc_down = _safe_link_down(uart_link_bc)

    return {
        "ab_connected": uart_link is not None,
        "bc_connected": uart_link_bc is not None,
        "ab_link_down": ab_down,
        "bc_link_down": bc_down,
        "hb_grid": {
            "ab_tx": _hb_slot_info(uart_link, 0, now, ab_down),
            "ab_rx": _hb_slot_info(uart_link, 1, now, ab_down),
            "bc_tx": _hb_slot_info(uart_link_bc, 0, now, bc_down),
            "bc_rx": _hb_slot_info(uart_link_bc, 1, now, bc_down),
        },
        "rows": rows,
    }


@atexit.register
def _cleanup():
    _stop_event.set()
    if _bt_thread.is_alive():
        _bt_thread.join(timeout=1.0)
    if _io_thread.is_alive():
        _io_thread.join(timeout=1.0)
    scope_monitor.close()
    if cds_monitor is not None:
        cds_monitor.close()
    if uart_link is not None:
        uart_link.close()
    if uart_link_bc is not None:
        uart_link_bc.close()
    controller.close()
    _stop_img_recv_server()


def _on_signal(signum, _frame):
    _cleanup()
    raise SystemExit(0)


signal.signal(signal.SIGINT, _on_signal)
signal.signal(signal.SIGTERM, _on_signal)


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/scope")
def scope_page():
    return render_template("scope.html")


@app.route("/api/scope")
def api_scope():
    now = time.monotonic()
    _sync_scope_with_controller(now)
    payload = json.dumps(scope_monitor.get_scope_snapshot(now)).encode("utf-8")
    return app.response_class(
        response=payload,
        status=200,
        mimetype="application/json",
        headers={"Cache-Control": "no-store"},
    )


@app.route("/uart_data")
def uart_data():
    return render_template("uart_monitor.html")


@app.route("/api/uart-table")
def api_uart_table():
    return jsonify(_build_uart_table_payload(time.monotonic()))


@app.route("/api/bt-save-mode", methods=["GET", "POST"])
def api_bt_save_mode():
    if request.method == "GET":
        cur = _get_bt_save_mode()
        return jsonify({
            "ok": True,
            "bt_save_mode": cur,
            "label": "DISK (Bluetooth_pictures/)" if cur == 1 else "RAM (링 버퍼 / latest.jpg)",
        })

    body = request.get_json(silent=True) or {}
    if "mode" not in body and "bt_save_mode" not in body:
        return jsonify({"ok": False, "error": "MISSING_MODE"}), 400

    raw_mode = body.get("mode", body.get("bt_save_mode"))
    try:
        mode_int = int(raw_mode)
    except (TypeError, ValueError):
        return jsonify({"ok": False, "error": "INVALID_MODE"}), 400

    if mode_int not in (0, 1):
        return jsonify({"ok": False, "error": "MODE_MUST_BE_0_OR_1"}), 400

    updated = _set_bt_save_mode(mode_int)
    return jsonify({
        "ok": True,
        "bt_save_mode": updated,
        "label": "DISK (Bluetooth_pictures/)" if updated == 1 else "RAM (링 버퍼 / latest.jpg)",
    })


@app.route("/api/bt-photo")
def api_bt_photo():
    ctrl_snap = controller.get_snapshot() if controller is not None else {}
    if not _is_mode_2_or_3(ctrl_snap.get("current_mode")):
        return jsonify({"ok": False, "error": "MODE_NOT_ALLOWED"}), 403

    photo_path = _resolve_current_bt_photo_path()
    if photo_path is None:
        return jsonify({"ok": False, "error": "NO_IMAGE"}), 404

    ext = photo_path.suffix.lower()
    mime_map = {
        ".jpg": "image/jpeg",
        ".jpeg": "image/jpeg",
        ".png": "image/png",
        ".bmp": "image/bmp",
        ".webp": "image/webp",
        ".gif": "image/gif",
    }
    mimetype = mime_map.get(ext, "application/octet-stream")
    return send_file(photo_path, mimetype=mimetype, max_age=0)


@app.route("/api/state")
def api_state():
    now = time.monotonic()
    _sync_scope_with_controller(now)
    snap = controller.get_snapshot()
    snap["pwm_loopback"] = scope_monitor.get_state_summary(now)

    if cds_monitor is not None:
        snap["cds"] = cds_monitor.get_snapshot() or {}
    else:
        snap.setdefault(
            "cds",
            {
                "raw": 0,
                "clamped_raw": 0,
                "voltage": 0.0,
                "bright_ratio": 0.0,
                "gled_brt": 0.0,
                "rled_brt": "OFF",
                "light_state": "UNKNOWN",
                "is_dark": False,
            },
        )

    snap["uart_link"] = uart_link.get_snapshot() if uart_link is not None else {"link_down": True}
    snap["uart_link_bc"] = (
        uart_link_bc.get_snapshot()
        if uart_link_bc is not None
        else {
            "link_down": True,
            "rx_frames": 0,
            "tx_frames": 0,
            "checksum_errors": 0,
            "self_uptime_s": 0,
            "peer_uptime_s": None,
            "last_tx": "NONE",
            "last_rx": "NONE",
        }
    )

    snap["imu"] = _build_imu_state_payload(now)
    snap["bt_save_mode"] = _get_bt_save_mode()

    mode_allowed = _is_mode_2_or_3(snap.get("current_mode"))
    photo_path = _resolve_current_bt_photo_path() if mode_allowed else None
    with _cnn_lock:
        cnn_payload = dict(_latest_cnn_result)

    if not mode_allowed:
        cnn_payload["active"] = False
        cnn_payload["confidence"] = 0.0
        cnn_payload["inference_ms"] = 0.0
        cnn_payload["bt_photo_matched"] = False
        cnn_payload["bt_photo_available"] = False
        cnn_payload["bt_photo_rev"] = None
        cnn_payload["bt_photo_url"] = None
    elif photo_path is not None:
        try:
            st = photo_path.stat()
            rev = f"{photo_path.name}:{st.st_mtime_ns}:{st.st_size}"
        except OSError:
            rev = photo_path.name
        cnn_payload["bt_photo_available"] = True
        cnn_payload["bt_photo_rev"] = rev
        cnn_payload["bt_photo_url"] = f"/api/bt-photo?v={rev}"
    else:
        cnn_payload["bt_photo_available"] = False
        cnn_payload["bt_photo_rev"] = None
        cnn_payload["bt_photo_url"] = None

    snap["cnn"] = cnn_payload
    return jsonify(snap)


if __name__ == "__main__":
    app.run(host="0.0.0.0", port=5000, debug=False, use_reloader=False)