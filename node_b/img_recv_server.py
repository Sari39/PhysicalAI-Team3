import os
from pathlib import Path
import socket
import struct
import time


SENDER_MAC = "2C:CF:67:80:66:39"  # 실제 보내는 쪽 컨트롤러 MAC 주소로 맞추세요
CHANNEL = 4

# 1: 디스크(Bluetooth_pictures/)에 저장, 0: RAM(temp/) 링 버퍼에 저장
SAVE_MODE = 1
MAX_RAM_PHOTOS = 50

DISK_SAVE_SUBDIR = "Bluetooth_pictures"
RAM_TEMP_DIR_CANDIDATES = [
    Path("/dev/shm") / "bt_photo_temp",
    Path("/tmp") / "bt_photo_temp",
]
LATEST_RAM_FILENAME = "latest.jpg"
IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp", ".gif"}


def get_ram_temp_dir() -> Path:
    for candidate in RAM_TEMP_DIR_CANDIDATES:
        parent = candidate.parent
        if parent.is_dir() and os.access(parent, os.W_OK):
            candidate.mkdir(parents=True, exist_ok=True)
            return candidate
    fallback = Path(__file__).resolve().parent / "temp"
    fallback.mkdir(parents=True, exist_ok=True)
    return fallback


def atomic_write_bytes(target_path: Path, data: bytes) -> None:
    tmp_path = target_path.parent / f".tmp_{os.getpid()}_{target_path.name}"
    tmp_path.write_bytes(data)
    os.replace(tmp_path, target_path)


def prune_ram_buffer(ram_dir: Path, max_keep: int) -> list[Path]:
    removed: list[Path] = []
    entries: list[tuple[float, str, Path]] = []

    with os.scandir(ram_dir) as it:
        for entry in it:
            if not entry.is_file():
                continue
            name = entry.name
            if name.startswith(".tmp_") or name == LATEST_RAM_FILENAME:
                continue
            dot_idx = name.rfind(".")
            ext = name[dot_idx:].lower() if dot_idx != -1 else ""
            if ext not in IMAGE_EXTS:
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


def save_received_image(
    safe_name: str,
    img_data: bytes,
    disk_dir: Path,
    ram_dir: Path | None,
    save_mode: int,
    max_ram_photos: int,
) -> tuple[list[Path], list[Path]]:
    saved_paths: list[Path] = []
    removed_paths: list[Path] = []

    if save_mode == 1:
        out_path = disk_dir / safe_name
        out_path.write_bytes(img_data)
        saved_paths.append(out_path)
    elif save_mode == 0:
        if ram_dir is None:
            ram_dir = get_ram_temp_dir()
        named_ram_path = ram_dir / safe_name
        latest_ram_path = ram_dir / LATEST_RAM_FILENAME
        atomic_write_bytes(named_ram_path, img_data)
        atomic_write_bytes(latest_ram_path, img_data)
        removed_paths = prune_ram_buffer(ram_dir, max_ram_photos)
        saved_paths.extend([named_ram_path, latest_ram_path])
    else:
        raise ValueError(f"지원하지 않는 SAVE_MODE 값입니다: {save_mode} (0 또는 1만 사용)")

    return saved_paths, removed_paths


def recv_exact(conn: socket.socket, size: int) -> bytes:
    buf = bytearray()
    while len(buf) < size:
        chunk = conn.recv(size - len(buf))
        if not chunk:
            raise ConnectionError("연결이 중간에 끊겼습니다.")
        buf.extend(chunk)
    return bytes(buf)


def request_and_receive(
    keyword: str,
    disk_dir: Path,
    ram_dir: Path | None,
    save_mode: int,
    max_ram_photos: int,
) -> None:
    client = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    client.settimeout(60.0)
    try:
        client.connect((SENDER_MAC, CHANNEL))
        req_bytes = keyword.encode("utf-8")
        client.sendall(struct.pack("!H", len(req_bytes)) + req_bytes)

        status = recv_exact(client, 2).decode("ascii", errors="replace")
        if status == "ER":
            err_len = struct.unpack("!H", recv_exact(client, 2))[0]
            err_msg = recv_exact(client, err_len).decode("utf-8", errors="replace")
            print(f"[요청 실패] {err_msg}")
            return

        if status != "OK":
            print(f"[알 수 없는 응답 상태] {status}")
            return

        name_len, img_len = struct.unpack("!HI", recv_exact(client, 6))
        raw_name = recv_exact(client, name_len).decode("utf-8", errors="replace")
        safe_name = Path(raw_name).name
        img_data = recv_exact(client, img_len)

        saved_paths, removed_paths = save_received_image(
            safe_name, img_data, disk_dir, ram_dir, save_mode, max_ram_photos
        )
        mode_label = "DISK" if save_mode == 1 else f"RAM(max={max_ram_photos})"
        paths_str = ", ".join(str(p) for p in saved_paths)
        print(f"[저장 완료:{mode_label}] {paths_str} ({len(img_data)}바이트)")
        if removed_paths:
            removed_names = ", ".join(p.name for p in removed_paths)
            print(f"[버퍼 정리] 오래된 파일 삭제: {removed_names}")
    except OSError as exc:
        print(f"[통신 오류/OSError] errno={exc.errno}, detail={exc}")
    finally:
        client.close()


def main():
    script_dir = Path(__file__).resolve().parent
    disk_dir = script_dir / DISK_SAVE_SUBDIR
    ram_dir: Path | None = None

    if SAVE_MODE == 1:
        disk_dir.mkdir(parents=True, exist_ok=True)
        target_info = str(disk_dir)
    elif SAVE_MODE == 0:
        ram_dir = get_ram_temp_dir()
        target_info = f"{ram_dir} (최근 {MAX_RAM_PHOTOS}개 유지, 최신 고정: {ram_dir / LATEST_RAM_FILENAME})"
    else:
        raise ValueError("SAVE_MODE는 0 또는 1이어야 합니다.")

    print(
        f"[준비 완료] 대상 송신기={SENDER_MAC}, RFCOMM 채널={CHANNEL}, "
        f"SAVE_MODE={SAVE_MODE}, 저장 위치={target_info}"
    )
    print("검색 키워드(예: seq209_paper_cup)를 입력하세요. (엔터: 전체 최신, q: 종료)")

    try:
        while True:
            keyword = input("\n검색어 > ").strip()
            if keyword.lower() in {"q", "quit", "exit"}:
                break
            try:
                request_and_receive(keyword, disk_dir, ram_dir, SAVE_MODE, MAX_RAM_PHOTOS)
                time.sleep(0.3)
            except Exception as exc:
                print(f"[통신 오류] {exc}")
    except KeyboardInterrupt:
        print("\n[종료]")


if __name__ == "__main__":
    main()