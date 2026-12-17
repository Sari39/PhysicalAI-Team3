from contextlib import contextmanager
import fcntl
import os
import struct
import threading
import time
import zlib
import spidev

SPI_BUS = 0
SPI_DEVICE = 1          # CE1 = GPIO 7 (MCP3208은 device=0 / GPIO 8)
SPEED_HZ = 1_350_000
SPI_LOCK_PATH = "/tmp/mcp3208_spi0.lock"
MAGIC = b"PNG1"


@contextmanager
def _nullcontext():
    yield


class SharedSpiLock:
    _thread_locks: dict[str, threading.Lock] = {}
    _registry_lock = threading.Lock()

    def __init__(self, lock_path: str = SPI_LOCK_PATH):
        self.lock_path = lock_path
        with self._registry_lock:
            if lock_path not in self._thread_locks:
                self._thread_locks[lock_path] = threading.Lock()
            self._tlock = self._thread_locks[lock_path]

    @contextmanager
    def acquire(self):
        with self._tlock:
            os.makedirs(os.path.dirname(self.lock_path), exist_ok=True)
            fd = os.open(self.lock_path, os.O_CREAT | os.O_RDWR, 0o666)
            try:
                fcntl.flock(fd, fcntl.LOCK_EX)
                yield
            finally:
                try:
                    fcntl.flock(fd, fcntl.LOCK_UN)
                finally:
                    os.close(fd)


def main():
    lock = SharedSpiLock(SPI_LOCK_PATH)
    spi = spidev.SpiDev()
    with lock.acquire():
        spi.open(SPI_BUS, SPI_DEVICE)
        spi.max_speed_hz = SPEED_HZ
        spi.mode = 0

    print(f"[수신 상태 확인] SPI{SPI_BUS}.{SPI_DEVICE} (CE1=GPIO7), {SPEED_HZ} Hz (1초 간격, Ctrl+C 종료)")
    try:
        while True:
            with lock.acquire():
                spi.max_speed_hz = SPEED_HZ
                spi.mode = 0
                rx = bytes(spi.xfer2([0x00] * 10))

            all_zero = all(b == 0x00 for b in rx)
            all_ff = all(b == 0xFF for b in rx)

            status = "NO_SIGNAL(0x00)" if all_zero else ("FLOATING/HIGH(0xFF)" if all_ff else "DATA_SEEN")
            crc_ok = False
            seq = None
            if len(rx) == 10 and rx[:4] == MAGIC:
                _, seq, got_crc = struct.unpack("!4sIH", rx)
                calc_crc = zlib.crc32(rx[:8]) & 0xFFFF
                crc_ok = (got_crc == calc_crc)

            print(
                f"status={status:<18} | crc_ok={str(crc_ok):<5} | seq={seq} | "
                f"rx={[hex(b) for b in rx]}"
            )
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\n[종료]")
    finally:
        with lock.acquire():
            spi.close()


if __name__ == "__main__":
    main()