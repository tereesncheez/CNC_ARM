"""Non-blocking serial link: a reader thread fills a queue, the GUI drains it."""
from __future__ import annotations

import queue
import threading
import time
from typing import List, Optional

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None


def list_ports() -> List[str]:
    if serial is None:
        return []
    return [p.device for p in serial.tools.list_ports.comports()]


class SerialLink:
    def __init__(self):
        self._ser = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self.lines: "queue.Queue[str]" = queue.Queue()
        self.error: Optional[str] = None
        self.port: Optional[str] = None

    @property
    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open and self.error is None

    def open(self, port: str, baud: int) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed (pip install pyserial)")
        self.close()
        self.error = None
        self._ser = serial.Serial(port, baud, timeout=0.05, write_timeout=0.2)
        self.port = port
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=0.5)
        self._thread = None
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
        self._ser = None

    def write(self, text: str) -> bool:
        if not self.is_open:
            return False
        try:
            with self._lock:
                self._ser.write(text.encode("ascii"))
            return True
        except Exception as exc:          # unplugged cable, etc.
            self.error = f"write failed: {exc}"
            return False

    def _reader(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self._ser.read(256)
            except Exception as exc:
                self.error = f"read failed: {exc}"
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self.lines.put(raw.decode("ascii", "replace").strip())
            if len(buf) > 4096:
                buf = b""

    def drain(self, max_lines: int = 500) -> List[str]:
        out = []
        while len(out) < max_lines:
            try:
                out.append(self.lines.get_nowait())
            except queue.Empty:
                break
        return out


def wait_for_banner(link: SerialLink, timeout: float = 3.0) -> bool:
    """Opening the port resets the Arduino; wait until it talks."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            line = link.lines.get(timeout=0.1)
        except queue.Empty:
            continue
        link.lines.put(line)        # keep it for the GUI log
        return True
    return False
