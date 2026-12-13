"""模拟手柄，供 handle_monitor.py --port sim:// 使用。"""

from __future__ import annotations

import queue
import random
import threading
import time

FW_VERSION = "0.2.0-sim"
N_BUTTONS = 7

PRESS_SCRIPT = [
    (1.0, 0.25, 0),
    (2.0, 0.25, 0),
    (3.0, 0.40, 2),
    (4.0, 0.30, 0),
    (4.1, 0.30, 5),
]
SCRIPT_PERIOD = 6.0


class FakeDevice:
    def __init__(self, drop_rate: float = 0.002, timeout: float = 0.1):
        self.timeout = timeout
        self.drop_rate = drop_rate
        self.dtr = True
        self._rx: queue.Queue[bytes] = queue.Queue()
        self._cmd_buf = b""
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._reboot()
        self.led_mask = 0
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        self._emit(f"# arm_handle fw {FW_VERSION} boot {self._boot:08x}")
        self._emit(f"I,{FW_VERSION},{N_BUTTONS}")

    def readline(self) -> bytes:
        try:
            return self._rx.get(timeout=self.timeout)
        except queue.Empty:
            return b""

    def write(self, data: bytes) -> int:
        with self._lock:
            self._cmd_buf += data
            while True:
                idx = min((i for i in (self._cmd_buf.find(b"\n"), self._cmd_buf.find(b"\r")) if i >= 0),
                          default=-1)
                if idx < 0:
                    break
                line = self._cmd_buf[:idx].decode("ascii", "replace").strip()
                self._cmd_buf = self._cmd_buf[idx + 1:]
                if line:
                    self._handle(line)
        return len(data)

    def close(self) -> None:
        self._stop.set()

    def _reboot(self) -> None:
        self._boot = random.getrandbits(32)
        self._seq = 0
        self._counts = [0] * N_BUTTONS
        self._mask = 0
        self._t0 = time.monotonic()

    def _emit(self, line: str) -> None:
        self._rx.put((line + "\n").encode("ascii"))

    def _handle(self, line: str) -> None:
        if line == "?":
            self._emit(f"I,{FW_VERSION},{N_BUTTONS}")
        elif line == "B":
            self._emit("# reboot to UF2 bootloader (simulated: restarting)")
            self._reboot()
            self.led_mask = 0
            self._emit(f"# arm_handle fw {FW_VERSION} boot {self._boot:08x}")
            self._emit(f"I,{FW_VERSION},{N_BUTTONS}")
        elif line.startswith("L,*,"):
            try:
                self.led_mask = int(line[4:], 16) & ((1 << N_BUTTONS) - 1)
            except ValueError:
                self._emit("# err bad mask")
        elif line.startswith("L,"):
            parts = line.split(",")
            if len(parts) == 3 and parts[1].isdigit() and parts[2] in ("0", "1") \
                    and int(parts[1]) < N_BUTTONS:
                bit = 1 << int(parts[1])
                self.led_mask = (self.led_mask | bit) if parts[2] == "1" else (self.led_mask & ~bit)
            else:
                self._emit("# err bad L")
        else:
            self._emit("# err unknown command")

    def _scripted_mask(self, t: float) -> int:
        phase = t % SCRIPT_PERIOD
        mask = 0
        for start, dur, idx in PRESS_SCRIPT:
            if start <= phase < start + dur:
                mask |= 1 << idx
        return mask

    def _run(self) -> None:
        next_t = time.monotonic()
        while not self._stop.is_set():
            next_t += 0.010
            with self._lock:
                new_mask = self._scripted_mask(time.monotonic() - self._t0)
                pressed = new_mask & ~self._mask
                for i in range(N_BUTTONS):
                    if pressed & (1 << i):
                        self._counts[i] = (self._counts[i] + 1) & 0xFFFF
                self._mask = new_mask
                if random.random() >= self.drop_rate:
                    counts = ",".join(str(c) for c in self._counts)
                    self._emit(f"S,{self._seq},{self._boot:08x},{self._mask:x},{counts}")
                self._seq = (self._seq + 1) & 0xFFFF
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.monotonic()
