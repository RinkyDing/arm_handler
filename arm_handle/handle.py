"""主臂手柄主机端库：后台线程读串口，get_state() 返回按键和离合状态。"""

from __future__ import annotations

import logging
import sys
import threading
import time

log = logging.getLogger("arm_handle")

USB_VID = 0x2E8A
USB_MANUFACTURER = "PINE-Lab"
USB_PRODUCT = "Arm Handle"
BAUDRATE = 115200                # 不能用 1200，会让板子进引导模式

DEFAULT_BUTTONS = 7
CLUTCH = 0

LINK_TIMEOUT_S = 0.100
HEARTBEAT_S = 0.100
READ_TIMEOUT_S = 0.050
REOPEN_S = 0.5
MAX_LINE = 256

HOLD_REASONS = ("startup", "button", "timeout", "reboot", "disconnected")


def parse_status(line: str) -> tuple[int, str, int, list[int]]:
    parts = line.split(",")
    if len(parts) < 5 or parts[0] != "S":
        raise ValueError("字段数不对")
    seq = int(parts[1], 10)
    boot = parts[2]
    if len(boot) != 8:
        raise ValueError("boot id 长度不对")
    int(boot, 16)
    mask = int(parts[3], 16)
    counts = [int(c, 10) for c in parts[4:]]
    if not 0 <= seq <= 0xFFFF or any(not 0 <= c <= 0xFFFF for c in counts):
        raise ValueError("数值越界")
    if mask >> len(counts):
        raise ValueError("mask 位数超过按键数")
    return seq, boot, mask, counts


class ClutchLogic:
    """离合状态机：按一下切换；断线、超时、重启强制保持，恢复后仍保持。"""

    def __init__(self, now: float):
        self.clutch = "hold"
        self.epoch = 0
        self.changed_at = now
        self.hold_reason = "startup"
        self._base: int | None = None
        self._boot: str | None = None

    def on_status(self, boot: str, clutch_count: int, now: float) -> None:
        if self._base is None:
            self._base, self._boot = clutch_count, boot
            return
        if boot != self._boot:
            self._force_hold("reboot", now)
            self._base, self._boot = clutch_count, boot
            return
        delta = (clutch_count - self._base) & 0xFFFF
        self._base = clutch_count
        if delta % 2:
            if self.clutch == "hold":
                self.clutch = "follow"
                self.hold_reason = None
            else:
                self.clutch = "hold"
                self.hold_reason = "button"
            self.epoch += 1
            self.changed_at = now

    def on_link_lost(self, reason: str, now: float) -> None:
        self._force_hold(reason, now)
        self._base = None

    def _force_hold(self, reason: str, now: float) -> None:
        if self.clutch == "follow":
            self.clutch = "hold"
            self.hold_reason = reason
            self.epoch += 1
            self.changed_at = now


class Handle:
    """port / serial_number 不填时自动查找手柄。"""

    def __init__(self, port: str | None = None, serial_number: str | None = None):
        self._port = port
        self._serial_number = serial_number

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._ser = None

        now = time.monotonic()
        self._clutch = ClutchLogic(now)
        self._connected = False
        self._buttons = [False] * DEFAULT_BUTTONS
        self._counts = [0] * DEFAULT_BUTTONS
        self._last_rx: float | None = None
        self._led_mask = 0
        self._led_dirty = False

        self._last_seq: int | None = None

    def start(self) -> "Handle":
        if self._thread is None:
            import serial
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="arm_handle", daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def __enter__(self) -> "Handle":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.close()

    def get_state(self) -> dict:
        """返回状态快照，不阻塞，不抛异常。"""
        with self._lock:
            c = self._clutch
            return {
                "connected": self._connected,
                "clutch": c.clutch,
                "clutch_epoch": c.epoch,
                "clutch_changed_at": c.changed_at,
                "hold_reason": c.hold_reason,
                "buttons": list(self._buttons),
                "counts": list(self._counts),
                "last_rx": self._last_rx,
            }

    def set_led(self, idx: int, on: bool) -> None:
        """功能键 1～6 的灯；离合灯由库控制。"""
        if not isinstance(idx, int) or idx < 1 or idx >= 32:
            raise ValueError(f"idx 必须是 1 起的功能键编号，收到 {idx!r}")
        with self._lock:
            if on:
                self._led_mask |= 1 << idx
            else:
                self._led_mask &= ~(1 << idx)
            self._led_dirty = True

    def _run(self) -> None:
        buf = b""
        next_heartbeat = 0.0
        while not self._stop.is_set():
            if self._ser is None:
                self._ser = self._try_open()
                if self._ser is None:
                    self._stop.wait(REOPEN_S)
                    continue
                buf = b""
                next_heartbeat = 0.0
            try:
                data = self._ser.read(max(1, self._ser.in_waiting))
                now = time.monotonic()
                if data:
                    buf += data
                    *lines, buf = buf.split(b"\n")
                    for raw in lines:
                        self._handle_line(raw, now)
                    if len(buf) > MAX_LINE:
                        log.warning("手柄数据过长且没有换行，丢弃")
                        buf = b""
                self._check_timeout(now)
                with self._lock:
                    dirty, self._led_dirty = self._led_dirty, False
                if dirty or now >= next_heartbeat:
                    self._send_heartbeat()
                    next_heartbeat = now + HEARTBEAT_S
            except Exception as e:
                log.warning("手柄串口出错，断开后重连：%s", e)
                self._drop_connection("disconnected")
        self._shutdown()

    def _try_open(self):
        import serial
        port = self._port or self._find_port()
        if port is None:
            return None
        try:
            ser = serial.Serial(port, BAUDRATE, timeout=READ_TIMEOUT_S, write_timeout=READ_TIMEOUT_S)
            ser.reset_input_buffer()
            ser.write(b"?\n")
        except Exception as e:
            log.debug("打开 %s 失败：%s", port, e)
            return None
        log.info("手柄已打开：%s", port)
        return ser

    def _find_port(self) -> str | None:
        from serial.tools import list_ports
        candidates = []
        for p in list_ports.comports():
            if p.vid != USB_VID:
                continue
            if self._serial_number and p.serial_number != self._serial_number:
                continue
            if p.product == USB_PRODUCT or p.manufacturer == USB_MANUFACTURER:
                candidates.append(p)
            elif sys.platform == "win32" and not p.product:
                candidates.append(p)
        if not candidates:
            return None
        if len(candidates) > 1:
            log.warning("找到多个手柄 %s，使用 %s；可以用 serial_number 指定",
                        [p.device for p in candidates], candidates[0].device)
        return candidates[0].device

    def _handle_line(self, raw: bytes, now: float) -> None:
        line = raw.decode("ascii", "replace").strip()
        if not line:
            return
        if line.startswith("S,"):
            try:
                seq, boot, mask, counts = parse_status(line)
            except ValueError as e:
                log.debug("无法解析的数据 %r：%s", line, e)
                return
            if self._last_seq is not None and seq != (self._last_seq + 1) & 0xFFFF:
                log.debug("丢行：seq %d -> %d", self._last_seq, seq)
            self._last_seq = seq
            with self._lock:
                if not self._connected:
                    log.info("手柄链路正常")
                self._connected = True
                self._last_rx = now
                self._counts = counts
                self._buttons = [bool(mask >> i & 1) for i in range(len(counts))]
                self._clutch.on_status(boot, counts[CLUTCH], now)
        elif line.startswith("I,"):
            log.info("手柄固件：%s", line)
        elif line.startswith("# err"):
            log.warning("手柄报错：%s", line)
        else:
            log.debug("手柄：%s", line)

    def _check_timeout(self, now: float) -> None:
        with self._lock:
            if self._connected and now - self._last_rx > LINK_TIMEOUT_S:
                log.warning("手柄数据超时（%.0f ms 没收到）", (now - self._last_rx) * 1000)
                self._set_link_lost("timeout", now)

    def _set_link_lost(self, reason: str, now: float) -> None:
        self._connected = False
        self._buttons = [False] * len(self._buttons)
        self._clutch.on_link_lost(reason, now)

    def _send_heartbeat(self) -> None:
        with self._lock:
            mask = self._led_mask | (1 if self._clutch.clutch == "follow" else 0)
        try:
            self._ser.write(b"L,*,%x\n" % mask)
        except Exception as e:
            import serial
            if isinstance(e, serial.SerialTimeoutException):
                log.debug("心跳写超时")
            else:
                raise

    def _drop_connection(self, reason: str) -> None:
        ser, self._ser = self._ser, None
        self._last_seq = None
        with self._lock:
            self._set_link_lost(reason, time.monotonic())
        try:
            ser.close()
        except Exception:
            pass

    def _shutdown(self) -> None:
        if self._ser is None:
            return
        try:
            self._ser.write(b"L,*,0\n")
            self._ser.flush()
        except Exception:
            pass
        self._drop_connection("disconnected")
