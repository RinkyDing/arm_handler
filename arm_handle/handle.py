from __future__ import annotations

import logging
import sys
import threading
import time

log = logging.getLogger("arm_handle")

USB_VID = 0x2E8A
USB_MANUFACTURER = "PINE-Lab"
USB_PRODUCT = "Arm Handle"
BAUDRATE = 115200  # 不能用 1200，会让板子进引导模式

DEFAULT_BUTTONS = 7

LINK_TIMEOUT_S = 0.100
HEARTBEAT_S = 0.100
READ_TIMEOUT_S = 0.050
REOPEN_S = 0.5
MAX_LINE = 256


def parse_status(line: str) -> tuple[int, str, int, list[int]]:
    """解析 `S,<seq>,<boot>,<mask>,<c0>,...`，格式错误抛 ValueError。"""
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


class Handle:
    """手柄。不指定 port 时自动查找；接了多个手柄时用 serial_number 指定。"""

    def __init__(self, port: str | None = None, serial_number: str | None = None):
        self._port = port
        self._serial_number = serial_number

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._ser = None

        self._connected = False
        self._buttons = [False] * DEFAULT_BUTTONS
        self._counts = [0] * DEFAULT_BUTTONS
        self._changed_at: float | None = None
        self._last_rx = 0.0
        self._led_mask = 0
        self._led_dirty = False

        self._prev: tuple[str, int, list[int]] | None = None
        self._last_seq: int | None = None
        self._open_error: str | None = None

    def start(self) -> "Handle":
        if self._thread is None:
            import serial  # 没装 pyserial 时在这里报错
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
        """返回当前状态，不阻塞。列表下标 0~6 对应 F0~F6。

        connected   是否连接正常
        counts      每个键累计按下的次数
        buttons     每个键当前是否按下
        changed_at  最近一次按下或松开的时间（time.monotonic()），没有则为 None
        """
        with self._lock:
            return {
                "connected": self._connected,
                "counts": list(self._counts),
                "buttons": list(self._buttons),
                "changed_at": self._changed_at,
            }

    def set_led(self, idx: int, on: bool) -> None:
        """控制按键灯，idx 0~6 对应 F0~F6。"""
        with self._lock:
            if not isinstance(idx, int) or not 0 <= idx < len(self._buttons):
                raise ValueError(f"idx 必须是 0~{len(self._buttons) - 1} 的按键编号，收到 {idx!r}")
            mask = self._led_mask | 1 << idx if on else self._led_mask & ~(1 << idx)
            if mask != self._led_mask:
                self._led_mask = mask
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
                self._drop_connection()
        self._shutdown()

    def _try_open(self):
        import serial
        port = self._port
        try:
            port = port or self._find_port()
            if port is None:
                return None
            ser = serial.Serial(port, BAUDRATE, timeout=READ_TIMEOUT_S, write_timeout=READ_TIMEOUT_S,
                                exclusive=True)  # Linux 默认允许多个程序同时打开同一个串口
            ser.reset_input_buffer()
            ser.write(b"?\n")
        except Exception as e:
            if str(e) != self._open_error:
                self._open_error = str(e)
                log.warning("无法打开(%s), 重试中。请检查是否已被占用", port)
                log.debug("打开失败的原因：%s", e)
            return None
        self._open_error = None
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
            elif sys.platform == "win32" and not p.product:  # Windows 读不到产品名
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
                self._update_buttons(boot, mask, counts, now)
        elif line.startswith("I,"):
            log.info("手柄固件：%s", line)
        elif line.startswith("# err"):
            log.warning("手柄报错：%s", line)
        else:
            log.debug("手柄：%s", line)

    def _update_buttons(self, boot: str, mask: int, counts: list[int], now: float) -> None:
        prev, self._prev = self._prev, (boot, mask, counts)
        self._buttons = [bool(mask >> i & 1) for i in range(len(counts))]
        if len(self._counts) != len(counts):
            self._counts = [0] * len(counts)
            prev = None
        # 刚连上或板子重启过，只记录基准
        if prev is None or prev[0] != boot:
            return
        deltas = [(c - p) & 0xFFFF for c, p in zip(counts, prev[2])]  # u16 回绕
        self._counts = [t + d for t, d in zip(self._counts, deltas)]
        if any(deltas) or mask != prev[1]:
            self._changed_at = now

    def _check_timeout(self, now: float) -> None:
        with self._lock:
            if self._connected and now - self._last_rx > LINK_TIMEOUT_S:
                log.warning("手柄数据超时（%.0f ms 没收到）", (now - self._last_rx) * 1000)
                self._set_link_lost()

    def _set_link_lost(self) -> None:
        self._connected = False
        self._buttons = [False] * len(self._buttons)
        self._prev = None

    def _send_heartbeat(self) -> None:
        with self._lock:
            mask = self._led_mask
        try:
            self._ser.write(b"L,*,%x\n" % mask)
        except Exception as e:
            import serial
            if isinstance(e, serial.SerialTimeoutException):
                log.debug("心跳写超时")
            else:
                raise

    def _drop_connection(self) -> None:
        ser, self._ser = self._ser, None
        self._last_seq = None
        with self._lock:
            self._set_link_lost()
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
        self._drop_connection()
