"""串口调试工具：显示按键事件和统计。

运行中按键：m 切换灯模式，h 开关心跳，i 请求版本，x 发非法命令，b 进引导模式，q 退出。
"""

from __future__ import annotations

import argparse
import os
import sys
import threading
import time
from dataclasses import dataclass

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

RP2040_VID = 0x2E8A
HEARTBEAT_S = 0.100
CLUTCH_TIMEOUT_S = 0.100
STAT_PERIOD_S = 2.0
LED_MODES = ["mirror", "clutch", "all", "off"]


def button_name(i: int) -> str:
    return "CLUTCH" if i == 0 else f"F{i}" if i <= 6 else f"K{i}"


@dataclass
class Status:
    seq: int
    boot: str
    mask: int
    counts: list[int]


def parse_status(line: str) -> Status:
    parts = line.split(",")
    if len(parts) < 5 or parts[0] != "S":
        raise ValueError("field count")
    seq = int(parts[1], 10)
    boot = parts[2]
    if len(boot) != 8:
        raise ValueError("boot id length")
    int(boot, 16)
    mask = int(parts[3], 16)
    counts = [int(c, 10) for c in parts[4:]]
    if not (0 <= seq <= 0xFFFF) or any(not (0 <= c <= 0xFFFF) for c in counts):
        raise ValueError("range")
    if mask >> len(counts):
        raise ValueError("mask has bits beyond button count")
    return Status(seq, boot, mask, counts)


class Monitor:
    def __init__(self, ser, led_mode: str, heartbeat: bool):
        self.ser = ser
        self.led_mode = led_mode
        self.heartbeat = heartbeat
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.t_start = time.monotonic()

        self.info: str | None = None
        self.last: Status | None = None
        self.last_s_time = 0.0
        self.s_lines = 0
        self.s_lines_window = 0
        self.gaps = 0
        self.malformed = 0
        self.reboots = 0
        self.err_lines = 0

        self.following = False
        self.clutch_prev: int | None = None

    def log(self, tag: str, msg: str) -> None:
        t = time.monotonic() - self.t_start
        with self.lock:
            print(f"{t:8.3f}  {tag:<6} {msg}", flush=True)

    def send(self, line: str) -> None:
        try:
            self.ser.write((line + "\n").encode("ascii"))
        except Exception as e:
            self.log("ERR", f"写串口失败: {e}")
            self.stop.set()

    def led_mask(self) -> int:
        n = len(self.last.counts) if self.last else 0
        if self.led_mode == "mirror":
            return self.last.mask if self.last else 0
        if self.led_mode == "clutch":
            return 1 if self.following else 0
        if self.led_mode == "all":
            return (1 << n) - 1
        return 0

    def reader(self) -> None:
        while not self.stop.is_set():
            try:
                raw = self.ser.readline()
            except Exception as e:
                self.log("ERR", f"串口断开: {e}")
                self.stop.set()
                return
            if not raw:
                continue
            line = raw.decode("ascii", "replace").strip()
            if line:
                self.handle_line(line, time.monotonic())

    def handle_line(self, line: str, now: float) -> None:
        if line.startswith("#"):
            if line.startswith("# err"):
                self.err_lines += 1
            self.log("dev", line)
            return
        if line.startswith("I,"):
            self.info = line
            self.log("info", line)
            return
        if not line.startswith("S,"):
            self.malformed += 1
            self.log("BAD", repr(line))
            return
        try:
            st = parse_status(line)
        except ValueError as e:
            self.malformed += 1
            self.log("BAD", f"{line!r} ({e})")
            return
        self.on_status(st, now)

    def on_status(self, st: Status, now: float) -> None:
        prev = self.last
        self.s_lines += 1
        self.s_lines_window += 1
        self.last_s_time = now

        if prev is not None and st.boot != prev.boot:
            self.reboots += 1
            self.log("!!", f"boot id 变化 {prev.boot} -> {st.boot}：MCU 重启过，离合强制保持")
            prev = None
            self.following = False
            self.clutch_prev = st.counts[0]

        if prev is not None:
            expected = (prev.seq + 1) & 0xFFFF
            if st.seq != expected:
                lost = (st.seq - expected) & 0xFFFF
                self.gaps += lost
                self.log("gap", f"seq {prev.seq} -> {st.seq}，丢了 {lost} 行")

        old_mask = prev.mask if prev else 0
        if st.mask != old_mask or prev is None:
            changed = st.mask ^ old_mask
            events = []
            for i in range(len(st.counts)):
                if changed & (1 << i):
                    events.append(f"{button_name(i)} {'按下' if st.mask >> i & 1 else '松开'}")
            if events or prev is None:
                self.log("key", f"{', '.join(events) or '初始状态'}   mask={st.mask:#x} counts={st.counts}")

        if self.clutch_prev is None:
            self.clutch_prev = st.counts[0]
        delta = (st.counts[0] - self.clutch_prev) & 0xFFFF
        if delta:
            if delta % 2 == 1:
                self.following = not self.following
                if self.led_mode == "clutch":
                    self.log("clutch", "→ 跟随" if self.following else "→ 保持")
            self.clutch_prev = st.counts[0]

        self.last = st

    def check_clutch_timeout(self, now: float) -> None:
        if self.following and now - self.last_s_time > CLUTCH_TIMEOUT_S:
            self.following = False
            self.log("!!", f"超过 {CLUTCH_TIMEOUT_S*1000:.0f} ms 没收到 S 行，离合强制保持")

    def print_stat(self, window: float) -> None:
        rate = self.s_lines_window / window
        self.s_lines_window = 0
        age = (time.monotonic() - self.last_s_time) * 1000 if self.last_s_time else float("inf")
        link = "OK" if age < CLUTCH_TIMEOUT_S * 1000 else f"STALE({age:.0f}ms)"
        boot = self.last.boot if self.last else "--------"
        clutch = ("跟随" if self.following else "保持") if self.led_mode == "clutch" else "-"
        self.log("stat", f"{rate:5.1f} 行/s  丢行={self.gaps}  格式错={self.malformed}  "
                         f"重启={self.reboots}  boot={boot}  链路={link}  "
                         f"心跳={'开' if self.heartbeat else '关'}  灯={self.led_mode}  离合={clutch}")

    def handle_key(self, k: str) -> None:
        if k == "q":
            self.stop.set()
        elif k == "m":
            self.led_mode = LED_MODES[(LED_MODES.index(self.led_mode) + 1) % len(LED_MODES)]
            self.log("cmd", f"灯模式 = {self.led_mode}")
        elif k == "h":
            self.heartbeat = not self.heartbeat
            self.log("cmd", f"心跳 {'开' if self.heartbeat else '关'}")
        elif k == "i":
            self.log("cmd", "发送 ?")
            self.send("?")
        elif k == "x":
            self.log("cmd", "发送非法命令 L,99,1")
            self.send("L,99,1")
        elif k == "b":
            self.log("cmd", "发送 B：设备将重启为 RPI-RP2 盘")
            self.send("B")

    def run(self, duration: float | None) -> None:
        threading.Thread(target=self.reader, daemon=True).start()
        threading.Thread(target=key_reader, args=(self,), daemon=True).start()
        self.send("?")
        next_hb = time.monotonic()
        next_stat = time.monotonic() + STAT_PERIOD_S
        try:
            while not self.stop.is_set():
                now = time.monotonic()
                if now >= next_hb:
                    next_hb = now + HEARTBEAT_S
                    if self.heartbeat:
                        self.send(f"L,*,{self.led_mask():x}")
                if now >= next_stat:
                    next_stat = now + STAT_PERIOD_S
                    self.print_stat(STAT_PERIOD_S)
                self.check_clutch_timeout(now)
                if duration is not None and now - self.t_start >= duration:
                    break
                time.sleep(0.005)
        except KeyboardInterrupt:
            pass
        self.stop.set()
        self.summary()

    def summary(self) -> None:
        elapsed = time.monotonic() - self.t_start
        rate = self.s_lines / elapsed if elapsed > 0 else 0
        print("\n===== 总结 =====")
        print(f"运行时间    {elapsed:.1f} s")
        print(f"I 行        {self.info or '(没收到)'}")
        print(f"S 行        {self.s_lines}（平均 {rate:.1f} 行/s，期望约 100）")
        print(f"丢行        {self.gaps}")
        print(f"格式错误行  {self.malformed}")
        print(f"# err 回复  {self.err_lines}")
        print(f"MCU 重启    {self.reboots}")
        if self.last:
            print(f"最终计数    {self.last.counts}")


def key_reader(mon: Monitor) -> None:
    try:
        import msvcrt
    except ImportError:
        msvcrt = None
    if msvcrt is not None:
        while not mon.stop.is_set():
            if msvcrt.kbhit():
                mon.handle_key(msvcrt.getwch().lower())
            time.sleep(0.02)
    else:
        for line in sys.stdin:
            for k in line.strip().lower():
                mon.handle_key(k)
            if mon.stop.is_set():
                break


def run_raw(ser) -> None:
    stop = threading.Event()
    t0 = time.monotonic()

    def reader() -> None:
        while not stop.is_set():
            try:
                raw = ser.readline()
            except Exception as e:
                print(f"串口断开: {e}", flush=True)
                stop.set()
                return
            if raw:
                print(f"{time.monotonic() - t0:8.3f}  {raw.decode('ascii', 'replace').rstrip()}", flush=True)

    threading.Thread(target=reader, daemon=True).start()
    try:
        import msvcrt
    except ImportError:
        msvcrt = None
    try:
        while not stop.is_set():
            if msvcrt is not None:
                if msvcrt.kbhit():
                    ch = msvcrt.getwch()
                    if ch == "q":
                        break
                    ser.write(ch.encode("ascii", "ignore"))
                time.sleep(0.02)
            else:
                line = sys.stdin.readline()
                if not line or line.strip() == "q":
                    break
                ser.write(line.strip().encode("ascii", "ignore"))
    except KeyboardInterrupt:
        pass
    stop.set()


def list_ports() -> None:
    from serial.tools import list_ports as lp
    ports = list(lp.comports())
    if not ports:
        print("没有找到串口")
    for p in ports:
        tag = "  <-- RP2040" if p.vid == RP2040_VID else ""
        vidpid = f"{p.vid:04X}:{p.pid:04X}" if p.vid is not None else "----:----"
        print(f"{p.device:<12} {vidpid}  {p.description}{tag}")


def auto_port() -> str:
    from serial.tools import list_ports as lp
    found = [p.device for p in lp.comports() if p.vid == RP2040_VID]
    if len(found) == 1:
        return found[0]
    if not found:
        sys.exit("没找到 RP2040 串口（VID 2E8A）。用 --list 看看，或用 --port 指定。")
    sys.exit(f"找到多个 RP2040 串口 {found}，请用 --port 指定。")


def open_port(name: str):
    if name == "sim://":
        from fake_device import FakeDevice
        return FakeDevice()
    import serial
    ser = serial.Serial(name, 115200, timeout=0.1)
    ser.dtr = True
    return ser


def main() -> None:
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--list", action="store_true", help="列出串口后退出")
    ap.add_argument("--port", help="串口名，如 COM5、/dev/serial/by-id/...，或 sim://")
    ap.add_argument("--leds", choices=LED_MODES, default="mirror", help="初始灯模式")
    ap.add_argument("--no-heartbeat", action="store_true", help="启动时不发心跳")
    ap.add_argument("--duration", type=float, help="运行多少秒后自动退出")
    ap.add_argument("--raw", action="store_true",
                    help="原始模式：原样显示设备输出，按键原样发送，q 退出")
    args = ap.parse_args()

    if args.list:
        list_ports()
        return
    port = args.port or auto_port()
    ser = open_port(port)
    try:
        if args.raw:
            print(f"打开 {port}（原始模式，q 退出）")
            run_raw(ser)
        else:
            print(f"打开 {port}  （按 q 退出，m 切换灯模式，h 开关心跳，i/x/b 发命令）")
            Monitor(ser, args.leds, not args.no_heartbeat).run(args.duration)
    finally:
        ser.close()


if __name__ == "__main__":
    main()
