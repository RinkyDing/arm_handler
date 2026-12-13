from __future__ import annotations

import os
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from arm_handle import handle as hm
from arm_handle.handle import ClutchLogic, Handle, parse_status


class ParseStatusTest(unittest.TestCase):
    def test_valid(self):
        self.assertEqual(parse_status("S,12,0a1b2c3d,5,1,0,3,0,0,0,0"),
                         (12, "0a1b2c3d", 5, [1, 0, 3, 0, 0, 0, 0]))

    def test_invalid(self):
        for line in [
            "S,1,0a1b2c3d,0",
            "X,1,0a1b2c3d,0,0",
            "S,1,0a1b2c,0,0",
            "S,1,zzzzzzzz,0,0",
            "S,70000,0a1b2c3d,0,0",
            "S,1,0a1b2c3d,0,70000",
            "S,1,0a1b2c3d,4,0,0",
            "S,1,0a1b2c3d,g,0",
            "S,-1,0a1b2c3d,0,0",
        ]:
            with self.assertRaises(ValueError, msg=line):
                parse_status(line)


class ClutchLogicTest(unittest.TestCase):
    def setUp(self):
        self.c = ClutchLogic(now=0.0)

    def test_startup_hold_and_first_line_only_rebases(self):
        self.assertEqual((self.c.clutch, self.c.hold_reason, self.c.epoch), ("hold", "startup", 0))
        self.c.on_status("a", 5, 1.0)
        self.assertEqual((self.c.clutch, self.c.epoch), ("hold", 0))

    def test_odd_delta_toggles_even_does_not(self):
        self.c.on_status("a", 0, 1.0)
        self.c.on_status("a", 1, 2.0)
        self.assertEqual((self.c.clutch, self.c.epoch, self.c.changed_at), ("follow", 1, 2.0))
        self.assertIsNone(self.c.hold_reason)
        self.c.on_status("a", 1, 2.1)
        self.assertEqual(self.c.epoch, 1)
        self.c.on_status("a", 3, 3.0)
        self.assertEqual((self.c.clutch, self.c.epoch), ("follow", 1))
        self.c.on_status("a", 6, 4.0)
        self.assertEqual((self.c.clutch, self.c.hold_reason, self.c.epoch), ("hold", "button", 2))

    def test_counter_wrap(self):
        self.c.on_status("a", 65535, 1.0)
        self.c.on_status("a", 0, 2.0)
        self.assertEqual(self.c.clutch, "follow")
        self.c.on_status("a", 2, 3.0)
        self.assertEqual((self.c.clutch, self.c.epoch), ("follow", 1))

    def test_link_lost_forces_hold_and_needs_new_press(self):
        self.c.on_status("a", 0, 1.0)
        self.c.on_status("a", 1, 2.0)
        self.c.on_link_lost("timeout", 3.0)
        self.assertEqual((self.c.clutch, self.c.hold_reason, self.c.epoch, self.c.changed_at),
                         ("hold", "timeout", 2, 3.0))
        self.c.on_status("a", 2, 4.0)
        self.assertEqual((self.c.clutch, self.c.epoch), ("hold", 2))
        self.c.on_status("a", 3, 5.0)
        self.assertEqual((self.c.clutch, self.c.epoch), ("follow", 3))

    def test_link_lost_while_hold_does_not_change_epoch(self):
        self.c.on_status("a", 0, 1.0)
        self.c.on_link_lost("disconnected", 2.0)
        self.assertEqual((self.c.clutch, self.c.hold_reason, self.c.epoch, self.c.changed_at),
                         ("hold", "startup", 0, 0.0))

    def test_reboot_forces_hold(self):
        self.c.on_status("a", 10, 1.0)
        self.c.on_status("a", 11, 2.0)
        self.c.on_status("b", 0, 3.0)
        self.assertEqual((self.c.clutch, self.c.hold_reason, self.c.epoch), ("hold", "reboot", 2))
        self.c.on_status("b", 1, 4.0)
        self.assertEqual(self.c.clutch, "follow")


class FakeSerial:
    def __init__(self, n=7, boot="0a1b2c3d"):
        self.boot = boot
        self.counts = [0] * n
        self.mask = 0
        self.paused = False
        self.broken = False
        self.written: list[bytes] = []
        self.closed = False
        self._seq = 0
        self._buf = b""
        self._cv = threading.Condition()
        self._stop = threading.Event()
        threading.Thread(target=self._emit_loop, daemon=True).start()

    def press(self, idx=0):
        with self._cv:
            self.counts[idx] = (self.counts[idx] + 1) & 0xFFFF

    def _emit_loop(self):
        while not self._stop.is_set():
            time.sleep(0.010)
            with self._cv:
                if self.paused:
                    continue
                cs = ",".join(map(str, self.counts))
                self._buf += f"S,{self._seq},{self.boot},{self.mask:x},{cs}\n".encode()
                self._seq = (self._seq + 1) & 0xFFFF
                self._cv.notify_all()

    @property
    def in_waiting(self):
        if self.broken:
            raise OSError("device gone")
        return len(self._buf)

    def read(self, n=1):
        with self._cv:
            if not self._buf:
                self._cv.wait(hm.READ_TIMEOUT_S)
            if self.broken:
                raise OSError("device gone")
            data, self._buf = self._buf[:n], self._buf[n:]
            return data

    def write(self, data):
        if self.broken:
            raise OSError("device gone")
        self.written.append(bytes(data))
        return len(data)

    def flush(self):
        pass

    def close(self):
        self.closed = True
        self._stop.set()

    def heartbeats(self):
        return [w for w in self.written if w.startswith(b"L,*,")]


class FakeHandle(Handle):
    def __init__(self):
        super().__init__()
        self.device: FakeSerial | None = None
        self.open_calls = 0

    def _try_open(self):
        self.open_calls += 1
        return self.device


def wait_until(cond, timeout=1.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.005)
    return False


class HandleTest(unittest.TestCase):
    def setUp(self):
        self._reopen = hm.REOPEN_S
        hm.REOPEN_S = 0.05
        self.h = FakeHandle()

    def tearDown(self):
        self.h.close()
        if self.h.device:
            self.h.device.close()
        hm.REOPEN_S = self._reopen

    def connect(self):
        self.h.device = FakeSerial()
        self.h.start()
        self.assertTrue(wait_until(lambda: self.h.get_state()["connected"]))

    def press_clutch(self):
        epoch = self.h.get_state()["clutch_epoch"]
        self.h.device.press(0)
        self.assertTrue(wait_until(lambda: self.h.get_state()["clutch_epoch"] != epoch))

    def test_no_device_does_not_raise(self):
        self.h.start()
        time.sleep(0.15)
        s = self.h.get_state()
        self.assertEqual((s["connected"], s["clutch"], s["hold_reason"]), (False, "hold", "startup"))
        self.assertEqual(s["buttons"], [False] * 7)
        self.assertEqual(s["counts"], [0] * 7)
        self.assertIsNone(s["last_rx"])
        self.assertGreaterEqual(self.h.open_calls, 2)

    def test_state_fields_and_copy(self):
        self.connect()
        s = self.h.get_state()
        self.assertEqual(set(s), {"connected", "clutch", "clutch_epoch", "clutch_changed_at",
                                  "hold_reason", "buttons", "counts", "last_rx"})
        s["buttons"][0] = True
        s["counts"].append(99)
        s2 = self.h.get_state()
        self.assertEqual(len(s2["counts"]), 7)
        self.assertFalse(s2["buttons"][0])
        self.assertLess(time.monotonic() - s2["last_rx"], 0.1)

    def test_buttons_reflect_mask(self):
        self.connect()
        self.h.device.mask = 0b1001
        self.assertTrue(wait_until(lambda: self.h.get_state()["buttons"][3]))
        self.assertEqual(self.h.get_state()["buttons"], [True, False, False, True, False, False, False])

    def test_clutch_toggle_and_led(self):
        self.connect()
        self.press_clutch()
        s = self.h.get_state()
        self.assertEqual((s["clutch"], s["clutch_epoch"], s["hold_reason"]), ("follow", 1, None))
        self.assertTrue(wait_until(lambda: self.h.device.heartbeats()[-1] == b"L,*,1\n"))
        self.h.set_led(3, True)
        self.assertTrue(wait_until(lambda: self.h.device.heartbeats()[-1] == b"L,*,9\n", 0.2))
        self.press_clutch()
        s = self.h.get_state()
        self.assertEqual((s["clutch"], s["clutch_epoch"], s["hold_reason"]), ("hold", 2, "button"))
        self.assertTrue(wait_until(lambda: self.h.device.heartbeats()[-1] == b"L,*,8\n", 0.2))

    def test_heartbeat_period(self):
        self.connect()
        n0 = len(self.h.device.heartbeats())
        time.sleep(0.55)
        n = len(self.h.device.heartbeats()) - n0
        self.assertTrue(4 <= n <= 7, n)

    def test_timeout_forces_hold_then_needs_new_press(self):
        self.connect()
        self.press_clutch()
        self.h.device.mask = 1
        self.h.device.paused = True
        self.assertTrue(wait_until(lambda: not self.h.get_state()["connected"], 0.5))
        s = self.h.get_state()
        self.assertEqual((s["clutch"], s["hold_reason"]), ("hold", "timeout"))
        self.assertEqual(s["buttons"], [False] * 7)
        self.h.device.press(0)
        self.h.device.paused = False
        self.assertTrue(wait_until(lambda: self.h.get_state()["connected"]))
        time.sleep(0.05)
        self.assertEqual(self.h.get_state()["clutch"], "hold")
        self.press_clutch()
        self.assertEqual(self.h.get_state()["clutch"], "follow")

    def test_unplug_and_replug(self):
        self.connect()
        self.press_clutch()
        old = self.h.device
        self.h.device = None
        old.broken = True
        self.assertTrue(wait_until(lambda: not self.h.get_state()["connected"]))
        s = self.h.get_state()
        self.assertEqual((s["clutch"], s["hold_reason"]), ("hold", "disconnected"))
        self.assertTrue(old.closed)
        self.h.device = FakeSerial(boot="deadbeef")
        self.assertTrue(wait_until(lambda: self.h.get_state()["connected"], 1.0))
        time.sleep(0.05)
        self.assertEqual(self.h.get_state()["clutch"], "hold")
        self.press_clutch()
        self.assertEqual(self.h.get_state()["clutch"], "follow")

    def test_reboot_detected(self):
        self.connect()
        self.press_clutch()
        with self.h.device._cv:
            self.h.device.boot = "12345678"
            self.h.device.counts = [0] * 7
        self.assertTrue(wait_until(lambda: self.h.get_state()["clutch"] == "hold"))
        self.assertEqual(self.h.get_state()["hold_reason"], "reboot")

    def test_garbage_lines_ignored(self):
        self.connect()
        with self.h.device._cv:
            self.h.device._buf += b"# hello\nS,1,2,3\n\xff\xfe\nI,0.2.0,7\n" + b"x" * 300
        time.sleep(0.1)
        self.press_clutch()
        self.assertEqual(self.h.get_state()["clutch"], "follow")

    def test_close_turns_leds_off(self):
        self.connect()
        dev = self.h.device
        self.h.close()
        self.assertEqual(dev.written[-1], b"L,*,0\n")
        self.assertTrue(dev.closed)

    def test_set_led_rejects_clutch_and_bad_index(self):
        for idx in (0, -1, 32, "1", 1.0):
            with self.assertRaises(ValueError):
                self.h.set_led(idx, True)

    def test_get_state_is_fast(self):
        self.connect()
        worst = 0.0
        for _ in range(20000):
            t0 = time.perf_counter()
            self.h.get_state()
            worst = max(worst, time.perf_counter() - t0)
        self.assertLess(worst, 0.005, f"get_state 最慢 {worst * 1e6:.0f} us")


if __name__ == "__main__":
    unittest.main()
