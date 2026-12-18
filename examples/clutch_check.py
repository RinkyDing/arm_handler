"""离合示例：200 Hz 循环读取手柄，打印离合变化和循环耗时。

    python examples/clutch_check.py          只用手柄
    python examples/clutch_check.py --sim    同时连接 mit_arm_control 模拟后端
"""

from __future__ import annotations

import argparse
import logging
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from arm_handle import Handle

PERIOD_S = 0.005
CLUTCH = 0  # F0


class Clutch:
    """按一下切换一次，断线时切回保持。"""

    def __init__(self, state: dict):
        self.follow = False
        self._last = state["counts"][CLUTCH]

    def update(self, state: dict) -> bool:
        n = state["counts"][CLUTCH]
        if not state["connected"]:
            self.follow = False
        elif (n - self._last) % 2:
            self.follow = not self.follow
        self._last = n
        return self.follow


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--port", help="手柄串口，不填自动查找")
    p.add_argument("--sim", action="store_true", help="同时连接 mit_arm_control 模拟后端")
    p.add_argument("--socket", default="/tmp/mit-arm-control.sock")
    p.add_argument("--duration", type=float, default=0, help="运行秒数，0 表示直到 Ctrl+C")
    a = p.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s")
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")

    if a.sim:
        from mit_arm_control import ArmClient
        with ArmClient(a.socket) as client:
            state = client.get_state()
            if state["backend"] != "simulation":
                raise RuntimeError("--sim 只用于模拟后端，不会连接实机")
            state = client.arm()
            names = state["joint_names"]
            hold = {n: dict(q_des=state["feedback"][n]["q"], dq_des=0., kp=2., kd=.1, tau_ff=0.)
                    for n in names}
            try:
                run(a, lambda: client.submit(hold))
            finally:
                result = client.stop()
                print("Stop confirmed:", result["stop_confirmed"])
    else:
        run(a, lambda: None)


def run(a, every_loop) -> None:
    with Handle(port=a.port) as handle:
        begin = time.monotonic()
        next_t = last_loop_t = begin
        next_report = begin + 1.0
        last_connected = last_follow = None
        clutch = Clutch(handle.get_state())
        loops = slow20 = slow50 = 0
        worst_loop = worst_get = 0.0
        try:
            while not a.duration or time.monotonic() - begin < a.duration:
                t0 = time.perf_counter()
                h = handle.get_state()
                worst_get = max(worst_get, time.perf_counter() - t0)

                now = time.monotonic()
                if h["connected"] != last_connected:
                    last_connected = h["connected"]
                    print(f"{now - begin:9.3f}  链路 {'正常' if h['connected'] else '断开'}")
                follow = clutch.update(h)
                if follow != last_follow:
                    last_follow = follow
                    print(f"{now - begin:9.3f}  离合 -> {'跟随' if follow else '保持'}")
                handle.set_led(CLUTCH, follow)
                every_loop()

                loops += 1
                dt = now - last_loop_t
                last_loop_t = now
                worst_loop = max(worst_loop, dt)
                slow20 += dt > 0.020
                slow50 += dt > 0.050
                if now >= next_report:
                    print(f"{now - begin:9.3f}  {loops} 圈/s  最慢一圈 {worst_loop * 1000:.1f} ms  "
                          f"get_state 最慢 {worst_get * 1e6:.0f} us  >20ms:{slow20} >50ms:{slow50}  "
                          f"按下={[f'F{i}' for i, b in enumerate(h['buttons']) if b]}  计数={h['counts']}")
                    loops = 0
                    worst_loop = worst_get = 0.0
                    next_report += 1.0

                next_t += PERIOD_S
                delay = next_t - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_t = time.monotonic()
        except KeyboardInterrupt:
            pass
    print(f"累计：>20 ms 的圈 {slow20} 次，>50 ms 的圈 {slow50} 次")


if __name__ == "__main__":
    main()
