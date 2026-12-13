# arm_handler

7 轴遥操作主臂手柄上的按键，包括 1 个离合键和 6 个功能键。手柄里的 RP2040-Zero 通过 USB 串口连接主机，主机端用 Python 库 `arm_handle` 读取按键和离合状态。

| 目录 | 内容 |
|---|---|
| `arm_handle/` | 主机库（Python ≥ 3.10，依赖 pyserial） |
| `examples/clutch_check.py` | 读取离合状态的示例 |
| `linux/99-arm-handle.rules` | udev 规则 |
| `tools/handle_monitor.py` | 串口调试工具 |
| `firmware/` | RP2040 固件和串口协议，见 [firmware/README.md](firmware/README.md) |
| `tests/` | 单元测试 |

## Linux 配置

```bash
pip install -e .
sudo cp linux/99-arm-handle.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout $USER     # 重新登录后生效
```

udev 规则的作用：禁止 ModemManager 探测手柄串口，并允许 dialout 组访问。

插上手柄后，`/dev/serial/by-id/` 下会出现 `usb-PINE-Lab_Arm_Handle_<序列号>-if00`。

## 代码示例

```python
from arm_handle import Handle

with Handle() as handle:            # 后台线程自动查找手柄、读取数据、断线重连
    while running:
        h = handle.get_state()      # 返回内存快照，不阻塞
        if h['clutch'] == 'follow':
            ...
        else:
            ...
```

`get_state()` 返回的字段：

| 字段 | 说明 |
|---|---|
| `connected` | 链路是否正常 |
| `clutch` | `'follow'` 或 `'hold'` |
| `clutch_epoch` | 离合状态每变一次加 1 |
| `clutch_changed_at` | 最近一次变化的时间，`time.monotonic()` |
| `hold_reason` | 保持原因：`startup` / `button` / `timeout` / `reboot` / `disconnected`；跟随时为 `None` |
| `buttons` | 各键是否按下，0 号是离合，1～6 是 F1～F6 |
| `counts` | 各键累计按下次数 |
| `last_rx` | 最后一次收到数据的时间，`time.monotonic()` |

其他接口：

- `Handle(port=None, serial_number=None)`：指定串口路径或序列号，默认自动查找。
- `set_led(idx, on)`：控制功能键 1～6 的灯。离合灯由库控制，跟随时亮。

离合规则：

- 启动时为保持，每按一次离合键，在保持和跟随之间切换。
- 断线、数据超过 100 ms 未更新或手柄重启时，强制切换为保持；恢复后仍保持，需再按一次才回到跟随。

## 工具

```bash
python3 examples/clutch_check.py               # 打印离合变化和循环耗时
python3 tools/handle_monitor.py                # 查看原始串口数据，按 q 退出
python3 -m unittest discover -s tests          # 单元测试
```
