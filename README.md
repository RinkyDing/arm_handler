# arm_handler

7 轴遥操作主臂手柄的 Python 库 `arm_handle`，用来读取 7 个按键（F0–F6）、控制按键灯。

## 安装

```bash
git clone https://github.com/RinkyDing/arm_handler.git
cd arm_handler
pip install -e .
```

## 用法

```python
from arm_handle import Handle

with Handle() as handle:
    s = handle.get_state()      # 读按键，不阻塞
    handle.set_led(0, True)     # 点亮 F0 的灯
```

`Handle()` 自动查找手柄，断线自动重连。也可以指定串口 `Handle(port='/dev/ttyACM0')`，或用 `Handle(serial_number='...')` 指定某一个手柄。

不用 `with` 时，调用 `start()` 和 `close()`。

### `get_state()`

| 字段 | 类型 | 说明 |
|---|---|---|
| `connected` | bool | 是否连接正常 |
| `counts` | list[int] | 每个键累计按下的次数 |
| `buttons` | list[bool] | 每个键当前是否按下 |
| `changed_at` | float / None | 最近一次按下或松开的时间（`time.monotonic()`） |

列表下标 0–6 对应 F0–F6。

`counts` 从程序启动时的 0 开始，手柄重启不清零，断线期间的按键不计入。

### `set_led(idx, on)`

控制按键灯，`idx` 0–6 对应 F0–F6。

## 离合示例

F0 按一下切换一次，断线时建议切回保持：

```python
follow = False
last = handle.get_state()['counts'][0]

while running:
    s = handle.get_state()
    n = s['counts'][0]
    if not s['connected']:
        follow = False
    elif (n - last) % 2:
        follow = not follow
    last = n
    handle.set_led(0, follow)
    ...
```

完整示例：[examples/clutch_check.py](examples/clutch_check.py)

## Linux 配置

```bash
sudo cp linux/99-arm-handle.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout $USER     # 重新登录后生效
```

用 VMware 时，建议把手柄设为总是连接到虚拟机。

## 测试

```bash
python examples/clutch_check.py     # 实时显示按键和离合状态
```
