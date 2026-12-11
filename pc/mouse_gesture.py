#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32S3 体感鼠标 —— 电脑端监视器 + 手势执行器

做两件事：
  1) 监视鼠标按键：左/右键 按下、松开 一有变化就打一行
  2) 监视自定义手势报告（Report ID=2）：打印事件，命中映射就执行
     打开应用 / 最小化 / 关闭窗口

依赖装在 pc/libs 里（不污染系统 Python），脚本自己把它加进 sys.path。
首次使用：双击 setup.bat（或 python -m pip install --target libs hidapi pyserial）

用法：
  run.bat                      HID 通道（默认）
  run.bat --serial COM3        串口通道（BLE HID 拿不到报告时兜底）
  run.bat --list               列出能看到的 HID 设备
  run.bat --dry-run            只打印，不执行动作
  run.bat --verbose            连位移 dx/dy 也打出来
  run.bat --simulate 3         不接设备，试编号 3 的动作
"""

import argparse
import json
import os
import platform
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "libs"))

# 描述符里写的是 0xE502/0xA111，但 Windows 对 BLE HID 的 PnP ID 是字节反着读的，
# 实际枚举出来是 0x02E5/0x11A1（两个都试，实在不行还有产品名兜底）
VID_PID_CANDIDATES = [(0x02E5, 0x11A1), (0xE502, 0xA111)]
VID = VID_PID_CANDIDATES[0][0]
PID = VID_PID_CANDIDATES[0][1]

MAGIC = 0xA5
EVT_NAME = {
    0x00: "NONE",
    0x01: "LEARN_START",
    0x02: "LEARN_DONE",
    0x03: "PLAY_START",
    0x04: "PLAY_DONE",
    0x05: "PAUSE",
    0x06: "RESUME",
}
EVT_DESC = {
    0x01: "开始学习手势",
    0x02: "学习结束",
    0x03: "开始识别手势",
    0x04: "识别完成",
    0x05: "鼠标暂停",
    0x06: "鼠标恢复",
    0x0A: "灵敏度变化",
}
EVT_LEARN_START = 0x01
EVT_LEARN_DONE = 0x02
EVT_PLAY_START = 0x03
EVT_PLAY_DONE = 0x04
EVT_PAUSE = 0x05
EVT_RESUME = 0x06
EVT_BTN = 0x07
EVT_SLOT_DEL = 0x08
EVT_SYNC = 0x09
EVT_SENS = 0x0A

BTN_BITS = [(0x01, "左键"), (0x02, "右键"), (0x04, "中键")]

IS_WIN = platform.system() == "Windows"
_print_lock = threading.Lock()


SINK = None        # GUI 会把它设成一个接收字符串的函数，终端就不再输出
EVENT_HOOK = None  # GUI 用它拿到结构化事件 (evt, args)
TRAJ_HOOK = None   # GUI 用它拿轨迹分块 (slot, [(x,z), ...])


def say(msg):
    with _print_lock:
        if SINK is not None:
            try:
                SINK(msg)
            except Exception:
                pass
            return
        try:
            print(msg, flush=True)
        except UnicodeEncodeError:
            print(msg.encode("gbk", "replace").decode("gbk", "replace"), flush=True)


# ---------------- 映射表 ----------------

def load_mapping(path):
    with open(path, "r", encoding="utf-8-sig") as f:
        raw = json.load(f)
    return {str(k): v for k, v in raw.items() if not str(k).startswith("_")}


# ---------------- 动作 ----------------

def do_action(cfg, dry=False):
    action = str(cfg.get("action", "")).lower()
    target = cfg.get("target", "")
    name = cfg.get("name", action)

    if dry:
        say(f"    [dry-run] 应该是: {name}")
        return

    try:
        if action == "launch":
            os.startfile(target) if IS_WIN else subprocess.Popen(target, shell=True)

        elif action == "url":
            import webbrowser
            webbrowser.open(target)

        elif action == "text":
            type_text(target)

        elif action == "voice":
            voice_input()

        elif action == "keys":
            send_keys(target)

        elif action in ("minimize", "close") and IS_WIN:
            import ctypes
            hwnd = ctypes.windll.user32.GetForegroundWindow()
            if action == "minimize":
                ctypes.windll.user32.ShowWindow(hwnd, 6)                     # SW_MINIMIZE
            else:
                ctypes.windll.user32.PostMessageW(hwnd, 0x0010, 0, 0)        # WM_CLOSE
        else:
            say(f"    未知动作或平台不支持: {action}")

    except Exception as e:
        say(f"    执行失败: {e}")


VK_MAP = {
    "ctrl": 0x11, "control": 0x11, "alt": 0x12, "shift": 0x10, "win": 0x5B,
    "esc": 0x1B, "escape": 0x1B, "tab": 0x09, "enter": 0x0D, "return": 0x0D,
    "space": 0x20, "backspace": 0x08, "bs": 0x08,
    "del": 0x2E, "delete": 0x2E, "ins": 0x2D, "insert": 0x2D,
    "home": 0x24, "end": 0x23, "pgup": 0x21, "pageup": 0x21,
    "pgdn": 0x22, "pagedown": 0x22,
    "up": 0x26, "down": 0x28, "left": 0x25, "right": 0x27,
    "caps": 0x14, "print": 0x2C, "pause": 0x13,
    "f1": 0x70, "f2": 0x71, "f3": 0x72, "f4": 0x73, "f5": 0x74, "f6": 0x75,
    "f7": 0x76, "f8": 0x77, "f9": 0x78, "f10": 0x79, "f11": 0x7A, "f12": 0x7B,
}


def _key_down(vk):
    import ctypes
    ctypes.windll.user32.keybd_event(vk, 0, 0, 0)


def _key_up(vk):
    import ctypes
    ctypes.windll.user32.keybd_event(vk, 0, 0x0002, 0)


def send_keys(spec):
    """自定义按键序列

    写法（用 | 分步）：
        ctrl+s                    单个组合
        win+r | wait:600 | text:cmd | enter
        ctrl+shift+esc            多键同时按
        del                       单个键
    支持的键名：ctrl alt shift win esc tab enter space del ins home end
              pgup pgdn up down left right f1~f12 以及 a~z 0~9
    特殊步骤：wait:500（等 500ms）、text:xxx（粘贴一段文字）
    """
    if not IS_WIN:
        say("自定义按键仅支持 Windows")
        return

    steps = [s.strip() for s in spec.split("|") if s.strip()]
    if not steps:
        raise ValueError("按键序列是空的")

    for step in steps:
        low = step.lower()

        if low.startswith("wait:"):
            time.sleep(float(low.split(":", 1)[1]) / 1000.0)
            continue

        if low.startswith("text:"):
            type_text(step.split(":", 1)[1])
            continue

        combo = [k.strip().lower() for k in step.split("+") if k.strip()]
        vks = []
        for k in combo:
            vk = VK_MAP.get(k)
            if vk is None and len(k) == 1:
                vk = ord(k.upper())
            if vk is None:
                raise ValueError(f"不认识的键: {k}")
            vks.append(vk)

        for vk in vks:
            _key_down(vk)
        for vk in reversed(vks):
            _key_up(vk)
        time.sleep(0.05)


def voice_input():
    """唤起 Windows 语音输入（Win + H），光标所在输入框会开始听写"""
    if not IS_WIN:
        say("语音输入仅支持 Windows")
        return

    import ctypes
    from ctypes import wintypes

    user32 = ctypes.windll.user32
    user32.keybd_event.argtypes = [wintypes.BYTE, wintypes.BYTE, wintypes.DWORD, ctypes.c_size_t]

    VK_LWIN, VK_H, KEYUP = 0x5B, 0x48, 0x0002
    user32.keybd_event(VK_LWIN, 0, 0, 0)
    user32.keybd_event(VK_H, 0, 0, 0)
    user32.keybd_event(VK_H, 0, KEYUP, 0)
    user32.keybd_event(VK_LWIN, 0, KEYUP, 0)


def type_text(text):
    """往当前焦点窗口粘一段文字（剪贴板 + Ctrl+V）

    注意：Win64 上必须给 GlobalAlloc/GlobalLock 声明 restype，
    否则句柄被截成 32 位，SetClipboardData 写空指针 -> access violation
    """
    if not IS_WIN:
        say("输入文字仅支持 Windows")
        return

    import ctypes
    from ctypes import wintypes

    user32 = ctypes.windll.user32
    kernel32 = ctypes.windll.kernel32

    CF_UNICODETEXT = 13
    GMEM_MOVEABLE = 0x0002

    kernel32.GlobalAlloc.restype = wintypes.HGLOBAL
    kernel32.GlobalAlloc.argtypes = [wintypes.UINT, ctypes.c_size_t]
    kernel32.GlobalLock.restype = wintypes.LPVOID
    kernel32.GlobalLock.argtypes = [wintypes.HGLOBAL]
    kernel32.GlobalUnlock.argtypes = [wintypes.HGLOBAL]
    user32.OpenClipboard.argtypes = [wintypes.HWND]
    user32.SetClipboardData.restype = wintypes.HANDLE
    user32.SetClipboardData.argtypes = [wintypes.UINT, wintypes.HANDLE]
    user32.keybd_event.argtypes = [wintypes.BYTE, wintypes.BYTE, wintypes.DWORD, ctypes.c_size_t]

    data = text.encode("utf-16-le") + b"\x00\x00"

    if not user32.OpenClipboard(None):
        raise RuntimeError("打不开剪贴板（被别的程序占用）")

    try:
        user32.EmptyClipboard()
        h = kernel32.GlobalAlloc(GMEM_MOVEABLE, len(data))
        if not h:
            raise RuntimeError("GlobalAlloc 失败")

        p = kernel32.GlobalLock(h)
        if not p:
            raise RuntimeError("GlobalLock 失败")

        ctypes.memmove(p, data, len(data))
        kernel32.GlobalUnlock(h)

        if not user32.SetClipboardData(CF_UNICODETEXT, h):
            raise RuntimeError("SetClipboardData 失败")
    finally:
        user32.CloseClipboard()

    time.sleep(0.06)
    VK_CONTROL, VK_V, KEYUP = 0x11, 0x56, 0x0002
    user32.keybd_event(VK_CONTROL, 0, 0, 0)
    user32.keybd_event(VK_V, 0, 0, 0)
    user32.keybd_event(VK_V, 0, KEYUP, 0)
    user32.keybd_event(VK_CONTROL, 0, KEYUP, 0)


# ---------------- 报文解析 ----------------

def parse_gesture(d):
    """返回 (evt, [arg0..arg3]) 或 None；兼容带/不带 Report ID"""
    n = len(d)
    base = None
    if n >= 2 and d[0] == MAGIC:
        base = 1
    elif n >= 3 and d[1] == MAGIC:
        base = 2

    if base is None:
        return None
    args = []
    for i in range(4):
        idx = base + 1 + i
        args.append(d[idx] if idx < n else 0)
    return d[base], args


def parse_traj(d):
    """轨迹分块

    0x30：每点 2 字节 int8（模板回传，归一化后的数据）
    0x31：每点 4 字节 int16（实时预览，原始 0.1 度，精度高不会画成台阶）
    返回 (slot, [(x, z), ...]) 或 None
    """
    n = len(d)
    base = None
    wide = False

    if n >= 6 and d[0] == 0xA5 and d[1] in (0x30, 0x31):
        base = 2
        wide = (d[1] == 0x31)
    elif n >= 7 and d[0] == 3 and d[1] == 0xA5 and d[2] in (0x30, 0x31):
        base = 3
        wide = (d[2] == 0x31)

    if base is None:
        return None

    slot = d[base]
    cnt = d[base + 2]
    pts = []

    if wide:
        for i in range(cnt):
            idx = base + 3 + i * 4
            if idx + 3 >= n:
                break
            x = d[idx] | (d[idx + 1] << 8)
            z = d[idx + 2] | (d[idx + 3] << 8)
            if x > 32767:
                x -= 65536
            if z > 32767:
                z -= 65536
            pts.append((x, z))
    else:
        for i in range(cnt):
            idx = base + 3 + i * 2
            if idx + 1 >= n:
                break
            x = d[idx] - 256 if d[idx] > 127 else d[idx]
            z = d[idx + 1] - 256 if d[idx + 1] > 127 else d[idx + 1]
            pts.append((x, z))

    return slot, pts


def parse_mouse(d):
    """返回 (buttons, dx, dy) 或 None"""
    if len(d) >= 4 and d[0] == 1:      # 带 Report ID
        return d[1], d[2], d[3]
    if len(d) >= 3 and d[0] != MAGIC:  # 不带 ID
        return d[0], d[1], d[2]
    return None


# ---------------- 事件处理 ----------------

BTN_FROM_BIT = {0x01: "左键", 0x02: "右键", 0x04: "中键"}


def on_gesture(evt, args, mapping, dry):
    arg0 = args[0] if args else 0

    if EVENT_HOOK is not None:
        try:
            EVENT_HOOK(evt, args)
        except Exception:
            pass

    # 按键事件（来自自定义报告，不依赖系统独占的鼠标集合）
    if evt == EVT_BTN:
        bit = args[0] if args else 0
        state = args[1] if len(args) > 1 else 0
        say(f"[按键] {BTN_FROM_BIT.get(bit, f'0x{bit:02X}')} {'按下' if state else '松开'}")
        return

    desc = EVT_DESC.get(evt, "未知事件")
    name = EVT_NAME.get(evt, f"0x{evt:02X}")
    say(f"[手势] {name} ({desc}) arg={arg0}")

    if evt != EVT_PLAY_DONE:
        return

    cfg = mapping.get(str(arg0))
    if not cfg:
        say(f"    (手势 {arg0} 没在 gestures.json 里配置)")
        return
    say(f"    >>> 触发: {cfg.get('name', cfg.get('action'))}")
    do_action(cfg, dry)


class ButtonWatcher:
    """把按键位变化翻成「左键 按下 / 松开」这样的行"""

    def __init__(self):
        self.last = 0

    def update(self, bits):
        for bit, name in BTN_BITS:
            now = bool(bits & bit)
            before = bool(self.last & bit)
            if now != before:
                say(f"[按键] {name} {'按下' if now else '松开'}")
        self.last = bits


# ---------------- HID 读取线程 ----------------

class HidReader(threading.Thread):
    def __init__(self, dev_path, mapping, dry, verbose):
        super().__init__(daemon=True)
        self.dev_path = dev_path
        self.mapping = mapping
        self.dry = dry
        self.verbose = verbose
        self.buttons = ButtonWatcher()
        self.stop_evt = threading.Event()
        self.failed = False        # 读不了被放弃（比如鼠标集合，系统独占）

    def stop(self):
        self.stop_evt.set()

    def run(self):
        import hid
        fails = 0
        while fails < 5 and not self.stop_evt.is_set():
            dev = hid.device()
            try:
                dev.open_path(self.dev_path)
            except Exception as e:
                say(f"[HID] 打开失败: {e}")
                fails += 1
                time.sleep(2)
                continue

            try:
                while not self.stop_evt.is_set():
                    d = dev.read(64, timeout_ms=200)
                    if not d:
                        continue

                    t = parse_traj(d)
                    if t:
                        if TRAJ_HOOK is not None:
                            try:
                                TRAJ_HOOK(t[0], t[1])
                            except Exception:
                                pass
                        continue

                    g = parse_gesture(d)
                    if g:
                        on_gesture(g[0], g[1], self.mapping, self.dry)
                        continue

                    m = parse_mouse(d)
                    if m:
                        bits, dx, dy = m
                        self.buttons.update(bits)
                        if self.verbose and (dx or dy):
                            say(f"          dx={dx} dy={dy}")
                        continue

                    if self.verbose:
                        say(f"[RAW] {bytes(d).hex()}")
            except (OSError, IOError) as e:
                fails += 1
                if fails == 1:
                    say(f"[HID] 集合读不了（{e}），跳过它（按键信息走自定义报告）")
                time.sleep(0.5)
            finally:
                try:
                    dev.close()
                except Exception:
                    pass
            time.sleep(1)

        if fails >= 5:
            self.failed = True


NAME_HINTS = ("jza", "esp32", "esp", "mouse")


def _desc(d):
    return (f"vid=0x{d.get('vendor_id', 0):04X} pid=0x{d.get('product_id', 0):04X} "
            f"usage_page=0x{d.get('usage_page', 0):04X} usage=0x{d.get('usage', 0):04X} "
            f"product={d.get('product_string')!r}")


def find_devices(vid=None, pid=None):
    """先按 VID/PID 找，找不到再按产品名猜，最后返回全部列表"""
    import hid
    devs = hid.enumerate(0, 0)          # 0,0 = 不过滤，列出系统里所有 HID

    if vid is not None and pid is not None:
        sel = [d for d in devs if d.get("vendor_id") == vid and d.get("product_id") == pid]
        return sel, devs

    for v, p in VID_PID_CANDIDATES:
        sel = [d for d in devs if d.get("vendor_id") == v and d.get("product_id") == p]
        if sel:
            return sel, devs

    # 很多 BLE HID 在 Windows 里 VID/PID 不是描述符里那个，退回按名字匹配
    sel = [d for d in devs
           if any(h in (d.get("product_string") or "").lower() for h in NAME_HINTS)]
    return sel, devs


def send_command(dev_path, code, slot, ser=None):
    """给设备发一条命令：1=学到该槽 2=删除 3=清空 4=上传轨迹 5=结束学习

    ser 不为空就走串口（"C <code> <slot>"），否则走 HID Output Report(4)
    """
    if ser is not None:
        try:
            ser.write(f"C {code} {slot}\n".encode())
            ser.flush()
            say(f"[命令] 串口发送 code={code} slot={slot + 1}")
            return True
        except Exception as e:
            say(f"[命令] 串口发送失败: {e}")
            return False

    import hid
    dev = hid.device()
    try:
        dev.open_path(dev_path)

        # 1) 先试 Output Report（Report ID=4）
        try:
            n = dev.write([4, 0xA5, code & 0xFF, slot & 0xFF, 0, 0, 0, 0, 0])
        except Exception:
            n = -1
        if n and n > 0:
            say(f"[命令] Output Report 写入 {n} 字节 code={code} slot={slot + 1}")
            return True

        # 2) 再试 Feature Report（Report ID=5）——Windows 对 BLE 多半只认这条
        try:
            n2 = dev.send_feature_report([5, 0xA5, code & 0xFF, slot & 0xFF, 0, 0, 0, 0, 0])
        except Exception as e:
            n2 = -1
            say(f"[命令] Feature Report 异常: {e}")
        if n2 and n2 > 0:
            say(f"[命令] Feature Report 写入 {n2} 字节 code={code} slot={slot + 1}")
            return True

        say("[命令] HID 两种写法都被拒绝，请用串口通道（USB）")
        return False
    except Exception as e:
        say(f"[命令] HID 发送失败: {e}")
        return False
    finally:
        try:
            dev.close()
        except Exception:
            pass


CMD_CHAR_UUID = "0000ffe1-0000-1000-8000-00805f9b34fb"


def ble_address_from_paths(devs):
    """从 HID 路径里抠出蓝牙地址（形如 ..._REV&1002_30eda0279055&Col01）"""
    import re
    for d in devs:
        p = d.get("path", "")
        p = p.decode(errors="ignore") if isinstance(p, (bytes, bytearray)) else str(p)
        m = re.search(r"_REV&[0-9A-Fa-f]{4}_([0-9A-Fa-f]{12})", p)
        if m:
            raw = m.group(1).upper()
            return ":".join(raw[i:i + 2] for i in range(0, 12, 2))
    return None


CMD_SVC_UUID = "0000ffe0-0000-1000-8000-00805f9b34fb"
CMD_CHAR_UUID = "0000ffe1-0000-1000-8000-00805f9b34fb"


def _addr_to_int(address):
    return int(address.replace(":", "").replace("-", ""), 16)


def send_command_ble(address, code, slot, timeout=6.0):
    """走自定义 GATT 服务（0xFFE0/0xFFE1）发命令。

    不用 bleak 的连接流程：它要求设备在广播里能被扫到，而设备一被系统当 HID 连着就不广播了。
    这里直接用 WinRT 按地址取 BluetoothLEDevice，再写特征值。
    """
    payload = bytes([0xA5, code & 0xFF, slot & 0xFF, 0, 0, 0, 0, 0])

    try:
        import asyncio
        from winrt.windows.devices.bluetooth import BluetoothLEDevice
        from winrt.windows.storage.streams import DataWriter
    except Exception as e:
        say(f"[命令] WinRT 不可用: {e}")
        return False

    async def go():
        dev = await BluetoothLEDevice.from_bluetooth_address_async(_addr_to_int(address))
        if dev is None:
            raise RuntimeError("设备未找到（蓝牙没连？）")

        res = await dev.get_gatt_services_async()
        if int(res.status) != 0:
            raise RuntimeError(f"枚举服务失败 status={res.status}")

        for s in res.services:
            if str(s.uuid).lower() != CMD_SVC_UUID:
                continue
            cres = await s.get_characteristics_async()
            for c in cres.characteristics:
                if str(c.uuid).lower() != CMD_CHAR_UUID:
                    continue
                w = DataWriter()
                w.write_bytes(payload)
                st = await c.write_value_with_result_async(w.detach_buffer())
                if int(st.status) != 0:
                    raise RuntimeError(f"写入被拒 status={st.status}")
                return

        raise RuntimeError("设备上没有 0xFFE1 特征：Windows 还在用旧的 GATT 缓存，"
                           "请到 设置-蓝牙和其他设备 里删除 JZA Mouse 后重新配对一次")

    try:
        asyncio.run(asyncio.wait_for(go(), timeout))
        say(f"[命令] BLE 写入成功 code={code} slot={slot + 1}")
        return True
    except Exception as e:
        say(f"[命令] BLE 写入失败: {e}")
        return False


def list_devices(vid=None, pid=None):
    try:
        sel, devs = find_devices(vid, pid)
    except ImportError:
        say("没找到 hidapi，先跑 setup.bat")
        return

    say(f"系统里共 {len(devs)} 个 HID 集合")
    say("")

    if not devs:
        say("一个都没有：hidapi 没读到任何 HID 设备（权限/驱动问题）")
        return

    for i, d in enumerate(devs):
        mark = " <<<" if d in sel else ""
        say(f"[{i:02d}] {_desc(d)}{mark}")
        say(f"     path={d['path']}")

    say("")
    if sel:
        say(f"自动选中 {len(sel)} 个（上面标 <<< 的），直接 run.bat 就能用")
    else:
        say("没自动认出目标设备。把上面列表发给开发者，")
        say("或者用 run.bat --vid 0xXXXX --pid 0xXXXX 手动指定")


def hid_monitor(mapping, dry, verbose, vid=None, pid=None):
    import hid  # noqa: F401
    sel, devs = find_devices(vid, pid)
    if not sel:
        say(f"没找到目标设备（系统里共 {len(devs)} 个 HID 集合）")
        say("先跑 run.bat --list 看列表，再用 --vid/--pid 指定")
        return

    paths = []
    for d in sel:
        if d["path"] not in paths:
            paths.append(d["path"])

    say(f"找到 {len(paths)} 个 HID 集合，开始监视（Ctrl+C 退出）")
    for p in paths:
        HidReader(p, mapping, dry, verbose).start()

    while True:
        time.sleep(1)


# ---------------- 串口通道 ----------------

def serial_monitor(port, mapping, dry, verbose, baud=115200):
    import serial

    say(f"打开串口 {port} @ {baud}")
    buttons = ButtonWatcher()

    while True:
        try:
            with serial.Serial(port, baud, timeout=1) as ser:
                while True:
                    line = ser.readline().decode("utf-8", "replace").strip()
                    if not line:
                        continue
                    if line.startswith("[HIDG]"):
                        p = line.split()
                        if len(p) >= 3:
                            on_gesture(int(p[1]), [int(p[2]), 0, 0, 0], mapping, dry)
                    elif verbose and line.startswith("[MOTION]"):
                        say(line)
        except Exception as e:
            say(f"串口异常: {e}，3s 后重试")
            time.sleep(3)


# ---------------- 入口 ----------------

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default=os.path.join(HERE, "gestures.json"))
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--vid", help="手动指定 VID，如 0xE502")
    ap.add_argument("--pid", help="手动指定 PID，如 0xA111")
    ap.add_argument("--serial", metavar="COMx")
    ap.add_argument("--simulate", type=int, metavar="ID")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    mapping = load_mapping(args.map)

    vid = int(args.vid, 0) if args.vid else None
    pid = int(args.pid, 0) if args.pid else None

    if args.list:
        list_devices(vid, pid)
        return

    if args.simulate is not None:
        on_gesture(EVT_PLAY_DONE, [args.simulate, 0, 0, 0], mapping, args.dry_run)
        return

    try:
        if args.serial:
            serial_monitor(args.serial, mapping, args.dry_run, args.verbose)
        else:
            hid_monitor(mapping, args.dry_run, args.verbose, vid, pid)
    except KeyboardInterrupt:
        say("\n退出")
    except ImportError as e:
        say(f"缺模块: {e}\n先跑 setup.bat")


if __name__ == "__main__":
    main()
