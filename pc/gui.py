#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32S3 体感鼠标 —— 图形界面（无控制台窗口）

左边：实时日志
右边：8 个手势槽位，每行可以
        命名 / 选动作 / 填参数
        [学] 让设备把下一个手势存到这个号
        [轨] 把设备里存的轨迹拉回来画出来
        [删] 删除这个号（连同 flash 里的数据）

设备端：
  长按中键         录 2 秒存到自动空位（也会在这里显示轨迹）
  双击中键         识别
  左+中            清空全部
"""

import json
import os
import queue
import sys
import threading
import time
import traceback
import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox, filedialog

import mouse_gesture as core

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, "gestures.json")

SLOTS = 8
SAMPLES = 200

ACTIONS = [
    ("不执行", "none"),
    ("打开应用", "launch"),
    ("打开网址", "url"),
    ("输入文字", "text"),
    ("语音输入(Win+H)", "voice"),
    ("自定义按键", "keys"),
    ("最小化前台", "minimize"),
    ("关闭前台", "close"),
]
ACTION_LABEL = {v: k for k, v in ACTIONS}

HELP_TEXT = """================ 设备按键 ================
中键 单击      暂停 / 恢复鼠标（暂停时左右键仍可用，方便双击图标）
中键 双击      识别手势（绿灯下做手势，命中就执行对应操作）
中键 长按      切换模式：指针模式（绿灯）←→ 滚轮模式（青灯）
                 滚轮模式下：左键向上滚、右键向下滚
左 + 右        重新校准陀螺（白灯呼吸 1.5 秒，期间别动）
中 + 右        串口打印当前状态
左 + 中        清空所有手势模板

指示灯：白=开机/校准  蓝呼吸=广播中  绿=已连接  红闪=刚断开
        品红快闪=MPU故障  黄呼吸=暂停  紫呼吸=录制中  青呼吸=滚轮模式

================ 手势槽位（右侧每一行） ================
名称        自己起名，会存进 gestures.json
动作        收到该手势时要做什么
参数        动作的参数（路径 / 网址 / 文字 / 按键序列）
[选]        挑一个 exe，自动把动作设为“打开应用”
[学]        让设备把下一个手势录到这一号（2 秒，边录边出预览曲线）
[轨]        查看这一号的手势轨迹（俯视二维曲线，绿点起点、红点终点）
[删]        删除这一号（设备 flash 里的模板一起删）

编号后面的 ● 表示该槽位已有模板

================ 动作类型 ================
打开应用        点 [选] 挑 exe；或右键快捷方式→属性→目标，复制路径；
                系统程序可直接填 notepad.exe / calc.exe
打开网址        填 URL，如 https://www.bilibili.com
输入文字        填要粘贴的文字（走剪贴板 + Ctrl+V，中文也支持）
                先把光标点进输入框再触发
语音输入        无参数，执行时按 Win+H 唤起系统听写；说完再触发一次结束
最小化前台      无参数
关闭前台        无参数，发 WM_CLOSE（不会强杀进程）
自定义按键      填按键序列，见下

---- 自定义按键写法（用 | 分步）----
ctrl+s                         单个组合键
ctrl+shift+esc                 多个修饰键 + 主键
del                            单个键
win+r | wait:600 | text:cmd | enter    多步序列
可用的键：
  ctrl alt shift win esc tab enter space backspace
  del ins home end pgup pgdn up down left right
  f1~f12  a~z  0~9
特殊步骤：
  wait:毫秒      等一下（例如 wait:600）
  text:文字      粘贴一段文字

================ 顶部工具条 ================
灵敏度滑条      0.30x ~ 3.00x，和固件里的基准灵敏度相乘，存在设备 flash 里
导出模板        把 8 条轨迹 + 名称 + 动作存成 JSON 备份
导入模板        从 JSON 写回设备（会覆盖对应槽位，导之前先导出）

================ 通道说明 ================
鼠标控制 / 按键事件 / 手势事件 / 轨迹：蓝牙 HID（无线）
学 / 删 / 轨迹 / 灵敏度 / 导入：蓝牙 GATT（0xFFE0、0xFFF0 自定义服务）
若 GATT 不通，可插 USB 点「连串口」，命令改走串口（也能看设备日志）

Windows 提示“没有 0xFFE1 特征”：说明系统还缓存着旧的服务表，
到 设置→蓝牙和其他设备 里删除 JZA Mouse，重新配对一次即可。

================ 日志 ================
上半栏只显示重要事件（学习、识别、触发了哪个动作、导入导出、异常）
下半栏是全部日志（按键、IMU 数据、HID 连接等）

================ 常见问题 ================
· 手势认不出来：动作幅度太小（<2.5°）会被拒绝；重学时保持 2 秒内完成，
  一次别做两遍。阈值在固件 dtw.h 的 DTW_THRESHOLD，认不出调大、误识别调小
· 鼠标自己往一边跑：左+右 重新校准；还不行看串口 ang_x/ang_z 是否在漂
· 双击图标失效：中键单击先暂停光标，再左键双击
"""



CMD_LEARN = 1
CMD_DELETE = 2
CMD_CLEAR = 3
CMD_UPLOAD = 4


class App:
    def __init__(self, root):
        self.root = root
        self.q = queue.Queue()
        self.mapping = {}
        self.readers = []
        self.mask = 0
        self.rows = []
        self.cmd_path = None
        self.ble_addr = None
        self.dead = set()       # 系统独占、读不了的集合，别再试
        self._sens_job = None
        self.preview = None
        self.preview_pts = []
        self._applying = False
        self.traj = {}          # slot -> [(x,z), ...]

        root.title("ESP32S3 体感鼠标 - 手势绑定")
        root.geometry("1120x620")
        root.minsize(980, 520)

        core.SINK = lambda m: self.q.put(m)
        core.EVENT_HOOK = lambda e, a: self.q.put(("__evt__", e, a))
        core.TRAJ_HOOK = lambda s, p: self.q.put(("__traj__", s, p))

        self.load_cfg()
        self.build_ui()
        self.refresh_devices()
        self.root.report_callback_exception = self.on_tk_error      # 别让异常被 pythonw 吃掉
        self.root.after(2500, self.supervise)
        self.root.after(80, self.poll)

    def supervise(self):
        """每 2.5 秒巡检一次：BLE 断过之后 HID 路径会变，reader 死掉就重建"""
        try:
            sel, devs = core.find_devices()
            addr = core.ble_address_from_paths(sel)
            if addr:
                self.ble_addr = addr

            for r in self.readers:
                if getattr(r, "failed", False):
                    self.dead.add(r.dev_path)

            want = {d["path"] for d in sel if d["path"] not in self.dead}
            alive = {r.dev_path for r in self.readers
                     if r.is_alive() and not getattr(r, "failed", False)}

            if want != alive:
                self.log_line(f"[HID] 集合变化，重建读取线程（{len(alive)} → {len(want)}）")
                self.refresh_devices()
        except Exception as e:
            self.log_line(f"[HID] 巡检异常: {e}")

        self.root.after(2500, self.supervise)   # 无论如何都继续巡检

    def on_tk_error(self, etype, value, tb):
        msg = "".join(traceback.format_exception(etype, value, tb))
        self.log_line("[异常] " + msg.strip().splitlines()[-1])
        with open(os.path.join(HERE, "gui_error.log"), "a", encoding="utf-8") as f:
            f.write(msg + "\n")

    # ---------------- 界面 ----------------
    def build_ui(self):
        top = ttk.Frame(self.root, padding=(8, 6))
        top.pack(fill="x")

        self.dev_label = ttk.Label(top, text="设备: 未连接")
        self.dev_label.pack(side="left")

        ttk.Button(top, text="刷新设备", command=self.refresh_devices).pack(side="right", padx=4)
        ttk.Button(top, text="清空日志", command=self.clear_log).pack(side="right", padx=4)
        ttk.Button(top, text="使用说明", command=self.show_help).pack(side="right", padx=4)

        self.ser = None
        self.combo = ttk.Combobox(top, width=10, state="readonly", values=self.list_ports())
        self.combo.pack(side="right", padx=4)
        self.com = ttk.Button(top, text="连串口", command=self.toggle_serial)
        self.com.pack(side="right", padx=4)

        bar = ttk.Frame(self.root, padding=(8, 4))
        bar.pack(fill="x")

        ttk.Label(bar, text="灵敏度").pack(side="left")
        self.sens_var = tk.DoubleVar(value=1.0)
        ttk.Scale(bar, from_=0.3, to=3.0, variable=self.sens_var, orient="horizontal",
                  length=220, command=self.on_sens).pack(side="left", padx=6)
        self.sens_lbl = ttk.Label(bar, text="1.00x", width=7)
        self.sens_lbl.pack(side="left")

        disp = getattr(self, "display_cfg", {})
        self.flip_v = tk.BooleanVar(value=bool(disp.get("flip_v", False)))
        self.flip_h = tk.BooleanVar(value=bool(disp.get("flip_h", False)))
        ttk.Checkbutton(bar, text="轨迹上下翻转", variable=self.flip_v).pack(side="left", padx=12)
        ttk.Checkbutton(bar, text="轨迹左右翻转", variable=self.flip_h).pack(side="left")

        ttk.Button(bar, text="导出模板", command=self.export_templates).pack(side="right", padx=4)
        ttk.Button(bar, text="导入模板", command=self.import_templates).pack(side="right", padx=4)

        body = ttk.Frame(self.root, padding=(8, 0))
        body.pack(fill="both", expand=True)

        left = ttk.LabelFrame(body, text="日志", padding=6)
        left.pack(side="left", fill="both", expand=True)

        ttk.Label(left, text="重要事件（学习 / 识别 / 执行 / 错误）",
                  foreground="#0a7d32").pack(anchor="w")
        self.log_imp = scrolledtext.ScrolledText(left, width=46, height=9, state="disabled",
                                                 font=("Consolas", 9))
        self.log_imp.pack(fill="x", pady=(0, 8))

        ttk.Label(left, text="全部日志", foreground="#666").pack(anchor="w")
        self.log = scrolledtext.ScrolledText(left, width=46, height=16, state="disabled",
                                             font=("Consolas", 9))
        self.log.pack(fill="both", expand=True)

        right = ttk.LabelFrame(body, text="手势槽位", padding=6)
        right.pack(side="right", fill="y", padx=(8, 0))

        head = ttk.Frame(right)
        head.pack(fill="x", pady=(0, 4))
        for text, w in (("编号", 8), ("名称", 12), ("动作", 11), ("参数", 24), ("", 12)):
            ttk.Label(head, text=text, width=w).pack(side="left", padx=2)

        for i in range(SLOTS):
            row = ttk.Frame(right)
            row.pack(fill="x", pady=2)

            name_lbl = ttk.Label(row, text=f"{i + 1}", width=3)
            name_lbl.pack(side="left", padx=(2, 0))

            circle = ttk.Label(row, text="●", width=2, foreground="#cccccc")
            circle.pack(side="left", padx=(0, 4))

            alias = ttk.Entry(row, width=12)
            alias.pack(side="left", padx=2)

            action = ttk.Combobox(row, width=11, state="readonly",
                                  values=[a[0] for a in ACTIONS])
            action.set(ACTIONS[0][0])
            action.pack(side="left", padx=2)

            target = ttk.Entry(row, width=24)
            target.pack(side="left", padx=2)

            ttk.Button(row, text="选", width=3,
                       command=lambda idx=i: self.pick_file(idx)).pack(side="left", padx=1)
            ttk.Button(row, text="学", width=3,
                       command=lambda idx=i: self.learn_slot(idx)).pack(side="left", padx=1)
            ttk.Button(row, text="轨", width=3,
                       command=lambda idx=i: self.show_slot_traj(idx)).pack(side="left", padx=1)
            ttk.Button(row, text="删", width=3,
                       command=lambda idx=i: self.delete_slot(idx)).pack(side="left", padx=1)

            self.rows.append({"label": name_lbl, "circle": circle, "alias": alias,
                              "action": action, "target": target})

        bottom = ttk.Frame(self.root, padding=8)
        bottom.pack(fill="x")
        ttk.Button(bottom, text="保存到 gestures.json", command=self.save_cfg).pack(side="left")
        ttk.Label(bottom, foreground="#666",
                  text="  长按中键=学习 / 双击中键=识别 / 左+中=清空").pack(side="left")

    # ---------------- 说明 ----------------
    def show_help(self):
        win = tk.Toplevel(self.root)
        win.title("使用说明")
        txt = scrolledtext.ScrolledText(win, width=78, height=30, wrap="word",
                                        font=("Microsoft YaHei", 9))
        txt.pack(padx=8, pady=8)
        txt.insert("1.0", HELP_TEXT)
        txt.configure(state="disabled")

    # ---------------- 串口通道 ----------------
    def list_ports(self):
        try:
            from serial.tools import list_ports
            return [p.device for p in list_ports.comports()]
        except Exception:
            return []

    def toggle_serial(self):
        if self.ser is not None:                     # 断开
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            self.com.config(text="连串口")
            self.log_line("[串口] 已断开，命令改走 HID")
            return

        port = self.combo.get()
        if not port:
            messagebox.showinfo("串口", "先选一个 COM 口（插 USB 才有）")
            return

        try:
            import serial
            self.ser = serial.Serial(port, 115200, timeout=0.5)
        except Exception as e:
            self.log_line(f"[串口] 打开失败: {e}")
            return

        self.com.config(text="断串口")
        self.log_line(f"[串口] 已连接 {port}，命令改走串口")
        threading.Thread(target=self.serial_loop, daemon=True).start()

    def serial_loop(self):
        ser = self.ser
        while ser is not None and ser.is_open:
            try:
                line = ser.readline().decode("utf-8", "replace").strip()
                if line:
                    self.q.put(line)
            except Exception:
                break
        self.q.put("[串口] 读取线程结束")

    # ---------------- 配置 ----------------
    def load_cfg(self):
        if not os.path.exists(CFG):
            return
        try:
            with open(CFG, "r", encoding="utf-8-sig") as f:
                raw = json.load(f)
        except Exception as e:
            print("读取 gestures.json 失败:", e)
            return

        self.display_cfg = raw.get("_display", {})

        for k, v in raw.items():
            if str(k).startswith("_"):
                continue
            self.mapping[str(k)] = v

    def apply_cfg_to_rows(self):
        for i in range(SLOTS):
            cfg = self.mapping.get(str(i + 1), {})
            r = self.rows[i]

            name = cfg.get("name", "")
            r["alias"].delete(0, "end")
            r["alias"].insert(0, name)

            r["action"].set(ACTION_LABEL.get(cfg.get("action", "none"), ACTIONS[0][0]))
            r["target"].delete(0, "end")
            r["target"].insert(0, cfg.get("target", ""))

    def save_cfg(self):
        data = {"_说明": "手势编号 -> 操作；action: launch/url/text/minimize/close",
                "_display": {"flip_v": self.flip_v.get(), "flip_h": self.flip_h.get()}}
        for i, r in enumerate(self.rows):
            label = r["action"].get()
            action = dict(ACTIONS).get(label, "none")
            alias = r["alias"].get().strip()
            target = r["target"].get().strip()

            if action == "none" and not alias:
                continue
            data[str(i + 1)] = {
                "name": alias or f"{i + 1}号",
                "action": action,
                "target": target,
            }

        with open(CFG, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)

        self.mapping.clear()
        for k, v in data.items():
            if not str(k).startswith("_"):
                self.mapping[k] = v

        self.log_line(f"[配置] 已保存 {len(data) - 1} 条手势绑定")

    # ---------------- 设备 ----------------
    def refresh_devices(self):
        for r in self.readers:
            try:
                r.stop()
            except Exception:
                pass
        self.readers = []

        try:
            sel, devs = core.find_devices()
        except Exception as e:
            self.dev_label.config(text=f"设备: hidapi 不可用 ({e})")
            return

        if not sel:
            self.dev_label.config(text=f"设备: 未找到（系统里 {len(devs)} 个 HID）")
            return

        seen = set()
        self.cmd_path = None
        for d in sel:
            if d["path"] in seen or d["path"] in self.dead:
                continue
            seen.add(d["path"])
            if d.get("usage_page") in (0x00FF, 0xFF00) and self.cmd_path is None:
                self.cmd_path = d["path"]

            reader = core.HidReader(d["path"], self.mapping, False, False)
            reader.start()
            self.readers.append(reader)

        if self.cmd_path is None and sel:
            self.cmd_path = sel[0]["path"]

        addr = core.ble_address_from_paths(sel)
        if addr:
            self.ble_addr = addr
            # 连上就主动问一次状态：设备会回位图并推送所有模板轨迹
            threading.Thread(target=lambda: core.send_command_ble(addr, 8, 0),
                             daemon=True).start()
            self.log_line("[设备] 已连接，正在读取模板…")

        self.dev_label.config(text=f"设备: 已连接 {len(seen)} 个集合")

    def send_cmd(self, code, slot):
        if self.ser is not None:
            self.log_line(f"[命令] 通道=串口 code={code} slot={slot + 1}")
            ser = self.ser
            threading.Thread(target=lambda: core.send_command(None, code, slot, ser=ser),
                             daemon=True).start()
            return

        if self.ble_addr:
            self.log_line(f"[命令] 通道=BLE {self.ble_addr} code={code} slot={slot + 1}")
            addr = self.ble_addr
            threading.Thread(target=lambda: core.send_command_ble(addr, code, slot),
                             daemon=True).start()
            return

        if self.cmd_path:
            self.log_line(f"[命令] 通道=HID code={code} slot={slot + 1}")
            path = self.cmd_path
            threading.Thread(target=lambda: core.send_command(path, code, slot),
                             daemon=True).start()
            return

        self.log_line("[命令] 没有可用通道：确认蓝牙连着，或者插 USB 走串口")

    # ---------------- 灵敏度 ----------------
    def on_sens(self, _=None):
        if getattr(self, "_applying", False):     # 程序自己在更新滑条，不回发
            return

        v = round(self.sens_var.get(), 2)
        self.sens_lbl.config(text=f"{v:.2f}x")

        if self._sens_job:
            self.root.after_cancel(self._sens_job)
        self._sens_job = self.root.after(400, lambda: self.send_sens(v))

    def send_sens(self, v):
        pct = max(10, min(255, int(round(v * 100))))
        self._sens_job = None
        def run():
            if self._ble_send(6, pct):
                self.q.put(f"[设置] 灵敏度 {v:.2f}x")
            else:
                self.q.put("[设置] 灵敏度下发失败（检查蓝牙/串口）")
        threading.Thread(target=run, daemon=True).start()

    # ---------------- 模板导入导出 ----------------
    def export_templates(self):
        rows = []
        for i in range(SLOTS):
            if not (self.mask >> i) & 1:
                continue
            pts = self.traj.get(i, [])
            if len(pts) < SAMPLES:
                messagebox.showinfo("导出", f"{i + 1} 号还没有完整轨迹，先点一下它的[轨]再导出")
                return
            cfg = self.mapping.get(str(i + 1), {})
            rows.append({"slot": i + 1,
                         "name": cfg.get("name", ""),
                         "action": cfg.get("action", "none"),
                         "target": cfg.get("target", ""),
                         "points": [[int(x), int(z)] for x, z in pts[:SAMPLES]]})

        if not rows:
            messagebox.showinfo("导出", "没有可导出的手势")
            return

        path = filedialog.asksaveasfilename(defaultextension=".json",
                                            filetypes=[("手势模板", "*.json")],
                                            initialfile="gestures_backup.json")
        if not path:
            return

        with open(path, "w", encoding="utf-8") as f:
            json.dump({"version": 1, "gestures": rows}, f, ensure_ascii=False)
        self.log_line(f"[导出] {len(rows)} 个手势 -> {os.path.basename(path)}")

    def import_templates(self):
        path = filedialog.askopenfilename(filetypes=[("手势模板", "*.json")])
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8-sig") as f:
                data = json.load(f)
        except Exception as e:
            messagebox.showerror("导入", f"读文件失败: {e}")
            return

        gestures = data.get("gestures", [])
        if not gestures:
            messagebox.showinfo("导入", "文件里没有手势")
            return

        self.log_line(f"[导入] 文件里 {len(gestures)} 个手势，开始写入设备…")
        threading.Thread(target=self._do_import, args=(gestures,), daemon=True).start()

    def _do_import(self, gestures):
        for g in gestures:
            slot = int(g["slot"]) - 1
            pts = g.get("points", [])
            if not (0 <= slot < SLOTS) or len(pts) < 20:
                self.q.put(f"[导入] {g.get('slot')} 号数据不完整，跳过")
                continue

            if not self._ble_send(7, slot):          # 准备导入
                self.q.put(f"[导入] {slot + 1} 号：命令发不出去")
                continue

            seq = 0
            for i in range(0, len(pts), 5):
                chunk = pts[i:i + 5]
                payload = [0xA5, 0x40, slot & 0xFF, seq & 0xFF, len(chunk)]
                for x, z in chunk:
                    payload += [int(x) & 0xFF, int(z) & 0xFF]

                if not core.ble_write_gatt(self.ble_addr, core.IMPORT_SVC_UUID,
                                           core.IMPORT_CHAR_UUID, payload, quiet=True):
                    break
                seq += 1
                time.sleep(0.012)

            self.q.put(f"[导入] {slot + 1} 号写入 {seq} 包")

        self.q.put("[导入] 全部结束")

    def _ble_send(self, code, slot):
        """同步发一条命令，成功返回 True"""
        if self.ser is not None:
            return core.send_command(None, code, slot, ser=self.ser)
        if self.ble_addr:
            return core.send_command_ble(self.ble_addr, code, slot)
        if self.cmd_path:
            return core.send_command(self.cmd_path, code, slot)
        return False

    def pick_file(self, i):
        path = filedialog.askopenfilename(
            title="选择要打开的程序",
            filetypes=[("程序", "*.exe *.lnk *.bat"), ("所有文件", "*.*")])
        if not path:
            return
        path = os.path.normpath(path)
        r = self.rows[i]
        r["target"].delete(0, "end")
        r["target"].insert(0, path)
        r["action"].set("打开应用")

    def learn_slot(self, i):
        self.save_cfg()
        self.traj.pop(i, None)
        self.send_cmd(CMD_LEARN, i)
        self.log_line(f"[操作] 请做手势（会存到 {i + 1} 号）")

    def show_slot_traj(self, i):
        pts = self.traj.get(i)
        if pts and len(pts) >= SAMPLES:
            self.draw_traj(i, pts[:SAMPLES])       # 连上时已自动同步过，直接用缓存
            return
        self.traj.pop(i, None)
        self.send_cmd(CMD_UPLOAD, i)
        self.log_line("[操作] 正在向设备要轨迹…（没反应就说明命令通道不通）")

    def delete_slot(self, i):
        if not messagebox.askyesno("删除", f"确定删除 {i + 1} 号手势（含 flash 里的模板）？"):
            return
        self.traj.pop(i, None)          # 本地缓存一起清掉，别再看得到旧轨迹
        self.send_cmd(CMD_DELETE, i)

    # ---------------- 日志 ----------------
    IMPORTANT_TAGS = ("[手势]", "[配置]", "[操作]", "[命令]", "[异常]", "[界面]", "触发")

    def log_line(self, text, important=None):
        stamp = time.strftime("%H:%M:%S ") + text

        self.log.configure(state="normal")
        self.log.insert("end", stamp + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

        if important is None:
            important = any(t in text for t in self.IMPORTANT_TAGS)

        if important:
            self.log_imp.configure(state="normal")
            self.log_imp.insert("end", stamp + "\n")
            self.log_imp.see("end")
            self.log_imp.configure(state="disabled")

    def clear_log(self):
        for w in (self.log, self.log_imp):
            w.configure(state="normal")
            w.delete("1.0", "end")
            w.configure(state="disabled")

    def poll(self):
        # 这个循环一旦抛异常，after 链就断了，日志会永久停住 —— 所以整体兜住
        try:
            while True:
                try:
                    item = self.q.get_nowait()
                except queue.Empty:
                    break

                if isinstance(item, tuple):
                    try:
                        if item[0] == "__evt__":
                            self.on_event(item[1], item[2])
                        elif item[0] == "__traj__":
                            self.on_traj(item[1], item[2])
                    except Exception as e:
                        self.log_line(f"[界面] 事件处理失败: {e}")
                else:
                    self.log_line(item)
        except Exception as e:
            try:
                self.log_line(f"[界面] 处理消息异常: {e}")
            except Exception:
                pass
        finally:
            self.root.after(80, self.poll)

    # ---------------- 事件 ----------------
    def on_event(self, evt, args):
        # 设备端调了灵敏度（或刚连上补发）：同步滑条
        if evt == core.EVT_SENS and args:
            pct = args[0]
            self._applying = True                 # 这是设备发来的，别再回发给设备
            self.sens_var.set(round(pct / 100.0, 2))
            self.sens_lbl.config(text=f"{pct / 100.0:.2f}x")
            self._applying = False
            self.log_line(f"[设置] 设备灵敏度 {pct / 100.0:.2f}x")
            return

        if evt == core.EVT_SYNC:                 # 刚连上：设备会推一遍所有模板
            self.traj.clear()
            if args:
                self.mask = args[0]
            self.refresh_mask()
            return

        if evt in (core.EVT_LEARN_DONE, core.EVT_PLAY_DONE) and len(args) >= 3:
            self.mask = args[2]
            self.refresh_mask()

        if evt in (core.EVT_LEARN_START, core.EVT_PLAY_START):
            # 每次录制/识别开始都重置：关掉旧窗口、清空点，避免上一次的曲线留在画布上
            self.close_preview()
            self.preview_pts = []
            self.open_preview()

        # 识别/学习结束都要关掉实时预览
        if evt in (core.EVT_PLAY_DONE, core.EVT_LEARN_DONE):
            self.close_preview()

        # 学完：清掉旧缓存（设备会把最终轨迹推过来）
        if evt == core.EVT_LEARN_DONE:
            self.close_preview()
            if args and args[0] > 0:
                self.traj.pop(args[0] - 1, None)

        if evt == core.EVT_SLOT_DEL:
            if args:
                self.traj.pop(args[0] - 1, None)     # 删了就别再能看轨迹
            if len(args) >= 3:
                self.mask = args[2]
            self.refresh_mask()

    def refresh_mask(self):
        """有模板的槽位亮绿圈，空槽是灰圈"""
        for i, r in enumerate(self.rows):
            has = bool(self.mask & (1 << i))
            r["circle"].config(foreground="#12b34a" if has else "#cccccc")

    def on_traj(self, slot, pts):
        if slot == 0xFF:                      # 录制中的实时预览
            self.preview_pts.extend(pts)
            try:
                if self.preview is None or not self.preview[0].winfo_exists():
                    self.open_preview()
                self._paint(self.preview[1], self.preview_pts, 380)
            except Exception:
                self.preview = None           # 窗口被关了就别再画
            return

        # 正常槽位：只存缓存，等用户点 [轨] 再看，绝不自动弹窗
        buf = self.traj.setdefault(slot, [])
        buf.extend(pts)

    # ---------------- 轨迹绘制 ----------------
    def open_preview(self):
        # 已经有窗口就复用；窗口被用户关掉时要能重新开
        if self.preview is not None:
            try:
                if self.preview[0].winfo_exists():
                    return
            except Exception:
                pass

        win = tk.Toplevel(self.root)
        win.title("录制实时预览")
        cv = tk.Canvas(win, width=380, height=380, bg="#fafafa")
        cv.pack(padx=8, pady=8)

        def on_close():
            self.preview = None
            try:
                win.destroy()
            except Exception:
                pass

        win.protocol("WM_DELETE_WINDOW", on_close)
        self.preview = (win, cv)

    def close_preview(self):
        if self.preview is None:
            return
        try:
            self.preview[0].destroy()
        except Exception:
            pass
        self.preview = None

    def _paint(self, cv, pts, size):
        cv.delete("all")
        if not pts:
            return
        w = h = size
        cv.create_line(10, h // 2, w - 10, h // 2, fill="#e2e2e2")
        cv.create_line(w // 2, 10, w // 2, h - 10, fill="#e2e2e2")

        # 自动缩放：取当前轨迹最大值，但给个下限，避免刚开始几个点时被放大到出框
        peak = max(30, max(max(abs(x), abs(z)) for x, z in pts))
        scale = (min(w, h) / 2 - 20) / peak
        cx, cy = w / 2, h / 2

        # 方向由界面上的两个勾选框决定，代码里不再写死
        sx = 1.0 if self.flip_h.get() else -1.0
        sy = -1.0 if self.flip_v.get() else 1.0
        xy = [(cx + sx * z * scale, cy + sy * x * scale) for x, z in pts]

        if len(xy) >= 2:
            flat = [c for p in xy for c in p]
            # smooth=True 让 Tk 用样条把点连成平滑曲线，不再是一段段折线
            cv.create_line(*flat, fill="#2b7cd3", width=2, smooth=True,
                           splinesteps=12)

        cv.create_oval(xy[0][0] - 4, xy[0][1] - 4, xy[0][0] + 4, xy[0][1] + 4,
                       fill="#2e7d32", outline="")
        cv.create_oval(xy[-1][0] - 5, xy[-1][1] - 5, xy[-1][0] + 5, xy[-1][1] + 5,
                       fill="#c62828", outline="")

    def draw_traj(self, slot, pts):
        win = tk.Toplevel(self.root)
        alias = self.rows[slot]["alias"].get().strip() or f"{slot + 1} 号"
        win.title(f"手势轨迹 - {alias}")

        cv = tk.Canvas(win, width=420, height=420, bg="#fafafa")
        cv.pack(padx=8, pady=8)
        self._paint(cv, pts, 420)

        ttk.Label(win, text=f"{len(pts)} 点（绿=起点，红=终点；左右→横向，前后→纵向）"
                  ).pack(pady=(0, 8))


def main():
    root = tk.Tk()
    app = App(root)
    app.apply_cfg_to_rows()
    root.mainloop()


if __name__ == "__main__":
    try:
        main()
    except Exception:
        with open(os.path.join(HERE, "gui_error.log"), "w", encoding="utf-8") as f:
            f.write(traceback.format_exc())
        raise
