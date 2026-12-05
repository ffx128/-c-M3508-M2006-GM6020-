#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
电机驱动上位机

固件串口协议（USART6，115200 8N1）：

    上位机 -> 固件：
        $CFG,<id>,<model>\r\n    型号：0=未使用 1=M3508+C620 2=M2006+C610
                                 3=GM6020 电流模式（仅 ID5~7）
        $S,<id>,<output_rpm>\r\n 输出轴目标转速
        $P,<id>,<kp_x1000>,<ki_x1000>,<kd_x1000>\r\n
        $STOP\r\n

    固件 -> 上位机：
        $M,<id>,<ecd>,<rpm>,<current_raw>,<temp>,<err>\r\n

固件开机时所有 ID 未分配，本工具连接（或点“应用配置”）后先把 8 个 ID 的
型号映射下发一遍，再下发 PID。映射只存固件 RAM，掉电后需要重新下发。

运行：
    python motor_driver.py            打开界面
    python motor_driver.py --demo     演示模式
    python motor_driver.py --port COM5 --baud 115200
    python motor_driver.py --list     列出串口
    python motor_driver.py --selftest 解析自检
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import NamedTuple

import tkinter as tk
from tkinter import messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False


APP_TITLE = "电机驱动"
WINDOW_SEC = 10.0
MAX_MOTORS = 8
# 遥测中断超过该时间，认为固件可能复位，自动重发一次配置
AUTO_RECOVER_TIMEOUT = 2.0

MODEL_NONE = 0
MODEL_M3508 = 1
MODEL_M2006 = 2
MODEL_GM6020 = 3

MODEL_NAMES = {
    MODEL_NONE: "未使用",
    MODEL_M3508: "M3508+C620",
    MODEL_M2006: "M2006+C610",
    MODEL_GM6020: "GM6020",
}
MODEL_NAME_TO_ID = {name: mid for mid, name in MODEL_NAMES.items()}
MODEL_ORDER = (MODEL_NONE, MODEL_M3508, MODEL_M2006, MODEL_GM6020)

# GM6020 只允许 ID5~7，避免与 3508/2006 的 0x1FF 控制帧
# 和 0x205~0x208 反馈帧冲突
MODEL_ID_RANGES = {MODEL_GM6020: (5, 7)}
GM6020_SPEED_FAULTS = {1: "超速保护", 2: "电流方向异常"}


def model_allowed_for_id(model: int, mid: int) -> bool:
    bounds = MODEL_ID_RANGES.get(model)
    if bounds is None:
        return True
    return bounds[0] <= mid <= bounds[1]

ERROR_TEXT = {
    MODEL_M3508: {
        0: "正常",
        1: "存储芯片访问失败",
        2: "供电过压",
        3: "三相线未接入",
        4: "位置传感器丢失",
        5: "温度异常/过高",
        7: "校准失败",
        8: "过热 ≥125℃",
    },
    MODEL_M2006: {
        0: "正常",
        2: "供电过压",
        3: "三相线未接入",
        4: "位置传感器丢失",
        6: "堵转",
        7: "校准失败",
    },
    MODEL_GM6020: {
        0: "—",
    },
}

MODEL_PARAMS = {
    MODEL_NONE: {
        "gear": 1.0,
        "max_output_rpm": 0.0,
        "raw_per_amp": 1.0,
        "max_current_raw": 0,
        "has_temp": False,
        "has_error": False,
        "pid": (0.0, 0.0, 0.0),
    },
    MODEL_M3508: {
        "gear": 19.0,
        "max_output_rpm": 9000.0 / 19.0,
        "raw_per_amp": 16384.0 / 20.0,   # 819.2 raw/A
        "max_current_raw": 8192,
        "has_temp": True,
        "has_error": True,
        "pid": (2.5, 3.0, 0.0),
    },
    MODEL_M2006: {
        "gear": 36.0,
        "max_output_rpm": 15000.0 / 36.0,
        "raw_per_amp": 10000.0 / 10.0,   # 1000 raw/A
        "max_current_raw": 4000,
        "has_temp": False,
        "has_error": True,
        "pid": (1.5, 2.0, 0.0),
    },
    MODEL_GM6020: {
        "gear": 1.0,
        "max_output_rpm": 300.0,
        "raw_per_amp": 16384.0 / 3.0,    # 5461.33 raw/A
        "max_current_raw": 8000,         # ≈1.46 A / 1.08 N·m
        "has_temp": True,
        "has_error": False,
        "pid": (8.0, 2.0, 0.0),
    },
}

PID_LIMITS = {"kp": 30.0, "ki": 100.0, "kd": 20.0}

CONFIG_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "motor_driver_config.json"
)

BG = "#14161b"
PANEL = "#1e2128"
PANEL2 = "#272b34"
FG = "#e6e8eb"
MUTED = "#8b919c"
GRID = "#2c3038"
AXIS = "#4a505c"
GREEN = "#66bb6a"
RED = "#ef5350"
BLUE = "#4fc3f7"
YELLOW = "#ffb74d"

COLORS = {
    1: "#4fc3f7",
    2: "#ffb74d",
    3: "#81c784",
    4: "#e57373",
    5: "#ba68c8",
    6: "#4dd0e1",
    7: "#ffd54f",
    8: "#a1887f",
}

FONT_UI = "Microsoft YaHei UI"
FONT_MONO = "Consolas"
LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")


def model_params(model: int) -> dict:
    return MODEL_PARAMS.get(model, MODEL_PARAMS[MODEL_NONE])


def error_text(model: int, code: int) -> str:
    table = ERROR_TEXT.get(model, {0: "正常"})
    return table.get(code, "未知(%d)" % code)


@dataclass
class Sample:
    t: float
    output_rpm: float
    current_a: float


class MotorDiagnostics(NamedTuple):
    board_ms: int
    target_rpm: int
    command_current_raw: int
    feedback_online: int
    feedback_timeouts: int
    can_tx_rejects: int
    last_stop_ms: int
    last_stop_reason: int
    kp_milli: int | None = None
    ki_milli: int | None = None
    kd_milli: int | None = None
    filtered_rpm: int | None = None
    speed_fault: int | None = None


class MotorState:
    def __init__(self) -> None:
        self.ecd = 0
        self.rpm = 0
        self.current_raw = 0
        self.current_a = 0.0
        self.output_rpm = 0.0
        self.temp = 0
        self.err = 0
        self.speed_fault = 0
        self.last_t = 0.0
        self.samples: deque[Sample] = deque()


class DataStore:
    """串口线程写、界面线程读，统一加锁。"""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.motors = {i: MotorState() for i in range(1, MAX_MOTORS + 1)}
        self.models = {i: MODEL_NONE for i in range(1, MAX_MOTORS + 1)}
        self.rx_count = 0
        self.bad_count = 0
        self.last_rx = 0.0
        self.connection_error: str | None = None
        self._log = None
        self._log_rows = 0
        self.log_path: str | None = None

    # ------------------------------------------------------------ models
    def set_models(self, models: dict[int, int]) -> None:
        with self.lock:
            self.models.update(models)

    def get_models(self) -> dict[int, int]:
        with self.lock:
            return dict(self.models)

    # ----------------------------------------------------------- samples
    def add_sample(self, mid: int, ecd: int, rpm: int, cur_raw: int,
                   temp: int, err: int, t: float | None = None,
                   diagnostics: MotorDiagnostics | None = None) -> None:
        now = time.monotonic() if t is None else t
        with self.lock:
            motor = self.motors.get(mid)
            if motor is None:
                return
            model = self.models.get(mid, MODEL_NONE)
            params = model_params(model)
            if model == MODEL_NONE:
                current_a = 0.0
                output_rpm = 0.0
            else:
                current_a = cur_raw / params["raw_per_amp"]
                output_rpm = rpm / params["gear"]

            motor.speed_fault = (diagnostics.speed_fault or 0) if diagnostics else 0
            if diagnostics is None or diagnostics.feedback_online:
                motor.ecd = ecd
                motor.rpm = rpm
                motor.current_raw = cur_raw
                motor.current_a = current_a
                motor.output_rpm = output_rpm
                motor.temp = temp
                motor.err = err
                motor.last_t = now
                motor.samples.append(Sample(now, output_rpm, current_a))
                self.rx_count += 1
                self.last_rx = now
            else:
                motor.last_t = 0.0

            cutoff = now - WINDOW_SEC - 1.0
            while motor.samples and motor.samples[0].t < cutoff:
                motor.samples.popleft()

            if self._log is not None:
                diag_values = (diagnostics if diagnostics is not None
                               else (None,) * len(MotorDiagnostics._fields))
                diag_columns = ",".join("" if value is None else str(value)
                                        for value in diag_values)
                self._log.write(
                    f"{time.time():.3f},{mid},{model},"
                    f"{MODEL_NAMES.get(model, '?')},{ecd},{rpm},"
                    f"{output_rpm:.3f},{cur_raw},{current_a:.3f},{temp},{err},"
                    f"{diag_columns}\n"
                )
                self._log_rows += 1
                if self._log_rows % 200 == 0:
                    self._log.flush()

    def clear_motor(self, mid: int) -> None:
        with self.lock:
            motor = self.motors.get(mid)
            if motor is None:
                return
            motor.ecd = 0
            motor.rpm = 0
            motor.current_raw = 0
            motor.current_a = 0.0
            motor.output_rpm = 0.0
            motor.temp = 0
            motor.err = 0
            motor.speed_fault = 0
            motor.last_t = 0.0
            motor.samples.clear()

    def mark_bad(self) -> None:
        with self.lock:
            self.bad_count += 1

    def set_connection_error(self, message: str) -> None:
        with self.lock:
            self.connection_error = message

    def take_connection_error(self) -> str | None:
        with self.lock:
            message = self.connection_error
            self.connection_error = None
            return message

    def open_log(self, path: str) -> None:
        with self.lock:
            if self._log is not None:
                self._log.close()
            self._log = open(path, "w", newline="", encoding="utf-8")
            self._log.write(
                "pc_time,id,model,model_name,ecd,rotor_rpm,"
                "output_rpm,current_raw,current_a,temp,error,"
                + ",".join(MotorDiagnostics._fields) + "\n"
            )
            self._log_rows = 0
            self.log_path = path

    def close_log(self) -> None:
        with self.lock:
            if self._log is not None:
                try:
                    self._log.flush()
                    self._log.close()
                except Exception:
                    pass
            self._log = None
            self.log_path = None

    def clear(self) -> None:
        with self.lock:
            for motor in self.motors.values():
                motor.samples.clear()
                motor.last_t = 0.0
            self.rx_count = 0
            self.bad_count = 0
            self.last_rx = 0.0

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            states = {}
            for mid, motor in self.motors.items():
                states[mid] = {
                    "model": self.models.get(mid, MODEL_NONE),
                    "ecd": motor.ecd,
                    "rpm": motor.rpm,
                    "current_raw": motor.current_raw,
                    "current_a": motor.current_a,
                    "output_rpm": motor.output_rpm,
                    "temp": motor.temp,
                    "err": motor.err,
                    "speed_fault": motor.speed_fault,
                    "last_t": motor.last_t,
                    "samples": list(motor.samples),
                    "online": motor.last_t > 0 and (now - motor.last_t) < 1.0,
                }
            return now, states, self.rx_count, self.bad_count


def parse_frame(line: str, store: DataStore) -> bool:
    line = line.strip()
    if not line.startswith("$M,"):
        return False
    parts = line.split(",")
    if len(parts) not in (7, 15, 19, 20):
        return False
    try:
        mid, ecd, rpm, cur, temp, err = map(int, parts[1:7])
        diagnostics = MotorDiagnostics(*map(int, parts[7:])) if len(parts) > 7 else None
    except ValueError:
        return False
    if not 1 <= mid <= MAX_MOTORS:
        return False
    if not 0 <= ecd <= 8191:
        return False
    if not -32768 <= rpm <= 32767:
        return False
    if not -16384 <= cur <= 16384:
        return False
    if diagnostics is not None and diagnostics.feedback_online not in (0, 1):
        return False
    store.add_sample(mid, ecd, rpm, cur, temp, err, diagnostics=diagnostics)
    return True


class SerialReader(threading.Thread):
    def __init__(self, port: str, baud: int, store: DataStore) -> None:
        super().__init__(daemon=True)
        self.store = store
        self.stop_event = threading.Event()
        self._write_lock = threading.Lock()
        self.ser = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.2,
        )

    def run(self) -> None:
        buffer = b""
        try:
            while not self.stop_event.is_set():
                try:
                    chunk = self.ser.read(256)
                except Exception as exc:  # 拔线、端口被占用等
                    self.store.set_connection_error(f"串口读取失败：{exc}")
                    break
                if not chunk:
                    continue
                buffer += chunk
                while b"\n" in buffer:
                    raw, buffer = buffer.split(b"\n", 1)
                    line = raw.decode("ascii", "ignore").strip()
                    if line and not parse_frame(line, self.store):
                        self.store.mark_bad()
                if len(buffer) > 4096:
                    buffer = b""
        finally:
            try:
                self.ser.close()
            except Exception:
                pass

    def send(self, text: str) -> bool:
        """向 C 板发送一行 ASCII 命令。"""
        if self.stop_event.is_set() or not self.ser.is_open:
            return False
        try:
            payload = text.encode("ascii")
            with self._write_lock:
                self.ser.write(payload)
            return True
        except Exception as exc:
            self.store.set_connection_error(f"串口写入失败：{exc}")
            return False

    def stop(self) -> None:
        self.stop_event.set()
        try:
            self.ser.close()
        except Exception:
            pass


class DemoSource(threading.Thread):
    """按当前已分配的型号生成模拟数据。"""

    def __init__(self, store: DataStore) -> None:
        super().__init__(daemon=True)
        self.store = store
        self.stop_event = threading.Event()

    def run(self) -> None:
        start = time.monotonic()
        while not self.stop_event.is_set():
            now = time.monotonic()
            t = now - start
            models = self.store.get_models()
            for mid, model in models.items():
                if model == MODEL_NONE:
                    continue
                params = model_params(model)
                max_out = params["max_output_rpm"]
                out = (
                    0.55 * max_out * math.sin(2.0 * math.pi * 0.12 * t + mid * 0.9)
                    + 0.08 * max_out * math.sin(2.0 * math.pi * 1.7 * t + mid)
                )
                rotor = out * params["gear"]
                cur = int(
                    params["max_current_raw"]
                    * (0.45 * math.sin(2.0 * math.pi * 0.12 * t + mid * 1.1)
                       + 0.15 * math.sin(2.0 * math.pi * 1.7 * t + mid))
                )
                cur = max(-params["max_current_raw"],
                          min(params["max_current_raw"], cur))
                if params["has_temp"]:
                    temp = int(31.0 + 5.0 * math.sin(2.0 * math.pi * 0.04 * t + mid))
                else:
                    temp = 0
                ecd = int((t * 260.0 + mid * 2048) % 8192)
                self.store.add_sample(mid, ecd, int(rotor), cur, temp, 0, t=now)
            time.sleep(0.02)

    def stop(self) -> None:
        self.stop_event.set()


class PlotCanvas(tk.Canvas):
    def __init__(self, master, title: str, unit: str, fmt: str,
                 default_range: tuple[float, float], **kwargs) -> None:
        super().__init__(master, bg=BG, highlightthickness=0, **kwargs)
        self.title = title
        self.unit = unit
        self.fmt = fmt
        self.default_range = default_range
        self._now = time.monotonic()
        self._data: dict[int, list[tuple[float, float]]] = {}
        self._ids: list[int] = []
        self.bind("<Configure>", lambda _event: self.redraw())

    def set_data(self, now: float,
                 data: dict[int, list[tuple[float, float]]]) -> None:
        self._now = now
        self._data = data
        self._ids = sorted(data.keys())
        self.redraw()

    def redraw(self) -> None:
        self.delete("all")
        w = self.winfo_width()
        h = self.winfo_height()
        if w < 120 or h < 80:
            return

        left, right, top, bottom = 64, 18, 30, 26
        x0, y0 = left, top
        x1, y1 = w - right, h - bottom

        self.create_text(12, 7, text=self.title, anchor="nw",
                         fill=FG, font=(FONT_UI, 10, "bold"))
        self.create_text(x1, 8, text=self.unit, anchor="ne",
                         fill=MUTED, font=(FONT_UI, 8))

        legend_x = x1
        for mid in reversed(self._ids):
            self.create_text(legend_x, 8, text=f"M{mid}", anchor="ne",
                             fill=COLORS[mid], font=(FONT_MONO, 8, "bold"))
            legend_x -= 34

        t_end = self._now
        t_start = t_end - WINDOW_SEC
        values = [
            value
            for rows in self._data.values()
            for (t, value) in rows
            if t >= t_start
        ]

        if values:
            vmin, vmax = min(values), max(values)
        else:
            vmin, vmax = self.default_range

        vmin = min(vmin, 0.0)
        vmax = max(vmax, 0.0)
        if vmax - vmin < 1e-9:
            vmax = vmin + 1.0
        pad = (vmax - vmin) * 0.12
        vmin -= pad
        vmax += pad

        def xmap(t: float) -> float:
            return x0 + (t - t_start) / WINDOW_SEC * (x1 - x0)

        def ymap(v: float) -> float:
            return y1 - (v - vmin) / (vmax - vmin) * (y1 - y0)

        for i in range(5):
            y = y0 + (y1 - y0) * i / 4.0
            self.create_line(x0, y, x1, y, fill=GRID)
            value = vmax - (vmax - vmin) * i / 4.0
            self.create_text(x0 - 8, y, text=self.fmt.format(value),
                             anchor="e", fill=MUTED, font=(FONT_MONO, 8))

        for i in range(6):
            x = x0 + (x1 - x0) * i / 5.0
            self.create_line(x, y0, x, y1, fill=GRID)
            sec = -WINDOW_SEC + WINDOW_SEC * i / 5.0
            self.create_text(x, y1 + 7, text=f"{sec:.0f}s", anchor="n",
                             fill=MUTED, font=(FONT_MONO, 8))

        if vmin < 0.0 < vmax:
            self.create_line(x0, ymap(0.0), x1, ymap(0.0), fill=AXIS)

        for mid in self._ids:
            rows = self._data.get(mid, [])
            points: list[float] = []
            prev_t: float | None = None
            for (t, value) in rows:
                if t < t_start:
                    continue
                if prev_t is not None and (t - prev_t) > 0.6:
                    if len(points) >= 4:
                        self.create_line(*points, fill=COLORS[mid], width=2)
                    points = []
                points.extend((xmap(t), ymap(value)))
                prev_t = t
            if len(points) >= 4:
                self.create_line(*points, fill=COLORS[mid], width=2)

        if not values:
            self.create_text((x0 + x1) / 2, (y0 + y1) / 2,
                             text="等待数据…", fill=MUTED,
                             font=(FONT_UI, 10))

        self.create_rectangle(x0, y0, x1, y1, outline=AXIS)


class MotorDriverApp(tk.Tk):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__()
        self.args = args
        self.store = DataStore()
        self.reader: SerialReader | None = None
        self.demo: DemoSource | None = None
        self.connected = False
        self.mode = ""
        self.paused = False
        self._closing = False
        self._rate = 0.0
        self._rate_time = time.monotonic()
        self._rate_count = 0
        self.active_targets: dict[int, int] = {}
        self.keepalive_enabled = False
        self._last_keepalive = 0.0
        self._last_rx_count = 0
        self._last_rx_time = 0.0
        self._auto_recover_armed = False

        self.saved = self._load_config()
        self.models: dict[int, int] = {
            mid: self.saved[mid]["model"] for mid in range(1, MAX_MOTORS + 1)
        }
        self.store.set_models(self.models)

        self.model_vars: dict[int, tk.StringVar] = {}
        self.select_vars: dict[int, tk.BooleanVar] = {}
        self.target_vars: dict[int, tk.StringVar] = {}
        self.pid_vars: dict[int, dict[str, tk.StringVar]] = {}
        self.target_entries: dict[int, tk.Entry] = {}
        self.pid_entries: dict[int, dict[str, tk.Entry]] = {}
        self.target_buttons: dict[int, tk.Button] = {}
        self.pid_buttons: dict[int, tk.Button] = {}
        self.row_model_labels: dict[int, tk.Label] = {}
        self.row_online: dict[int, tk.Label] = {}
        self.row_values: dict[int, dict[str, tk.Label]] = {}

        self.title(APP_TITLE)
        self.geometry("1440x960")
        self.minsize(1280, 840)
        self.configure(bg=BG)

        self._setup_style()
        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self._refresh_ports()
        self.after(100, self._tick)
        self.after(300, self._auto_start)

    # -------------------------------------------------------------- config
    def _load_config(self) -> dict[int, dict]:
        motors: dict = {}
        try:
            with open(CONFIG_PATH, "r", encoding="utf-8") as handle:
                raw = json.load(handle)
            motors = raw.get("motors", {})
        except Exception:
            motors = {}

        result: dict[int, dict] = {}
        for mid in range(1, MAX_MOTORS + 1):
            item = motors.get(str(mid), {})
            try:
                model = int(item.get("model", MODEL_NONE))
            except (TypeError, ValueError):
                model = MODEL_NONE
            if model not in MODEL_NAMES:
                model = MODEL_NONE
            if not model_allowed_for_id(model, mid):
                model = MODEL_NONE
            defaults = model_params(model)["pid"]
            values = []
            for key, default in zip(("kp", "ki", "kd"), defaults):
                try:
                    value = float(item.get(key, default))
                except (TypeError, ValueError):
                    value = default
                if not math.isfinite(value):
                    value = default
                values.append(value)
            result[mid] = {
                "model": model,
                "kp": values[0],
                "ki": values[1],
                "kd": values[2],
            }
        return result

    def _save_config(self) -> None:
        motors = {}
        for mid in range(1, MAX_MOTORS + 1):
            gains = {}
            for key in ("kp", "ki", "kd"):
                try:
                    gains[key] = float(self.pid_vars[mid][key].get())
                except (ValueError, KeyError):
                    gains[key] = model_params(self.models[mid])["pid"][
                        ("kp", "ki", "kd").index(key)
                    ]
            motors[str(mid)] = {
                "model": self.models[mid],
                "kp": gains["kp"],
                "ki": gains["ki"],
                "kd": gains["kd"],
            }
        try:
            with open(CONFIG_PATH, "w", encoding="utf-8") as handle:
                json.dump({"motors": motors}, handle, ensure_ascii=False, indent=2)
        except Exception:
            pass

    # ------------------------------------------------------------------ UI
    def _setup_style(self) -> None:
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure(
            "TCombobox",
            fieldbackground=PANEL2,
            background=PANEL2,
            foreground=FG,
            arrowcolor=FG,
            bordercolor=PANEL2,
            lightcolor=PANEL2,
            darkcolor=PANEL2,
            padding=4,
        )
        style.map(
            "TCombobox",
            fieldbackground=[("readonly", PANEL2)],
            foreground=[("readonly", FG)],
            selectbackground=[("readonly", PANEL2)],
            selectforeground=[("readonly", FG)],
        )
        self.option_add("*TCombobox*Listbox.background", PANEL2)
        self.option_add("*TCombobox*Listbox.foreground", FG)
        self.option_add("*TCombobox*Listbox.selectBackground", BLUE)
        self.option_add("*TCombobox*Listbox.selectForeground", "#0b1016")

    def _button(self, master, text, command, bg=PANEL2, fg=FG, bold=False):
        return tk.Button(
            master, text=text, command=command,
            bg=bg, fg=fg, activebackground="#333a46", activeforeground=FG,
            relief="flat", font=(FONT_UI, 9, "bold" if bold else "normal"),
            padx=8, pady=2, cursor="hand2",
        )

    def _build_ui(self) -> None:
        header = tk.Frame(self, bg=BG)
        header.pack(fill="x", padx=14, pady=(10, 4))

        tk.Label(header, text=APP_TITLE, bg=BG, fg=FG,
                 font=(FONT_UI, 13, "bold")).pack(side="left")
        self.conn_label = tk.Label(header, text="未连接", bg=BG, fg=MUTED,
                                   font=(FONT_UI, 9))
        self.conn_label.pack(side="right")
        self.rate_label = tk.Label(header, text="接收 0.0 帧/s", bg=BG,
                                   fg=MUTED, font=(FONT_UI, 9))
        self.rate_label.pack(side="right", padx=(0, 16))

        controls = tk.Frame(self, bg=PANEL)
        controls.pack(fill="x", padx=14, pady=4, ipady=6)

        tk.Label(controls, text="端口", bg=PANEL, fg=MUTED,
                 font=(FONT_UI, 9)).pack(side="left", padx=(10, 4))
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(controls, textvariable=self.port_var,
                                     width=12, state="readonly")
        self.port_box.pack(side="left")

        self.refresh_btn = self._button(controls, "刷新", self._refresh_ports)
        self.refresh_btn.pack(side="left", padx=(4, 12))

        tk.Label(controls, text="波特率", bg=PANEL, fg=MUTED,
                 font=(FONT_UI, 9)).pack(side="left", padx=(0, 4))
        self.baud_var = tk.StringVar(value=str(self.args.baud))
        self.baud_box = ttk.Combobox(
            controls, textvariable=self.baud_var,
            values=("115200", "230400", "460800", "921600"),
            width=8, state="readonly",
        )
        self.baud_box.pack(side="left")

        self.connect_btn = tk.Button(controls, text="连接",
                                     command=self._toggle_connect,
                                     bg=BLUE, fg="#0b1016",
                                     activebackground="#81d4fa",
                                     activeforeground="#0b1016", relief="flat",
                                     font=(FONT_UI, 9, "bold"), padx=14, pady=3,
                                     cursor="hand2")
        self.connect_btn.pack(side="left", padx=(10, 8))

        self.demo_var = tk.BooleanVar(value=self.args.demo)
        self.demo_check = tk.Checkbutton(
            controls, text="演示模式", variable=self.demo_var,
            command=self._demo_toggled, bg=PANEL, fg=FG,
            activebackground=PANEL, activeforeground=FG, selectcolor=PANEL2,
            font=(FONT_UI, 9), cursor="hand2",
        )
        self.demo_check.pack(side="left", padx=(0, 8))

        self.pause_btn = self._button(controls, "暂停", self._toggle_pause)
        self.pause_btn.pack(side="left", padx=(0, 6))

        clear_btn = self._button(controls, "清空", self._clear_data)
        clear_btn.pack(side="left", padx=(0, 12))

        self.log_var = tk.BooleanVar(value=False)
        self.log_check = tk.Checkbutton(
            controls, text="记录 CSV", variable=self.log_var,
            command=self._toggle_log, bg=PANEL, fg=FG,
            activebackground=PANEL, activeforeground=FG, selectcolor=PANEL2,
            font=(FONT_UI, 9), cursor="hand2",
        )
        self.log_check.pack(side="left", padx=(0, 4))

        log_dir_btn = self._button(controls, "日志目录", self._open_log_dir)
        log_dir_btn.pack(side="left")

        # ---------------- 型号分配条 ----------------
        config_bar = tk.Frame(self, bg=PANEL)
        config_bar.pack(fill="x", padx=14, pady=4, ipady=6)

        tk.Label(config_bar, text="ID 型号", bg=PANEL, fg=MUTED,
                 font=(FONT_UI, 9, "bold")).pack(side="left", padx=(10, 6))

        for mid in range(1, MAX_MOTORS + 1):
            tk.Label(config_bar, text=f"M{mid}", bg=PANEL, fg=COLORS[mid],
                     font=(FONT_UI, 9, "bold")).pack(side="left", padx=(0, 2))
            var = tk.StringVar(value=MODEL_NAMES[self.models[mid]])
            box = ttk.Combobox(
                config_bar, textvariable=var,
                values=[MODEL_NAMES[m] for m in MODEL_ORDER
                        if model_allowed_for_id(m, mid)],
                width=11, state="readonly",
            )
            box.pack(side="left", padx=(0, 4))
            self.model_vars[mid] = var

        self.apply_btn = self._button(config_bar, "应用配置",
                                      self._apply_config_clicked,
                                      bg=BLUE, fg="#0b1016", bold=True)
        self.apply_btn.pack(side="left", padx=(4, 6))

        self.config_status = tk.Label(config_bar, text="", bg=PANEL, fg=MUTED,
                                      font=(FONT_UI, 9))
        self.config_status.pack(side="left")

        # ---------------- 主区域：左驱动 / 右反馈 ----------------
        main = tk.Frame(self, bg=BG)
        main.pack(fill="x", padx=14, pady=(4, 2))
        main.columnconfigure(0, weight=0)
        main.columnconfigure(1, weight=1)

        drive_panel = tk.Frame(main, bg=PANEL)
        drive_panel.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        feedback_panel = tk.Frame(main, bg=PANEL)
        feedback_panel.grid(row=0, column=1, sticky="nsew", padx=(6, 0))

        tk.Label(drive_panel, text="驱动控制", bg=PANEL, fg=FG,
                 font=(FONT_UI, 10, "bold")).pack(anchor="w", padx=10, pady=(6, 0))
        tk.Label(drive_panel,
                 text="勾选用于批量下发和曲线；每行目标 / PID 可单独调",
                 bg=PANEL, fg=MUTED, font=(FONT_UI, 8)).pack(
            anchor="w", padx=10, pady=(0, 4))

        self.table = tk.Frame(drive_panel, bg=PANEL)
        self.table.pack(fill="x", padx=8, pady=(0, 6))

        drive_headers = ("选", "ID", "型号", "目标输出rpm",
                         "Kp", "Ki", "Kd", "", "")
        for col, text in enumerate(drive_headers):
            tk.Label(self.table, text=text, bg=PANEL, fg=MUTED,
                     font=(FONT_UI, 8, "bold")).grid(
                row=0, column=col, padx=3, pady=(0, 3), sticky="w")

        for mid in range(1, MAX_MOTORS + 1):
            row = mid
            row_bg = PANEL if mid % 2 else BG
            self.table.grid_rowconfigure(row, minsize=30)

            select_var = tk.BooleanVar(value=self.models[mid] != MODEL_NONE)
            self.select_vars[mid] = select_var
            tk.Checkbutton(
                self.table, variable=select_var, bg=row_bg,
                activebackground=row_bg, selectcolor=PANEL2,
                highlightthickness=0, bd=0, cursor="hand2",
            ).grid(row=row, column=0, padx=(4, 0), pady=1)

            tk.Label(self.table, text=f"#{mid}", bg=row_bg, fg=COLORS[mid],
                     font=(FONT_UI, 9, "bold")).grid(
                row=row, column=1, padx=3, pady=1, sticky="w")

            model_label = tk.Label(
                self.table, text=MODEL_NAMES[self.models[mid]],
                bg=row_bg, fg=FG, font=(FONT_UI, 8), width=12, anchor="w",
            )
            model_label.grid(row=row, column=2, padx=3, pady=1, sticky="w")
            self.row_model_labels[mid] = model_label

            target_var = tk.StringVar(value="0")
            self.target_vars[mid] = target_var
            target_entry = tk.Entry(
                self.table, textvariable=target_var, width=7,
                bg=PANEL2, fg=FG, insertbackground=FG, relief="flat",
                justify="center", font=(FONT_MONO, 9),
            )
            target_entry.grid(row=row, column=3, padx=3, pady=1)
            target_entry.bind("<Return>", lambda _e, m=mid: self._send_target(m))
            self.target_entries[mid] = target_entry

            self.pid_vars[mid] = {}
            self.pid_entries[mid] = {}
            saved = self.saved[mid]
            for col, key in ((4, "kp"), (5, "ki"), (6, "kd")):
                var = tk.StringVar(value=f"{saved[key]:g}")
                self.pid_vars[mid][key] = var
                entry = tk.Entry(
                    self.table, textvariable=var, width=4,
                    bg=PANEL2, fg=FG, insertbackground=FG, relief="flat",
                    justify="center", font=(FONT_MONO, 9),
                )
                entry.grid(row=row, column=col, padx=2, pady=1)
                entry.bind("<Return>", lambda _e, m=mid: self._send_pid(m))
                self.pid_entries[mid][key] = entry

            send_btn = self._button(self.table, "下发",
                                    lambda m=mid: self._send_target(m))
            send_btn.grid(row=row, column=7, padx=(4, 2), pady=1)
            self.target_buttons[mid] = send_btn

            pid_btn = self._button(self.table, "PID",
                                   lambda m=mid: self._send_pid(m))
            pid_btn.grid(row=row, column=8, padx=(2, 4), pady=1)
            self.pid_buttons[mid] = pid_btn

        tk.Label(feedback_panel, text="实时反馈", bg=PANEL, fg=FG,
                 font=(FONT_UI, 10, "bold")).pack(anchor="w", padx=10, pady=(6, 0))
        tk.Label(feedback_panel,
                 text="固件 20 Hz 上报，界面 10 Hz 刷新；只显示已分配电机",
                 bg=PANEL, fg=MUTED, font=(FONT_UI, 8)).pack(
            anchor="w", padx=10, pady=(0, 4))

        feedback_table = tk.Frame(feedback_panel, bg=PANEL)
        feedback_table.pack(fill="x", padx=8, pady=(0, 6))
        # 反馈区较宽，把数值列均匀撑开，8 台同时显示时不至于挤在左边
        for col in (2, 3, 4, 5, 6):
            feedback_table.columnconfigure(col, weight=1)

        feedback_headers = ("ID", "状态", "输出rpm", "转子rpm",
                            "电流A", "温度", "错误")
        for col, text in enumerate(feedback_headers):
            tk.Label(feedback_table, text=text, bg=PANEL, fg=MUTED,
                     font=(FONT_UI, 8, "bold")).grid(
                row=0, column=col, padx=4, pady=(0, 3), sticky="w")

        for mid in range(1, MAX_MOTORS + 1):
            row = mid
            row_bg = PANEL if mid % 2 else BG
            feedback_table.grid_rowconfigure(row, minsize=30)

            tk.Label(feedback_table, text=f"#{mid}", bg=row_bg, fg=COLORS[mid],
                     font=(FONT_UI, 9, "bold")).grid(
                row=row, column=0, padx=(6, 4), pady=1, sticky="w")

            online = tk.Label(feedback_table, text="● 未分配", bg=row_bg,
                              fg=MUTED, font=(FONT_UI, 8), width=7, anchor="w")
            online.grid(row=row, column=1, padx=4, pady=1, sticky="w")
            self.row_online[mid] = online

            out_label = tk.Label(feedback_table, text="--", bg=row_bg, fg=FG,
                                 font=(FONT_MONO, 11, "bold"), width=7,
                                 anchor="w")
            out_label.grid(row=row, column=2, padx=4, pady=1, sticky="w")

            values: dict[str, tk.Label] = {"out": out_label}
            for col, key, width, font in (
                (3, "rotor", 7, (FONT_MONO, 9)),
                (4, "cur", 7, (FONT_MONO, 9)),
                (5, "temp", 4, (FONT_MONO, 9)),
                (6, "err", 14, (FONT_UI, 8)),
            ):
                label = tk.Label(feedback_table, text="--", bg=row_bg, fg=FG,
                                 font=font, width=width, anchor="w")
                label.grid(row=row, column=col, padx=4, pady=1, sticky="we")
                values[key] = label
            self.row_values[mid] = values

        # ---------------- 批量操作条 ----------------
        bulk = tk.Frame(self, bg=PANEL)
        bulk.pack(fill="x", padx=14, pady=4, ipady=5)

        tk.Label(bulk, text="批量", bg=PANEL, fg=MUTED,
                 font=(FONT_UI, 9, "bold")).pack(side="left", padx=(10, 6))

        self.sel_all_btn = self._button(
            bulk, "全选已分配", lambda: self._select_by_model(None))
        self.sel_all_btn.pack(side="left", padx=(0, 4))

        self.sel_3508_btn = self._button(
            bulk, "全选3508", lambda: self._select_by_model(MODEL_M3508))
        self.sel_3508_btn.pack(side="left", padx=(0, 4))

        self.sel_2006_btn = self._button(
            bulk, "全选2006", lambda: self._select_by_model(MODEL_M2006))
        self.sel_2006_btn.pack(side="left", padx=(0, 4))

        self.sel_6020_btn = self._button(
            bulk, "全选6020", lambda: self._select_by_model(MODEL_GM6020))
        self.sel_6020_btn.pack(side="left", padx=(0, 4))

        self.sel_none_btn = self._button(
            bulk, "全不选", lambda: self._select_by_model(-1))
        self.sel_none_btn.pack(side="left", padx=(0, 12))

        self.send_sel_btn = self._button(
            bulk, "下发选中转速", self._send_selected_targets)
        self.send_sel_btn.pack(side="left", padx=(0, 4))

        self.pid_sel_btn = self._button(
            bulk, "下发选中PID", self._send_selected_pids)
        self.pid_sel_btn.pack(side="left", padx=(0, 12))

        self.stop_btn = tk.Button(
            bulk, text="停止全部", command=self._stop_all,
            bg="#b71c1c", fg="#ffffff", activebackground=RED,
            activeforeground="#ffffff", relief="flat",
            font=(FONT_UI, 9, "bold"), padx=10, pady=2, cursor="hand2",
        )
        self.stop_btn.pack(side="left", padx=(0, 10))

        self.action_status = tk.Label(bulk, text="", bg=PANEL, fg=MUTED,
                                      font=(FONT_UI, 9))
        self.action_status.pack(side="right", padx=(0, 10))

        # ---------------- 曲线：只保留输出轴转速 ----------------
        plots = tk.Frame(self, bg=BG)
        plots.pack(fill="both", expand=True, padx=14, pady=(4, 8))

        self.speed_plot = PlotCanvas(
            plots, "输出轴转速（勾选的电机）", "rpm", fmt="{:.1f}",
            default_range=(-20.0, 20.0),
        )
        self.speed_plot.pack(fill="both", expand=True)

        self.stat_label = tk.Label(
            self, text="就绪。为 ID 选择型号后点“应用配置”，再下发转速。",
            bg=BG, fg=MUTED, anchor="w", font=(FONT_UI, 9))
        self.stat_label.pack(fill="x", padx=16, pady=(0, 8))

        self._sync_model_labels()
        self._set_row_states()

    # -------------------------------------------------------------- actions
    def _apply_config_clicked(self) -> None:
        self._apply_config(send=True)

    def _apply_config(self, send: bool) -> None:
        new_models: dict[int, int] = {}
        for mid in range(1, MAX_MOTORS + 1):
            name = self.model_vars[mid].get()
            model = MODEL_NAME_TO_ID.get(name, MODEL_NONE)
            if not model_allowed_for_id(model, mid):
                model = MODEL_NONE
            new_models[mid] = model

        changed = [
            mid for mid in range(1, MAX_MOTORS + 1)
            if new_models[mid] != self.models[mid]
        ]

        serial_ready = self.connected and self.mode == "serial" and self.reader

        if send and serial_ready:
            self.reader.send("$STOP\r\n")
        self.active_targets.clear()
        self.keepalive_enabled = False

        # 应用配置会先停止全部，界面上的目标也统一归零
        for mid in range(1, MAX_MOTORS + 1):
            self.target_vars[mid].set("0")

        for mid in changed:
            params = model_params(new_models[mid])
            values = params["pid"] if new_models[mid] != MODEL_NONE else (0.0, 0.0, 0.0)
            for key, value in zip(("kp", "ki", "kd"), values):
                self.pid_vars[mid][key].set(f"{value:g}")
            self.select_vars[mid].set(new_models[mid] != MODEL_NONE)
            self.store.clear_motor(mid)

        self.models = new_models
        self.store.set_models(new_models)
        self._sync_model_labels()

        ok = True
        if send and serial_ready:
            for mid in range(1, MAX_MOTORS + 1):
                if not self.reader.send(f"$CFG,{mid},{new_models[mid]}\r\n"):
                    ok = False
                    break
            if ok:
                for mid in range(1, MAX_MOTORS + 1):
                    if new_models[mid] == MODEL_NONE:
                        continue
                    if not self._send_pid_command(mid, quiet=True):
                        ok = False
                        break

        self._set_row_states()
        self._save_config()

        assigned = sum(1 for m in new_models.values() if m != MODEL_NONE)
        if not ok:
            self.config_status.config(text="配置下发失败，检查串口", fg=RED)
        elif send and serial_ready:
            self.config_status.config(text=f"配置已下发（{assigned} 台）", fg=GREEN)
        elif self.mode == "demo":
            self.config_status.config(text="演示配置已应用（本地）", fg=BLUE)
        else:
            self.config_status.config(text="配置已保存到本地（未连接）", fg=MUTED)

        self._reset_auto_recover_watch()

    def _reset_auto_recover_watch(self) -> None:
        """重新开始统计遥测间隔，等待下一帧 $M 后再允许自动恢复。"""
        _, _, rx_count, _ = self.store.snapshot()
        self._last_rx_count = rx_count
        self._last_rx_time = time.monotonic()
        self._auto_recover_armed = False

    def _auto_recover_config(self) -> None:
        """遥测中断时尝试重发配置：先停车，绝不自动恢复目标。"""
        if not (self.connected and self.mode == "serial" and self.reader is not None):
            return

        ok = self.reader.send("$STOP\r\n")
        self.active_targets.clear()
        self.keepalive_enabled = False
        for mid in range(1, MAX_MOTORS + 1):
            self.target_vars[mid].set("0")

        if ok:
            for mid in range(1, MAX_MOTORS + 1):
                if not self.reader.send(f"$CFG,{mid},{self.models[mid]}\r\n"):
                    ok = False
                    break

        if ok:
            for mid in range(1, MAX_MOTORS + 1):
                if self.models[mid] == MODEL_NONE:
                    continue
                if not self._send_pid_command(mid, quiet=True):
                    ok = False
                    break

        if ok:
            self.config_status.config(
                text="遥测中断，已自动重发配置（目标保持 0）", fg=YELLOW)
            self.action_status.config(
                text="检测到固件可能复位：已停车并重发型号配置，请重新下发目标",
                fg=YELLOW)
        else:
            self.config_status.config(text="自动重发配置失败，检查串口", fg=RED)

    def _sync_model_labels(self) -> None:
        for mid in range(1, MAX_MOTORS + 1):
            self.row_model_labels[mid].config(text=MODEL_NAMES[self.models[mid]])

    def _set_row_states(self) -> None:
        serial_ready = self.connected and self.mode == "serial" and self.reader
        any_assigned = any(m != MODEL_NONE for m in self.models.values())

        for mid in range(1, MAX_MOTORS + 1):
            enabled = bool(serial_ready) and self.models[mid] != MODEL_NONE
            state = "normal" if enabled else "disabled"
            self.target_entries[mid].config(state=state)
            for key in ("kp", "ki", "kd"):
                self.pid_entries[mid][key].config(state=state)
            self.target_buttons[mid].config(state=state)
            self.pid_buttons[mid].config(state=state)

        bulk_state = "normal" if (serial_ready and any_assigned) else "disabled"
        self.send_sel_btn.config(state=bulk_state)
        self.pid_sel_btn.config(state=bulk_state)
        self.stop_btn.config(state="normal" if serial_ready else "disabled")

    def _select_by_model(self, model: int | None) -> None:
        for mid in range(1, MAX_MOTORS + 1):
            if model is None:
                self.select_vars[mid].set(self.models[mid] != MODEL_NONE)
            elif model == -1:
                self.select_vars[mid].set(False)
            else:
                self.select_vars[mid].set(self.models[mid] == model)

    def _parse_number(self, text: str) -> float | None:
        try:
            value = float(text.strip())
        except ValueError:
            return None
        if not math.isfinite(value):
            return None
        return value

    def _send_target(self, mid: int, quiet: bool = False) -> bool:
        if not self.connected or self.mode != "serial" or self.reader is None:
            if not quiet:
                messagebox.showwarning(
                    "未连接串口",
                    "请先连接 USB-TTL 串口。演示模式不能下发目标转速。",
                )
            return False
        if self.models[mid] == MODEL_NONE:
            if not quiet:
                messagebox.showwarning("未分配", f"M{mid} 还没有分配型号。")
            return False

        params = model_params(self.models[mid])
        value = self._parse_number(self.target_vars[mid].get())
        if value is None:
            if not quiet:
                messagebox.showerror("格式错误", "请输入数字，例如 500 或 -500。")
            return False

        max_out = params["max_output_rpm"]
        clamped = max(-max_out, min(max_out, value))
        target_rpm = int(round(clamped))
        int_max = int(max_out)
        target_rpm = max(-int_max, min(int_max, target_rpm))
        self.target_vars[mid].set(str(target_rpm))

        if not self.reader.send(f"$S,{mid},{target_rpm}\r\n"):
            if not quiet:
                self.action_status.config(text="发送失败，检查串口", fg=RED)
            return False

        self.active_targets[mid] = target_rpm
        self.keepalive_enabled = True
        self._last_keepalive = time.monotonic()

        if not quiet:
            if abs(clamped - value) > 1e-6:
                self.action_status.config(
                    text=f"已发送 M{mid} 目标 {target_rpm} rpm（已限幅）",
                    fg=YELLOW,
                )
            else:
                self.action_status.config(
                    text=f"已发送 M{mid} 目标 {target_rpm} rpm", fg=GREEN
                )
        return True

    def _send_pid_command(self, mid: int, quiet: bool = False) -> bool:
        if not self.connected or self.mode != "serial" or self.reader is None:
            if not quiet:
                messagebox.showwarning(
                    "未连接串口",
                    "请先连接 USB-TTL 串口。演示模式不能下发 PID。",
                )
            return False
        if self.models[mid] == MODEL_NONE:
            if not quiet:
                messagebox.showwarning("未分配", f"M{mid} 还没有分配型号。")
            return False

        values = {}
        for key in ("kp", "ki", "kd"):
            value = self._parse_number(self.pid_vars[mid][key].get())
            if value is None:
                if not quiet:
                    messagebox.showerror(
                        "PID 格式错误", f"M{mid} {key.upper()} 不是有限数字。"
                    )
                return False
            value = max(0.0, min(PID_LIMITS[key], value))
            self.pid_vars[mid][key].set(f"{value:g}")
            values[key] = value

        command = (
            f"$P,{mid},"
            f"{int(round(values['kp'] * 1000))},"
            f"{int(round(values['ki'] * 1000))},"
            f"{int(round(values['kd'] * 1000))}\r\n"
        )
        if not self.reader.send(command):
            if not quiet:
                self.action_status.config(text="PID 发送失败，检查串口", fg=RED)
            return False
        if not quiet:
            self.action_status.config(text=f"已下发 M{mid} PID", fg=GREEN)
        return True

    def _send_pid(self, mid: int) -> None:
        self._send_pid_command(mid)

    def _send_selected_targets(self) -> None:
        mids = [
            mid for mid in range(1, MAX_MOTORS + 1)
            if self.select_vars[mid].get() and self.models[mid] != MODEL_NONE
        ]
        if not mids:
            messagebox.showinfo("没有选中电机", "请先勾选要下发的已分配电机。")
            return
        ok = sum(1 for mid in mids if self._send_target(mid, quiet=True))
        fail = len(mids) - ok
        text = f"已下发选中转速 {ok} 台"
        if fail:
            text += f"，失败 {fail} 台"
        self.action_status.config(text=text, fg=GREEN if not fail else YELLOW)

    def _send_selected_pids(self) -> None:
        mids = [
            mid for mid in range(1, MAX_MOTORS + 1)
            if self.select_vars[mid].get() and self.models[mid] != MODEL_NONE
        ]
        if not mids:
            messagebox.showinfo("没有选中电机", "请先勾选要下发的已分配电机。")
            return
        ok = sum(1 for mid in mids if self._send_pid_command(mid, quiet=True))
        fail = len(mids) - ok
        text = f"已下发选中 PID {ok} 台"
        if fail:
            text += f"，失败 {fail} 台"
        self.action_status.config(text=text, fg=GREEN if not fail else YELLOW)

    def _stop_all(self) -> None:
        if not self.connected or self.mode != "serial" or self.reader is None:
            messagebox.showwarning(
                "未连接串口",
                "请先连接 USB-TTL 串口。演示模式不能下发停止命令。",
            )
            return

        if self.reader.send("$STOP\r\n"):
            self.keepalive_enabled = False
            self.active_targets.clear()
            for mid in range(1, MAX_MOTORS + 1):
                self.target_vars[mid].set("0")
            self.action_status.config(text="已发送：停止全部", fg=RED)
        else:
            self.action_status.config(text="发送失败，检查串口", fg=RED)

    def _keepalive(self) -> None:
        """关闭上位机或拔线后，固件 1 s 收不到命令会自动停车。"""
        if not self.keepalive_enabled:
            return
        if not self.connected or self.mode != "serial" or self.reader is None:
            return

        now = time.monotonic()
        if now - self._last_keepalive < 0.3:
            return
        self._last_keepalive = now

        for mid, target in list(self.active_targets.items()):
            if self.models[mid] == MODEL_NONE:
                self.active_targets.pop(mid, None)
                continue
            if not self.reader.send(f"$S,{mid},{target}\r\n"):
                break

    # ---------------------------------------------------------- connection
    def _toggle_connect(self) -> None:
        if self.connected:
            self._disconnect()
        else:
            self._connect()

    def _connect(self) -> None:
        if self.demo_var.get():
            self._start_demo()
            return

        if not HAS_SERIAL:
            messagebox.showerror(
                "缺少 pyserial",
                "未安装 pyserial。\n\n请运行：\n"
                "python -m pip install pyserial",
            )
            return

        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning(
                "没有串口",
                "没有可用串口。请接好 USB-TTL，点“刷新”后再连接。",
            )
            return

        try:
            baud = int(self.baud_var.get())
        except ValueError:
            baud = 115200

        try:
            reader = SerialReader(port, baud, self.store)
        except Exception as exc:
            messagebox.showerror(
                "打开串口失败", f"{port} @ {baud}\n\n{exc}"
            )
            return

        reader.start()
        reader.send("$STOP\r\n")
        self.reader = reader
        self.connected = True
        self.mode = "serial"
        self.active_targets = {}
        self.keepalive_enabled = False
        self._last_keepalive = 0.0
        self.connect_btn.config(text="断开", bg=RED)
        self.conn_label.config(text=f"已连接 {port} @ {baud}", fg=GREEN)
        self.stat_label.config(text=f"已连接 {port}，正在下发型号配置…")
        self._set_port_controls(False)
        self._apply_config(send=True)
        self.stat_label.config(text=f"已连接 {port}，等待 $M 数据帧…")

    def _start_demo(self) -> None:
        if all(model == MODEL_NONE for model in self.models.values()):
            demo_models = {
                1: MODEL_M3508,
                2: MODEL_M3508,
                3: MODEL_M2006,
                5: MODEL_GM6020,
            }
            for mid, model in demo_models.items():
                self.model_vars[mid].set(MODEL_NAMES[model])
            self._apply_config(send=False)

        self.demo = DemoSource(self.store)
        self.demo.start()
        self.connected = True
        self.mode = "demo"
        self.keepalive_enabled = False
        self.connect_btn.config(text="断开", bg=RED)
        self.conn_label.config(text="演示模式（模拟数据）", fg=BLUE)
        self.stat_label.config(text="演示模式：数据本地生成，用于检查界面。")
        self._set_port_controls(False)
        self._set_row_states()

    def _disconnect(self) -> None:
        if self.reader is not None:
            self.reader.send("$STOP\r\n")
            self.reader.stop()
            self.reader.join(timeout=1.0)
            self.reader = None
        if self.demo is not None:
            self.demo.stop()
            self.demo.join(timeout=1.0)
            self.demo = None
        self.connected = False
        self.mode = ""
        self.keepalive_enabled = False
        self._auto_recover_armed = False
        self.active_targets.clear()
        self.connect_btn.config(text="连接", bg=BLUE)
        self.conn_label.config(text="未连接", fg=MUTED)
        self.stat_label.config(text="已断开。")
        self._set_port_controls(True)
        self._set_row_states()

    def _demo_toggled(self) -> None:
        if self.connected:
            self._disconnect()
            self._connect()

    def _set_port_controls(self, enabled: bool) -> None:
        state = "readonly" if enabled else "disabled"
        self.port_box.config(state=state)
        self.baud_box.config(state=state)
        self.refresh_btn.config(state="normal" if enabled else "disabled")

    # --------------------------------------------------------------- misc
    def _toggle_pause(self) -> None:
        self.paused = not self.paused
        self.pause_btn.config(text="继续" if self.paused else "暂停")

    def _clear_data(self) -> None:
        self.store.clear()
        self.speed_plot.set_data(time.monotonic(), {})
        self._reset_auto_recover_watch()
        self.stat_label.config(text="数据已清空。")

    def _toggle_log(self) -> None:
        if self.log_var.get():
            os.makedirs(LOG_DIR, exist_ok=True)
            path = os.path.join(
                LOG_DIR, time.strftime("motor_%Y%m%d_%H%M%S.csv")
            )
            try:
                self.store.open_log(path)
            except Exception as exc:
                self.log_var.set(False)
                messagebox.showerror("无法创建日志", str(exc))
                return
            self.stat_label.config(text=f"正在记录：{path}")
        else:
            self.store.close_log()
            self.stat_label.config(text="已停止记录。")

    def _open_log_dir(self) -> None:
        os.makedirs(LOG_DIR, exist_ok=True)
        try:
            os.startfile(LOG_DIR)
        except Exception as exc:
            messagebox.showerror("无法打开目录", str(exc))

    def _refresh_ports(self) -> None:
        ports: list[str] = []
        if HAS_SERIAL:
            try:
                ports = [port.device for port in list_ports.comports()]
            except Exception:
                ports = []
        self.port_box.config(values=ports)
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])
        if not ports:
            self.port_var.set("")

    def _auto_start(self) -> None:
        if self.args.demo:
            self.demo_var.set(True)
            self._connect()
        elif self.args.port:
            self.port_var.set(self.args.port)
            self._connect()

    # --------------------------------------------------------------- update
    def _tick(self) -> None:
        if self._closing:
            return

        error = self.store.take_connection_error()
        if error and self.connected:
            self._disconnect()
            messagebox.showerror("串口断开", error)

        now, states, rx_count, bad_count = self.store.snapshot()

        elapsed = now - self._rate_time
        if elapsed >= 0.5:
            self._rate = (rx_count - self._rate_count) / elapsed
            self._rate_time = now
            self._rate_count = rx_count

        assigned = [
            mid for mid in range(1, MAX_MOTORS + 1)
            if self.models[mid] != MODEL_NONE
        ]

        # 收到过遥测后才开始计时；一次中断只尝试一次，遥测恢复后重新武装
        if rx_count != self._last_rx_count:
            self._last_rx_count = rx_count
            self._last_rx_time = now
            self._auto_recover_armed = True

        if (self._auto_recover_armed and assigned
                and self.connected and self.mode == "serial"
                and self.reader is not None
                and (now - self._last_rx_time) > AUTO_RECOVER_TIMEOUT):
            self._auto_recover_armed = False
            self._auto_recover_config()

        if not self.paused:
            self._update_rows(states)
            selected = [
                mid for mid in range(1, MAX_MOTORS + 1)
                if self.select_vars[mid].get() and self.models[mid] != MODEL_NONE
            ]
            speed_data = {
                mid: [(s.t, s.output_rpm) for s in states[mid]["samples"]]
                for mid in selected
            }
            self.speed_plot.set_data(now, speed_data)

        self.rate_label.config(text=f"接收 {self._rate:.1f} 帧/s")

        online = sum(1 for mid in assigned if states[mid]["online"])
        parts = [f"在线 {online}/{len(assigned)}"]
        if not assigned:
            parts[0] = "未分配电机"
        if bad_count:
            parts.append(f"无效行 {bad_count}")
        if self.store.log_path:
            parts.append(f"记录：{os.path.basename(self.store.log_path)}")
        if self.paused:
            parts.append("界面已暂停")
        self.stat_label.config(text="   |   ".join(parts))

        self._keepalive()
        self.after(100, self._tick)

    def _update_rows(self, states) -> None:
        for mid in range(1, MAX_MOTORS + 1):
            model = self.models[mid]
            labels = self.row_values[mid]
            online = self.row_online[mid]

            if model == MODEL_NONE:
                online.config(text="● 未分配", fg=MUTED)
                for key in ("out", "rotor", "cur", "temp", "err"):
                    labels[key].config(text="--", fg=MUTED)
                continue

            state = states[mid]
            params = model_params(model)
            is_online = state["online"]
            online.config(
                text="● 在线" if is_online else "● 离线",
                fg=GREEN if is_online else MUTED,
            )

            if state["last_t"] <= 0:
                for key in ("out", "rotor", "cur", "temp", "err"):
                    labels[key].config(text="--", fg=MUTED)
                continue

            labels["out"].config(text=f"{state['output_rpm']:.1f}")
            labels["rotor"].config(text=f"{state['rpm']}")
            labels["cur"].config(text=f"{state['current_a']:.2f}")
            if params["has_temp"]:
                labels["temp"].config(text=f"{state['temp']}", fg=FG)
            else:
                labels["temp"].config(text="—", fg=MUTED)

            if model == MODEL_GM6020 and state["speed_fault"]:
                fault = state["speed_fault"]
                labels["err"].config(text=GM6020_SPEED_FAULTS.get(fault, str(fault)), fg=RED)
            elif params.get("has_error", True):
                err = state["err"]
                labels["err"].config(
                    text=error_text(model, err), fg=RED if err else FG
                )
            else:
                labels["err"].config(text="—", fg=MUTED)

    # ----------------------------------------------------------------- close
    def _on_close(self) -> None:
        self._closing = True
        self._save_config()
        self._disconnect()
        self.store.close_log()
        self.destroy()


def enable_dpi_awareness() -> None:
    if sys.platform != "win32":
        return
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass


def list_serial_ports() -> None:
    if not HAS_SERIAL:
        print("pyserial 未安装：python -m pip install pyserial")
        return
    ports = list(list_ports.comports())
    if not ports:
        print("未发现串口。")
        return
    for port in ports:
        print(f"{port.device}\t{port.description}\t{port.hwid}")


def run_selftest() -> None:
    store = DataStore()
    store.set_models({1: MODEL_M3508, 3: MODEL_M2006, 5: MODEL_GM6020})

    assert parse_frame("$M,1,1234,560,-500,28,0\r\n", store)
    assert parse_frame("$M,3,2000,720,-1000,0,0\r\n", store)
    assert parse_frame("$M,5,4000,120,-2000,35,0\r\n", store)
    _, states, rx_count, _ = store.snapshot()
    assert rx_count == 3

    state = states[1]
    assert state["ecd"] == 1234
    assert state["rpm"] == 560
    assert abs(state["current_a"] - (-500 / 819.2)) < 1e-9
    assert abs(state["output_rpm"] - (560 / 19.0)) < 1e-9
    assert state["online"]

    state = states[3]
    assert abs(state["current_a"] - (-1000 / 1000.0)) < 1e-9
    assert abs(state["output_rpm"] - (720 / 36.0)) < 1e-9

    state = states[5]
    assert abs(state["current_a"] - (-2000 / (16384.0 / 3.0))) < 1e-9
    assert abs(state["output_rpm"] - 120.0) < 1e-9

    assert error_text(MODEL_M3508, 8) == "过热 ≥125℃"
    assert error_text(MODEL_M2006, 6) == "堵转"
    assert error_text(MODEL_M2006, 8) == "未知(8)"
    assert error_text(MODEL_GM6020, 0) == "—"

    assert not parse_frame("$M,9,0,0,0,0,0", store)
    assert not parse_frame("garbage", store)
    assert not parse_frame("$M,1,0,0,0,0", store)
    assert not parse_frame("$M,1,8192,0,0,0,0", store)
    assert not parse_frame("$M,1,0,0,16385,0,0", store)

    store.mark_bad()
    _, _, _, bad_count = store.snapshot()
    assert bad_count == 1

    assert model_params(MODEL_M3508)["pid"] == (2.5, 3.0, 0.0)
    assert model_params(MODEL_M2006)["pid"] == (1.5, 2.0, 0.0)
    assert model_params(MODEL_GM6020)["pid"] == (8.0, 2.0, 0.0)
    assert model_params(MODEL_GM6020)["max_output_rpm"] == 300.0

    assert model_allowed_for_id(MODEL_GM6020, 5)
    assert model_allowed_for_id(MODEL_GM6020, 7)
    assert not model_allowed_for_id(MODEL_GM6020, 4)
    assert not model_allowed_for_id(MODEL_GM6020, 8)
    assert model_allowed_for_id(MODEL_M3508, 8)
    print("selftest OK")


def main() -> None:
    parser = argparse.ArgumentParser(description="电机驱动上位机")
    parser.add_argument("--demo", action="store_true", help="启动演示模式")
    parser.add_argument("--port", help="自动连接的串口，如 COM5")
    parser.add_argument("--baud", type=int, default=115200, help="波特率")
    parser.add_argument("--list", action="store_true", help="列出串口后退出")
    parser.add_argument("--selftest", action="store_true", help="解析自检")
    args = parser.parse_args()

    if args.list:
        list_serial_ports()
        return
    if args.selftest:
        run_selftest()
        return

    enable_dpi_awareness()
    app = MotorDriverApp(args)
    app.mainloop()


if __name__ == "__main__":
    main()
