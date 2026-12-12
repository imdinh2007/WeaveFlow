#!/usr/bin/env python3
"""
WeaveFlow — Cross-Platform 4-DOF Arm Live Keyboard Teleop & Calibration Helper
Target firmware: firmware/WeaveFlow_ArmCalib/WeaveFlow_ArmCalib.ino (115200 baud)

Features:
  - Cross-platform instant single-key input (Windows msvcrt, macOS/Linux termios)
    with ZERO root/admin privileges and ONLY `pyserial` dependency.
  - Pure-ANSI live HUD synced via structured `@STATE` telemetry from UNO R4 Minima.
  - Instant E-STOP (`Space` or `x`) sends raw `'!'` byte immediately (0 ms wait).
  - Command & Calibration Menu (`:` or `m`) for `ARM <ch>`, `NUDGE`, `MARK`,
    `LIMIT`, `SET`, `SAVE`, `GOTO`, `TEST`, JSON Save/Load+Sync, and
    direct `weaveflow_angles.h` C++ export.

PC OPERATOR HMI & CALIBRATION PERSISTENCE:
While the Arduino UNO R4 Minima handles real-time 50 Hz servo control, this
Python script acts as the PC-side Human-Machine Interface (HMI) for calibrating
WeaveFlow's 6 diorama stations (INBOUND, PAINT, DOOR & GLASS, WHEELS, BUFFER,
OUTBOUND). It solves three practical engineering problems:
  1. Instant keyboard jogging (no pressing Enter after every 1-deg nudge).
  2. Persistent backup (`calibration_profile.json`) because UNO R4 RAM clears
     whenever USB is unplugged or reset.
  3. One-click generation of `weaveflow_angles.h` so calibrated station poses
     drop 1-to-1 into the final WeaveFlow ESP32 Job Shop firmware.
"""

from __future__ import annotations

import argparse
from collections import deque
import ctypes
from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("[ERR] Missing 'pyserial'. Install it with:\n  pip install -r requirements.txt")
    sys.exit(1)

IS_WINDOWS = os.name == "nt"
if IS_WINDOWS:
    import msvcrt
else:
    import select
    import termios
    import tty

# --- Constants matching firmware/WeaveFlow_ArmCalib/config.h ---
SERVO_US_MIN = 500
SERVO_US_MAX = 2400

JOINT_LABELS = [
    "CH0 Base (DE)",
    "CH1 Shoulder (VAI)",
    "CH2 Elbow (KHUYU)",
    "CH3 Gripper (KEP)",
]

STATION_META = [
    ("INBOUND", "Vào"),
    ("PAINT", "Sơn"),
    ("DOOR & GLASS", "Cửa & Kính"),
    ("WHEELS", "Bánh xe"),
    ("BUFFER", "Ô chờ"),
    ("OUTBOUND", "Xuất hàng"),
]

# ANSI Color helpers
RESET = "\x1b[0m"
BOLD = "\x1b[1m"
DIM = "\x1b[2m"
RED = "\x1b[31m"
GREEN = "\x1b[32m"
YELLOW = "\x1b[33m"
CYAN = "\x1b[36m"
WHITE = "\x1b[37m"
BG_RED = "\x1b[41m"
BG_GREEN = "\x1b[42m"
BG_YELLOW = "\x1b[43m"


def enable_windows_ansi() -> None:
    """Enable VT100/ANSI escape processing in Windows 10/11 terminals."""
    if not IS_WINDOWS:
        return
    try:
        kernel32 = ctypes.windll.kernel32
        handle = kernel32.GetStdHandle(-11)  # STD_OUTPUT_HANDLE
        mode = ctypes.c_uint32()
        if kernel32.GetConsoleMode(handle, ctypes.byref(mode)):
            kernel32.SetConsoleMode(handle, mode.value | 0x0004)  # ENABLE_VIRTUAL_TERMINAL_PROCESSING
    except Exception:
        pass


def angle_to_us(deg: int) -> int:
    deg_c = max(0, min(180, deg))
    return round(SERVO_US_MIN + (deg_c / 180.0) * (SERVO_US_MAX - SERVO_US_MIN))


@dataclass
class StationPose:
    de: int = 90
    tren: List[int] = field(default_factory=lambda: [90, 90])
    duoi: List[int] = field(default_factory=lambda: [90, 90])
    tren_saved: bool = False
    duoi_saved: bool = False


# PC-SIDE MIRROR OF FIRMWARE STATE:
# `ArmState` holds the live twin of the UNO R4's `CalibStore` + `ServoDriver`
# state (synced via `@STATE` and `@PROF` telemetry). It knows how to serialize
# to `calibration_profile.json` (for lab backups) and format `weaveflow_angles.h`
# (for 1-to-1 drop-in use in the final WeaveFlow ESP32 Job Shop firmware).
@dataclass
class ArmState:
    armed_mask: int = 0
    step_deg: int = 1
    pos: List[int] = field(default_factory=lambda: [90, 90, 90, 90])
    goc_min: List[int] = field(default_factory=lambda: [60, 75, 75, 75])
    goc_max: List[int] = field(default_factory=lambda: [120, 115, 115, 105])
    invert: List[bool] = field(default_factory=lambda: [False, False, False, False])
    kep_mo: int = 90
    kep_dong: int = 90
    nghi: List[int] = field(default_factory=lambda: [90, 90, 90])
    nghi_saved: bool = False
    kep_mo_saved: bool = False
    kep_dong_saved: bool = False
    stations: List[StationPose] = field(default_factory=lambda: [StationPose() for _ in range(6)])
    last_rx_time: float = 0.0

    def to_profile_dict(self) -> Dict:
        return {
            "schema": "weaveflow_arm_calib_v1",
            "pca9685": {
                "i2c_addr": "0x40",
                "pwm_freq_hz": 50,
                "osc_freq_hz": 27000000,
                "pulse_us_min": SERVO_US_MIN,
                "pulse_us_max": SERVO_US_MAX,
            },
            "gocMin": list(self.goc_min),
            "gocMax": list(self.goc_max),
            "KEP_MO": self.kep_mo,
            "KEP_DONG": self.kep_dong,
            "NGHI": list(self.nghi),
            "DE": [st.de for st in self.stations],
            "TREN": [list(st.tren) for st in self.stations],
            "DUOI": [list(st.duoi) for st in self.stations],
            "saved": {
                "NGHI": self.nghi_saved,
                "KEP_MO": self.kep_mo_saved,
                "KEP_DONG": self.kep_dong_saved,
                "TREN": [st.tren_saved for st in self.stations],
                "DUOI": [st.duoi_saved for st in self.stations],
            },
        }

    def format_weaveflow_header(self) -> str:
        lines: List[str] = [
            "#pragma once",
            "// ============================================================================",
            "// WeaveFlow ESP32 Calibration Angles (Raw PCA9685 Angles: 500-2400 us @ 50Hz)",
            "// Generated by tools/arm_teleop.py from Arduino UNO R4 Minima calibration",
            "// ============================================================================",
            "",
            "// Order: { Base (CH0), Shoulder (CH1), Elbow (CH2), Gripper (CH3) }",
            f"int gocMin[4] = {{ {', '.join(str(x) for x in self.goc_min)} }};",
            f"int gocMax[4] = {{ {', '.join(str(x) for x in self.goc_max)} }};",
            "",
            f"int KEP_MO   = {self.kep_mo};" + ("" if self.kep_mo_saved else " // [UNSAVED]"),
            f"int KEP_DONG = {self.kep_dong};" + ("" if self.kep_dong_saved else " // [UNSAVED]"),
            "",
            "// Stations 0..5: INBOUND, PAINT, DOOR & GLASS, WHEELS, BUFFER, OUTBOUND",
            f"int DE[6] = {{ {', '.join(str(st.de) for st in self.stations)} }};",
            "",
            "// { Shoulder, Elbow } safe-height above each station",
            "int TREN[6][2] = {",
        ]
        for idx, (code, vn) in enumerate(STATION_META):
            st = self.stations[idx]
            comma = "," if idx < 5 else " "
            tag = "" if st.tren_saved else " [UNSAVED]"
            lines.append(f"  {{ {st.tren[0]}, {st.tren[1]} }}{comma} // {idx}: {code} ({vn}){tag}")
        lines.append("};")
        lines.append("")
        lines.append("// { Shoulder, Elbow } pick/place pose at each station")
        lines.append("int DUOI[6][2] = {")
        for idx, (code, vn) in enumerate(STATION_META):
            st = self.stations[idx]
            comma = "," if idx < 5 else " "
            tag = "" if st.duoi_saved else " [UNSAVED]"
            lines.append(f"  {{ {st.duoi[0]}, {st.duoi[1]} }}{comma} // {idx}: {code} ({vn}){tag}")
        lines.append("};")
        lines.append("")
        lines.append("// { Base, Shoulder, Elbow } home/rest pose")
        nghi_tag = "" if self.nghi_saved else " // [UNSAVED]"
        lines.append(f"int NGHI[3] = {{ {self.nghi[0]}, {self.nghi[1]}, {self.nghi[2]} }};{nghi_tag}")
        lines.append("")
        return "\n".join(lines)


class RawKeyReader:
    """Cross-platform non-blocking single-key reader (no Enter, no root)."""

    def __init__(self) -> None:
        self._posix_fd: Optional[int] = None
        self._posix_old = None
        self._active = False

    def enter_raw(self) -> None:
        if self._active:
            return
        if not IS_WINDOWS and sys.stdin.isatty():
            self._posix_fd = sys.stdin.fileno()
            self._posix_old = termios.tcgetattr(self._posix_fd)
            tty.setcbreak(self._posix_fd)
        self._active = True

    def exit_raw(self) -> None:
        if not self._active:
            return
        if not IS_WINDOWS and self._posix_fd is not None and self._posix_old is not None:
            termios.tcsetattr(self._posix_fd, termios.TCSADRAIN, self._posix_old)
            self._posix_old = None
        self._active = False

    def read_key(self, timeout_s: float = 0.05) -> Optional[str]:
        """Returns a key string ('a', ' ', 'UP', 'DOWN', 'CTRL_C', etc.) or None."""
        if IS_WINDOWS:
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                if msvcrt.kbhit():
                    ch = msvcrt.getwch()
                    if ch == "\x03":
                        return "CTRL_C"
                    if ch in ("\x00", "\xe0"):
                        code = msvcrt.getwch()
                        arrow_map = {"H": "UP", "P": "DOWN", "K": "LEFT", "M": "RIGHT"}
                        return arrow_map.get(code, None)
                    return ch
                time.sleep(0.005)
            return None

        if not sys.stdin.isatty():
            time.sleep(timeout_s)
            return None

        rlist, _, _ = select.select([sys.stdin], [], [], timeout_s)
        if not rlist:
            return None

        ch = os.read(sys.stdin.fileno(), 1).decode("utf-8", errors="ignore")
        if ch == "\x03":
            return "CTRL_C"
        if ch == "\x1b":
            # Check for escape sequence (e.g. Arrow Up = ESC [ A)
            r2, _, _ = select.select([sys.stdin], [], [], 0.015)
            if not r2:
                return "ESC"
            nxt = os.read(sys.stdin.fileno(), 1).decode("utf-8", errors="ignore")
            if nxt == "[":
                r3, _, _ = select.select([sys.stdin], [], [], 0.015)
                if r3:
                    code = os.read(sys.stdin.fileno(), 1).decode("utf-8", errors="ignore")
                    arrow_map = {"A": "UP", "B": "DOWN", "D": "LEFT", "C": "RIGHT"}
                    return arrow_map.get(code, None)
            return None
        return ch


# BACKGROUND TELEMETRY & COMMAND CONTROLLER:
# Runs a dedicated background thread (`_rx_loop`) that continuously reads
# `@STATE` / `@PROF` telemetry from the UNO R4 while the main thread handles
# zero-latency keyboard input and ANSI HUD redraws. `state_lock` protects
# shared `ArmState` data between the two threads.
class TeleopController:
    def __init__(self, port: str, baud: int, profile_path: Path, header_path: Path) -> None:
        self.port = port
        self.baud = baud
        self.profile_path = profile_path
        self.header_path = header_path

        self.ser: Optional[serial.Serial] = None
        self.state = ArmState()
        self.state_lock = threading.Lock()
        self.logs: deque[str] = deque(maxlen=10)
        self.stop_event = threading.Event()
        self.dump_done_event = threading.Event()
        self.hud_dirty = threading.Event()
        self.in_prompt = False
        self._reader_thread: Optional[threading.Thread] = None

    def add_log(self, msg: str) -> None:
        with self.state_lock:
            self.logs.append(msg)
        self.hud_dirty.set()

    def connect(self) -> None:
        self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
        # Allow Arduino UNO R4 USB CDC to settle after port open
        time.sleep(1.5)
        self.ser.reset_input_buffer()
        self._reader_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._reader_thread.start()
        self.send_line("STATUS")
        self.send_line("DUMP")

    def close(self) -> None:
        self.stop_event.set()
        if self._reader_thread and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=0.5)
        if self.ser and self.ser.is_open:
            self.ser.close()

    def send_raw_estop(self) -> None:
        """Immediate 1-byte E-STOP ('!'), zero newline delay."""
        if self.ser and self.ser.is_open:
            self.ser.write(b"!")
            self.ser.flush()

    def send_line(self, cmd: str) -> None:
        if self.ser and self.ser.is_open:
            self.ser.write((cmd.strip() + "\n").encode("utf-8"))
            self.ser.flush()

    def _rx_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                if not self.ser or not self.ser.is_open:
                    break
                raw = self.ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                self._handle_rx_line(line)
            except serial.SerialException as exc:
                self.add_log(f"[SER ERR] {exc}")
                break
            except Exception as exc:
                self.add_log(f"[RX ERR] {exc}")

    def _handle_rx_line(self, line: str) -> None:
        if line.startswith("@STATE "):
            self._parse_state(line[7:])
            self.hud_dirty.set()
            return
        if line == "@PROFILE_BEGIN":
            return
        if line.startswith("@PROF "):
            self._parse_prof(line[6:])
            self.hud_dirty.set()
            return
        if line == "@PROFILE_END":
            self.dump_done_event.set()
            self.hud_dirty.set()
            return

        self.add_log(line)

    def _parse_state(self, payload: str) -> None:
        kv: Dict[str, str] = {}
        for part in payload.split():
            if "=" in part:
                k, v = part.split("=", 1)
                kv[k] = v
        with self.state_lock:
            try:
                if "armed" in kv:
                    self.state.armed_mask = int(kv["armed"])
                if "step" in kv:
                    self.state.step_deg = int(kv["step"])
                if "pos" in kv:
                    self.state.pos = [int(x) for x in kv["pos"].split(",")]
                if "min" in kv:
                    self.state.goc_min = [int(x) for x in kv["min"].split(",")]
                if "max" in kv:
                    self.state.goc_max = [int(x) for x in kv["max"].split(",")]
                if "inv" in kv:
                    self.state.invert = [x == "1" for x in kv["inv"].split(",")]
                if "kep" in kv:
                    mo, dg = [int(x) for x in kv["kep"].split(",")]
                    self.state.kep_mo = mo
                    self.state.kep_dong = dg
                if "nghi" in kv:
                    self.state.nghi = [int(x) for x in kv["nghi"].split(",")]
                if "flags" in kv:
                    fmap = dict(item.split(":", 1) for item in kv["flags"].split(",") if ":" in item)
                    self.state.nghi_saved = fmap.get("nghi") == "1"
                    self.state.kep_mo_saved = fmap.get("kmo") == "1"
                    self.state.kep_dong_saved = fmap.get("kdong") == "1"
                    tmask = int(fmap.get("tren", "0"))
                    dmask = int(fmap.get("duoi", "0"))
                    for i in range(6):
                        self.state.stations[i].tren_saved = bool(tmask & (1 << i))
                        self.state.stations[i].duoi_saved = bool(dmask & (1 << i))
                self.state.last_rx_time = time.monotonic()
            except ValueError:
                pass

    def _parse_prof(self, payload: str) -> None:
        parts = payload.split()
        if not parts:
            return
        kind = parts[0]
        with self.state_lock:
            try:
                if kind == "LIMIT" and len(parts) == 4:
                    ch, mn, mx = int(parts[1]), int(parts[2]), int(parts[3])
                    if 0 <= ch < 4:
                        self.state.goc_min[ch] = mn
                        self.state.goc_max[ch] = mx
                elif kind == "KEP" and len(parts) == 5:
                    self.state.kep_mo = int(parts[1])
                    self.state.kep_dong = int(parts[2])
                    self.state.kep_mo_saved = parts[3] == "1"
                    self.state.kep_dong_saved = parts[4] == "1"
                elif kind == "NGHI" and len(parts) == 5:
                    self.state.nghi = [int(parts[1]), int(parts[2]), int(parts[3])]
                    self.state.nghi_saved = parts[4] == "1"
                elif kind == "ST" and len(parts) == 9:
                    st = int(parts[1])
                    if 0 <= st < 6:
                        sp = self.state.stations[st]
                        sp.de = int(parts[2])
                        sp.tren = [int(parts[3]), int(parts[4])]
                        sp.tren_saved = parts[5] == "1"
                        sp.duoi = [int(parts[6]), int(parts[7])]
                        sp.duoi_saved = parts[8] == "1"
            except ValueError:
                pass

    def request_dump_sync(self, timeout_s: float = 1.5) -> bool:
        self.dump_done_event.clear()
        self.send_line("DUMP")
        return self.dump_done_event.wait(timeout=timeout_s)

    # CALIBRATION PERSISTENCE (JSON <-> UNO R4 RAM):
    # `save_profile_json` pulls a fresh `DUMP` from the UNO R4 and writes it to
    # disk; `load_and_sync_json` replays `LOAD LIMIT/KEP/NGHI/TREN/DUOI` lines
    # back to the board after a reset so the operator never have to re-teach all
    # 6 diorama stations from scratch.
    def save_profile_json(self, path: Optional[Path] = None) -> Path:
        target = path or self.profile_path
        self.request_dump_sync()
        with self.state_lock:
            data = self.state.to_profile_dict()
        target.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        self.add_log(f"[PC] Saved profile -> {target}")
        return target

    def load_and_sync_json(self, path: Optional[Path] = None) -> bool:
        target = path or self.profile_path
        if not target.exists():
            self.add_log(f"[PC ERR] File not found: {target}")
            return False
        try:
            data = json.loads(target.read_text(encoding="utf-8"))
        except Exception as exc:
            self.add_log(f"[PC ERR] JSON parse failed: {exc}")
            return False

        try:
            goc_min = data["gocMin"]
            goc_max = data["gocMax"]
            for ch in range(4):
                self.send_line(f"LOAD LIMIT {ch} {int(goc_min[ch])} {int(goc_max[ch])}")
                time.sleep(0.03)

            saved = data.get("saved", {})
            kmo_s = 1 if saved.get("KEP_MO", True) else 0
            kdg_s = 1 if saved.get("KEP_DONG", True) else 0
            self.send_line(f"LOAD KEP {int(data['KEP_MO'])} {int(data['KEP_DONG'])} {kmo_s} {kdg_s}")
            time.sleep(0.03)

            nghi = data["NGHI"]
            nghi_s = 1 if saved.get("NGHI", True) else 0
            self.send_line(f"LOAD NGHI {int(nghi[0])} {int(nghi[1])} {int(nghi[2])} {nghi_s}")
            time.sleep(0.03)

            de_arr = data["DE"]
            tren_arr = data["TREN"]
            duoi_arr = data["DUOI"]
            tren_saved = saved.get("TREN", [True] * 6)
            duoi_saved = saved.get("DUOI", [True] * 6)

            for st in range(6):
                ts = 1 if tren_saved[st] else 0
                ds = 1 if duoi_saved[st] else 0
                self.send_line(
                    f"LOAD TREN {st} {int(de_arr[st])} {int(tren_arr[st][0])} {int(tren_arr[st][1])} {ts}"
                )
                time.sleep(0.025)
                self.send_line(
                    f"LOAD DUOI {st} {int(de_arr[st])} {int(duoi_arr[st][0])} {int(duoi_arr[st][1])} {ds}"
                )
                time.sleep(0.025)

            self.request_dump_sync()
            self.add_log(f"[PC] Loaded & synced {target} -> UNO R4")
            return True
        except Exception as exc:
            self.add_log(f"[PC ERR] Sync error: {exc}")
            return False

    def export_weaveflow_header(self, path: Optional[Path] = None) -> Path:
        target = path or self.header_path
        self.request_dump_sync()
        with self.state_lock:
            content = self.state.format_weaveflow_header()
        target.write_text(content, encoding="utf-8")
        self.add_log(f"[PC] Exported C++ header -> {target}")
        return target

    # LIVE TERMINAL HMI DASHBOARD:
    # Displays real-time armed status, raw angle + PWM pulse width (us), visual
    # position bar within [gocMin..gocMax], and a checklist of taught stations
    # S0..S5 (`T` = TREN saved, `D` = DUOI saved) so operators always know
    # what is safe to run before executing `TEST <from> <to>`.
    def render_hud(self) -> None:
        if self.in_prompt:
            return
        with self.state_lock:
            st = self.state
            armed = st.armed_mask
            step = st.step_deg
            pos = list(st.pos)
            gmin = list(st.goc_min)
            gmax = list(st.goc_max)
            inv = list(st.invert)
            kep_mo, kep_dong = st.kep_mo, st.kep_dong
            nghi = list(st.nghi)
            nghi_s = st.nghi_saved
            kmo_s = st.kep_mo_saved
            kdg_s = st.kep_dong_saved
            st_flags = [(s.tren_saved, s.duoi_saved) for s in st.stations]
            recent_logs = list(self.logs)

        if armed == 0:
            banner = f"{BG_RED}{WHITE}{BOLD}  DISARMED / E-STOP (ALL PWM OFF)  {RESET}"
        elif armed == 0x0F:
            banner = f"{BG_GREEN}{WHITE}{BOLD}  ARMED (ALL 4 CHANNELS ACTIVE)  {RESET}"
        else:
            banner = f"{BG_YELLOW}{BOLD}  PARTIAL ARMED (mask=0x{armed:X})  {RESET}"

        out: List[str] = []
        # Clear screen & move cursor home
        out.append("\x1b[2J\x1b[H")
        out.append(f"{BOLD}{CYAN}=== WeaveFlow 4-DOF Arm Teleop & Calibration HUD (UNO R4 Minima) ==={RESET}")
        out.append(f"Port: {BOLD}{self.port}{RESET} @ {self.baud} baud   |   Step: {BOLD}{step}°{RESET}   |   {banner}")
        out.append("-" * 78)
        out.append(f"{'Joint':<20} {'State':<6} {'Angle':>7} {'Pulse':>8} {'Soft Limit':>13} {'Inv':>4}  Position Bar")
        out.append("-" * 78)

        for ch in range(4):
            ch_on = bool(armed & (1 << ch))
            badge = f"{GREEN}ON {RESET}" if ch_on else f"{RED}OFF{RESET}"
            ang = pos[ch]
            mn, mx = gmin[ch], gmax[ch]
            us = angle_to_us(ang)
            bar_w = 18
            span = max(1, mx - mn)
            rel = max(0.0, min(1.0, (ang - mn) / span))
            idx = min(bar_w - 1, int(round(rel * (bar_w - 1))))
            bar = "".join("|" if i == idx else "-" for i in range(bar_w))
            inv_s = "YES" if inv[ch] else "no"
            out.append(
                f"{JOINT_LABELS[ch]:<20} {badge}    {BOLD}{ang:>4}°{RESET}  {us:>5}us   [{mn:>3}°..{mx:>3}°]  {inv_s:>3}  [{bar}]"
            )

        out.append("-" * 78)
        ok_n = f"{GREEN}OK{RESET}" if nghi_s else f"{YELLOW}--{RESET}"
        ok_o = f"{GREEN}OK{RESET}" if kmo_s else f"{YELLOW}--{RESET}"
        ok_c = f"{GREEN}OK{RESET}" if kdg_s else f"{YELLOW}--{RESET}"
        out.append(
            f"Poses: NGHI={tuple(nghi)}[{ok_n}]  KEP_MO={kep_mo}°[{ok_o}]  KEP_DONG={kep_dong}°[{ok_c}]"
        )
        st_cells = []
        for i in range(6):
            ts, ds = st_flags[i]
            t_ch = f"{GREEN}T{RESET}" if ts else f"{DIM}t{RESET}"
            d_ch = f"{GREEN}D{RESET}" if ds else f"{DIM}d{RESET}"
            st_cells.append(f"S{i}[{t_ch}{d_ch}]")
        out.append("Stations (T=TREN, D=DUOI): " + "  ".join(st_cells))
        out.append("-" * 78)
        out.append(
            f"{BOLD}Jog:{RESET} a/d=Base  w/s=Shoulder  r/f or ↑/↓=Elbow  q/e=Gripper  |  "
            f"{BOLD}Step:{RESET} 1(1°) 2(3°) 3(5°)"
        )
        out.append(
            f"{BOLD}Control:{RESET} {RED}Space/x=E-STOP{RESET}  {GREEN}g=ARM ALL{RESET}  h=HOME(NGHI)  "
            f"p=EXPORT  {CYAN}:=Cmd Prompt  m=Menu{RESET}  Ctrl+C=Quit"
        )
        out.append("-" * 78)
        out.append(f"{DIM}Recent Serial / Status Log:{RESET}")
        for entry in recent_logs:
            out.append("  " + entry[:76])

        sys.stdout.write("\n".join(out) + "\n")
        sys.stdout.flush()


def auto_select_port(preferred: Optional[str]) -> str:
    if preferred:
        return preferred
    ports = list(list_ports.comports())
    if not ports:
        print("[ERR] No serial ports found. Plug in Arduino UNO R4 Minima and pass --port.")
        sys.exit(1)

    # Prefer Arduino / Renesas / USB-CDC descriptors
    arduino_matches = [
        p for p in ports
        if any(k in (p.description or "").lower() for k in ("arduino", "uno", "renesas", "cdc", "acm", "usbmodem"))
    ]
    if len(arduino_matches) == 1:
        print(f"[AUTO] Detected port: {arduino_matches[0].device} ({arduino_matches[0].description})")
        return arduino_matches[0].device
    if len(ports) == 1:
        print(f"[AUTO] Using only available port: {ports[0].device} ({ports[0].description})")
        return ports[0].device

    print("Available serial ports:")
    for idx, p in enumerate(ports):
        print(f"  [{idx}] {p.device} — {p.description}")
    while True:
        choice = input("Select port index: ").strip()
        if choice.isdigit() and 0 <= int(choice) < len(ports):
            return ports[int(choice)].device
        print("Invalid selection.")


def run_command_prompt(ctrl: TeleopController, reader: RawKeyReader, show_menu: bool = False) -> bool:
    """Temporarily exits raw mode to accept a line command or local PC action. Returns True to quit."""
    ctrl.in_prompt = True
    reader.exit_raw()
    try:
        print("\n" + "=" * 78)
        if show_menu:
            print("Calibration & File Menu (or type any firmware command directly):")
            print("  [s] Save profile -> calibration_profile.json   (command: savejson [path])")
            print("  [l] Load & Sync  <- calibration_profile.json   (command: loadjson [path])")
            print("  [e] Export C++   -> weaveflow_angles.h         (command: exportfile [path])")
            print("  [q] Quit arm_teleop.py                         (command: quit)")
            print("  Firmware examples: ARM 1 90 | DISARM 1 | NUDGE 1 +1 | MARK MAX 1 |")
            print("                     LIMIT 1 65 130 | SET 0 90 | SAVE NGHI | SAVE KEP_MO |")
            print("                     SAVE TREN 0 | SAVE DUOI 0 | GOTO TREN 0 | TEST 0 5")
        else:
            print("Command Prompt (firmware cmd, or: savejson | loadjson | exportfile | quit; blank=cancel)")

        raw = input("weaveflow> ").strip()
        if not raw:
            return False

        low = raw.lower()
        parts = raw.split(maxsplit=1)
        head = parts[0].lower()
        arg = Path(parts[1]) if len(parts) > 1 else None

        if show_menu and low == "s":
            ctrl.save_profile_json()
            return False
        if show_menu and low == "l":
            ctrl.load_and_sync_json()
            return False
        if show_menu and low == "e":
            ctrl.export_weaveflow_header()
            return False
        if (show_menu and low == "q") or head in ("quit", "exit"):
            return True

        if head == "savejson":
            ctrl.save_profile_json(arg)
            return False
        if head == "loadjson":
            ctrl.load_and_sync_json(arg)
            return False
        if head == "exportfile":
            ctrl.export_weaveflow_header(arg)
            return False

        # Send directly to UNO R4 firmware
        ctrl.send_line(raw)
        if head == "export":
            # Give a short moment to print C++ output before returning to HUD
            time.sleep(0.35)
        return False
    except (EOFError, KeyboardInterrupt):
        return False
    finally:
        ctrl.in_prompt = False
        reader.enter_raw()
        ctrl.hud_dirty.set()


def main() -> None:
    parser = argparse.ArgumentParser(
        description="WeaveFlow 4-DOF Arm Live Keyboard Teleop & Calibration Tool (UNO R4 Minima)"
    )
    parser.add_argument("--port", "-p", help="Serial port (e.g. COM5, /dev/ttyACM0, /dev/cu.usbmodem...)")
    parser.add_argument("--baud", "-b", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument(
        "--profile",
        type=Path,
        default=Path("calibration_profile.json"),
        help="Local JSON profile path (default: calibration_profile.json)",
    )
    parser.add_argument(
        "--header",
        type=Path,
        default=Path("weaveflow_angles.h"),
        help="Exported C++ header path (default: weaveflow_angles.h)",
    )
    parser.add_argument(
        "--sync-on-connect",
        action="store_true",
        help="Automatically load --profile JSON and push it to UNO R4 after connecting",
    )
    args = parser.parse_args()

    enable_windows_ansi()
    port = auto_select_port(args.port)

    ctrl = TeleopController(port, args.baud, args.profile, args.header)
    reader = RawKeyReader()

    try:
        print(f"[INFO] Connecting to {port} @ {args.baud} baud...")
        ctrl.connect()
        if args.sync_on_connect and args.profile.exists():
            ctrl.load_and_sync_json(args.profile)

        reader.enter_raw()
        ctrl.hud_dirty.set()
        last_draw = 0.0

        while True:
            now = time.monotonic()
            if ctrl.hud_dirty.is_set() and (now - last_draw >= 0.05):
                ctrl.hud_dirty.clear()
                ctrl.render_hud()
                last_draw = now

            key = reader.read_key(timeout_s=0.04)
            if key is None:
                continue

            if key == "CTRL_C":
                break

            # Instant E-STOP (Space, x, X, or !)
            if key in (" ", "x", "X", "!"):
                ctrl.send_raw_estop()
                continue

            # Arrow Up / Down -> Elbow Reach Out / Pull In (r / f)
            if key == "UP":
                ctrl.send_line("r")
                continue
            if key == "DOWN":
                ctrl.send_line("f")
                continue

            # Command prompt / Menu
            if key in (":", "/"):
                if run_command_prompt(ctrl, reader, show_menu=False):
                    break
                continue
            if key in ("m", "M"):
                if run_command_prompt(ctrl, reader, show_menu=True):
                    break
                continue

            # Live single-key controls (strictly matched to firmware)
            low = key.lower()
            if low in ("a", "d", "w", "s", "r", "f", "q", "e", "1", "2", "3", "g", "h"):
                ctrl.send_line(low)
                continue
            if low == "p":
                ctrl.in_prompt = True
                reader.exit_raw()
                try:
                    ctrl.request_dump_sync()
                    with ctrl.state_lock:
                        block = ctrl.state.format_weaveflow_header()
                    print("\n" + block)
                    print("(Copy block above, or use 'm' -> 'e' to write weaveflow_angles.h)")
                    input("Press Enter to return to live HUD...")
                finally:
                    ctrl.in_prompt = False
                    reader.enter_raw()
                    ctrl.hud_dirty.set()
                continue

    finally:
        # FAIL-SAFE DETACH ON EXIT:
        # Restores normal terminal mode and, if any servo is still energized,
        # automatically sends raw `'!'` E-STOP so the arm never stays holding
        # torque unattended after the operator closes the script.
        reader.exit_raw()
        print("\n[INFO] Exiting arm_teleop.py...")
        with ctrl.state_lock:
            still_armed = ctrl.state.armed_mask != 0
        if still_armed:
            print("[SAFETY] Servos are still ARMED on UNO R4. Sending E-STOP (detach) on exit.")
            ctrl.send_raw_estop()
            time.sleep(0.05)
        ctrl.close()
        print("[OK] Disconnected cleanly.")


if __name__ == "__main__":
    main()
