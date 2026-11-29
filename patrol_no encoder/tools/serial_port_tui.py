#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""TC264 串口灰度图 —— 串口选择 TUI（纯标准库，不需要 pyserial）

双击 tools\\serial_gray_viewer.bat 就会先看到这个界面；选完端口按 Enter，
剩下的事交给 serial_gray_viewer.py（图像接收/显示一行代码都没动）。

按键
    ↑ ↓        选串口（最后一行是「手动输入 COMx」）
    ← →        波特率 115200 / 460800 / 921600
    + -        预览放大 1~4 倍
    D          录制开关（默认关）：打开就全程连续录到 recordings\\
               默认交给「拍照」：看图窗口里按空格，只存你按的那一刻（+前 3 帧）到 snaps\\
    T          纯文本模式（不解析图像帧，只看串口打印）
    R          重新扫描串口（插拔 USB-TTL 后按一下）
    Enter      开始 / 手动输入时确认
    Esc Q      退出

端口列表会把「能张灰度图的口」排在最前面并打标签：
    ★ USB-TTL   CH340 / CH341 / CP210x / FT232 这类外接串口（灰度图走这个）
    DAP 口      Infineon DAS JDS COM，调试器自己的虚拟串口，里面不会出图
    蓝牙        Windows 蓝牙虚拟串口，也打不出图，只是能打开
    其它        主板自带 16550 之类

选中结果写进 --out 指定的文件（一行，viewer 的命令行参数）；不给 --out 时
打印到标准输出。

没有硬件 / 没有控制台时的自检开关：

    python serial_port_tui.py --fake "COM5:USB-SERIAL CH340" --script "down,enter"
    python serial_port_tui.py --list                     # 只列串口和标签

--script 会把画面当纯文本打到 stdout（自检用）。想验证 .bat 那条链路又不按键盘，
用环境变量 TC264_TUI_KEYS="down,enter"：界面照常画在控制台上，按键从变量来。
"""
import argparse
import json
import os
import re
import shutil
import sys
import unicodedata

APP = "tc264_gray_viewer"
BAUDS = [115200, 460800, 921600]
BAUD_NOTE = {115200: "约 2 s/帧", 460800: "约 0.49 s/帧", 921600: "约 0.25 s/帧"}

# ANSI（只在真控制台上用）
RST, BOLD, DIM = "\x1b[0m", "\x1b[1m", "\x1b[2m"
REV, CYAN, GREEN, YELLOW, RED = "\x1b[7m", "\x1b[36m", "\x1b[32m", "\x1b[33m", "\x1b[31m"


# --------------------------------------------------------------------------- 宽度
def cw(ch):
    """单元格宽度。ambiguous(如 ↑ → ★) 一律按 2 算：宁可算宽（行短一点），
    不要算窄——算窄了控制台会自动折行，整个界面就散了。"""
    if ch == "\t":
        return 4
    if unicodedata.combining(ch):
        return 0
    return 2 if unicodedata.east_asian_width(ch) in ("W", "F", "A") else 1


def dwidth(s):
    return sum(cw(c) for c in s)


def fit(s, n):
    """按显示宽度截断/补空格到 n 个单元格。"""
    if n <= 0:
        return ""
    out, used = [], 0
    for ch in s:
        w = cw(ch)
        if used + w > n:
            break
        out.append(ch)
        used += w
    return "".join(out) + " " * (n - used)


def clip(s, n):
    return fit(s, n).rstrip()


# --------------------------------------------------------------------------- 端口枚举
class PortInfo(object):
    __slots__ = ("device", "desc", "hwid", "num")

    def __init__(self, device, desc="", hwid=""):
        self.device = (device or "").strip()
        self.desc = (desc or "").strip()
        self.hwid = (hwid or "").strip()
        m = re.search(r"(\d+)", self.device)
        self.num = int(m.group(1)) if m else 999

    def __repr__(self):
        return "PortInfo(%r, %r, %r)" % (self.device, self.desc, self.hwid)


def classify(p):
    """返回 (标签, 排序优先级, 颜色)。优先级越小越靠前。"""
    d = (p.desc or "").lower()
    h = (p.hwid or "").upper()
    if "infineon das" in d or "058B" in h:          # 调试器（DAP）的虚拟串口
        return "DAP 口", 1, YELLOW
    for k in ("ch340", "ch341", "ch343", "cp210", "ft232", "ftdi", "usb-serial",
              "usb serial", "usb serial ch", "silicon labs", "prolific", "pl2303",
              "usb 串行", "usb串行"):
        if k in d:
            return "★ USB-TTL", 0, GREEN
    for v in ("1A86", "10C4", "0403", "067B"):       # 常见 USB-TTL 芯片 VID
        if v in h:
            return "★ USB-TTL", 0, GREEN
    if "bthenum" in h or "蓝牙" in d or "bluetooth" in d.lower():
        return "蓝牙", 2, DIM
    if "rfcomm" in h.lower():
        return "蓝牙", 2, DIM
    return "其它", 3, DIM


def _from_pyserial():
    try:
        from serial.tools import list_ports as lp
    except Exception:
        return None                                   # 没装 pyserial，交给下一种办法
    try:
        return [PortInfo(p.device, getattr(p, "description", ""),
                         getattr(p, "hwid", "")) for p in lp.comports()]
    except Exception:
        return None


def _from_setupapi():
    """不装 pyserial 也能拿到「描述 + 硬件 ID」：SetupAPI 枚举 Ports 类设备。"""
    if os.name != "nt":
        return None
    try:
        import ctypes
        import uuid
        from ctypes import wintypes

        class GUID(ctypes.Structure):
            _fields_ = [("Data1", wintypes.DWORD), ("Data2", wintypes.WORD),
                        ("Data3", wintypes.WORD), ("Data4", ctypes.c_ubyte * 8)]

        class SP_DEVINFO_DATA(ctypes.Structure):
            _fields_ = [("cbSize", wintypes.DWORD), ("ClassGuid", GUID),
                        ("DevInst", wintypes.DWORD), ("Reserved", ctypes.c_size_t)]

        setupapi = ctypes.WinDLL("setupapi", use_last_error=True)
        advapi = ctypes.WinDLL("advapi32", use_last_error=True)

        setupapi.SetupDiGetClassDevsW.restype = wintypes.HANDLE
        setupapi.SetupDiGetClassDevsW.argtypes = [ctypes.c_void_p, wintypes.LPCWSTR,
                                                 wintypes.HWND, wintypes.DWORD]
        setupapi.SetupDiEnumDeviceInfo.argtypes = [wintypes.HANDLE, wintypes.DWORD,
                                                   ctypes.POINTER(SP_DEVINFO_DATA)]
        setupapi.SetupDiGetDeviceRegistryPropertyW.argtypes = [
            wintypes.HANDLE, ctypes.POINTER(SP_DEVINFO_DATA), wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD)]
        setupapi.SetupDiOpenDevRegKey.restype = wintypes.HKEY
        setupapi.SetupDiOpenDevRegKey.argtypes = [
            wintypes.HANDLE, ctypes.POINTER(SP_DEVINFO_DATA), wintypes.DWORD,
            wintypes.DWORD, wintypes.DWORD, wintypes.DWORD]
        setupapi.SetupDiDestroyDeviceInfoList.argtypes = [wintypes.HANDLE]
        advapi.RegQueryValueExW.argtypes = [wintypes.HKEY, wintypes.LPCWSTR,
                                            wintypes.LPDWORD, wintypes.LPDWORD,
                                            ctypes.c_void_p, ctypes.POINTER(wintypes.DWORD)]
        advapi.RegCloseKey.argtypes = [wintypes.HKEY]

        u = uuid.UUID("{4D36E978-E325-11CE-BFC1-08002BE10318}")      # GUID_DEVCLASS_PORTS
        g = GUID()
        g.Data1, g.Data2, g.Data3 = u.time_low, u.time_mid, u.time_hi_version
        for i, b in enumerate(u.bytes[8:]):
            g.Data4[i] = b

        hdev = setupapi.SetupDiGetClassDevsW(ctypes.byref(g), None, None, 0x02)
        if not hdev or hdev == wintypes.HANDLE(-1).value:
            return None
        out = []
        data = SP_DEVINFO_DATA()
        data.cbSize = ctypes.sizeof(SP_DEVINFO_DATA)
        buf = ctypes.create_unicode_buffer(512)
        i = 0
        try:
            while setupapi.SetupDiEnumDeviceInfo(hdev, i, ctypes.byref(data)):
                i += 1
                hkey = setupapi.SetupDiOpenDevRegKey(hdev, ctypes.byref(data),
                                                    1, 0, 1, 0x20019)
                port = ""
                if hkey and hkey != wintypes.HKEY(-1).value:
                    nb = wintypes.DWORD(512)
                    if advapi.RegQueryValueExW(hkey, "PortName", None, None,
                                               ctypes.cast(buf, ctypes.c_void_p),
                                               ctypes.byref(nb)) == 0:
                        port = buf.value
                    advapi.RegCloseKey(hkey)
                if not port:
                    continue

                def prop(which):
                    rt, need = wintypes.DWORD(), wintypes.DWORD()
                    b = ctypes.create_unicode_buffer(512)
                    ok = setupapi.SetupDiGetDeviceRegistryPropertyW(
                        hdev, ctypes.byref(data), which, ctypes.byref(rt),
                        ctypes.cast(b, ctypes.c_void_p), ctypes.sizeof(b),
                        ctypes.byref(need))
                    return b.value if ok else ""

                out.append(PortInfo(port, prop(0x0C) or prop(0x00), prop(0x01)))
        finally:
            setupapi.SetupDiDestroyDeviceInfoList(hdev)
        return out
    except Exception:
        return None


def _from_registry():
    """最后的退路：只有串口号，没有任何描述。"""
    try:
        import winreg
        key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM")
        out, i = [], 0
        while True:
            try:
                _n, val, _t = winreg.EnumValue(key, i)
            except OSError:
                break
            out.append(PortInfo(str(val)))
            i += 1
        return out
    except Exception:
        return []


def list_ports():
    ports = _from_pyserial()
    if ports is None:
        ports = _from_setupapi()
    if ports is None:
        ports = _from_registry()
    return sorted(ports, key=lambda p: (classify(p)[1], p.num))


# --------------------------------------------------------------------------- 配置记忆
def cfg_path():
    base = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
    return os.path.join(base, APP + ".json")


def load_cfg():
    try:
        with open(cfg_path(), "r", encoding="utf-8") as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except Exception:
        return {}


def save_cfg(cfg):
    try:
        with open(cfg_path(), "w", encoding="utf-8") as f:
            json.dump(cfg, f, ensure_ascii=False, indent=2)
    except Exception:
        pass


# --------------------------------------------------------------------------- 状态
def normalize_port(txt):
    t = (txt or "").strip().upper().replace(" ", "")
    if re.fullmatch(r"\d+", t):
        t = "COM" + t
    if re.fullmatch(r"COM\d+", t):
        return t
    return ""


class State(object):
    def __init__(self, ports, cfg, width=80, height=25):
        self.ports = ports
        self.width = width
        self.height = height
        self.baud = cfg.get("baud") if cfg.get("baud") in BAUDS else 460800
        self.scale = min(4, max(1, int(cfg.get("scale") or 2)))
        self.rec = bool(cfg.get("rec", False))         # 连续录制：默认关（日常按空格拍照）
        self.text_mode = bool(cfg.get("text_mode"))
        self.manual = cfg.get("manual") or ""
        self.editing = False
        self.done = False
        self.result = None
        self.message = ""
        self.error = False
        self.idx = 0
        last = (cfg.get("port") or "").upper()
        for i, p in enumerate(ports):
            if p.device.upper() == last:
                self.idx = i
                break

    @property
    def n_rows(self):
        return len(self.ports) + 1                     # 最后一行 = 手动输入

    def device_at(self, i):
        return self.ports[i].device if i < len(self.ports) else ""

    def selected_device(self):
        if self.idx < len(self.ports):
            return self.ports[self.idx].device
        return self.manual

    def finish(self, device):
        self.result = device
        self.done = True

    def viewer_args(self):
        a = ["--port", self.result or "COM1",
             "--baud", str(self.baud), "--scale", str(self.scale)]
        if self.rec:
            a.append("--rec")
        if self.text_mode:
            a.append("--text")
        return " ".join(a)


# --------------------------------------------------------------------------- 键盘
class ConsoleKeys(object):
    def __init__(self):
        import msvcrt
        self.msvcrt = msvcrt
        self._arrow = {"H": "up", "P": "down", "K": "left", "M": "right",
                       "I": "pgup", "Q": "pgdn", "G": "home", "O": "end"}

    def get(self):
        try:
            ch = self.msvcrt.getwch()
        except KeyboardInterrupt:
            return "esc"
        if ch in ("\x00", "\xe0"):
            try:
                return self._arrow.get(self.msvcrt.getwch(), "unknown")
            except Exception:
                return "unknown"
        if ch in ("\r", "\n"):
            return "enter"
        if ch == "\x1b":
            return "esc"
        if ch == "\x03":
            return "esc"
        if ch == "\t":
            return "tab"
        if ch == " ":
            return "space"
        if ch in ("\x08", "\x7f"):
            return "backspace"
        return ch.lower()


class ScriptKeys(object):
    """--script "down,down,enter"：把按键当数据喂进来，方便无控制台自检。"""

    def __init__(self, script):
        self.keys = []
        for tok in (script or "").split(","):
            tok = tok.strip()
            if not tok:
                continue
            low = tok.lower()
            if low in ("up", "down", "left", "right", "enter", "esc", "tab", "space",
                       "backspace", "plus", "minus", "pgup", "pgdn", "home", "end"):
                self.keys.append(low)
            elif low in ("+", "-"):
                self.keys.append("plus" if low == "+" else "minus")
            elif len(tok) == 1:
                self.keys.append(low)
            else:
                for ch in tok:
                    self.keys.append(ch.lower())
        self.i = 0

    def get(self):
        if self.i >= len(self.keys):
            return None
        self.i += 1
        return self.keys[self.i - 1]


# --------------------------------------------------------------------------- 屏幕
class Screen(object):
    """直接写 CONOUT$ 的 WriteConsoleW：中文不会像 GBK 那样乱码，
    也不用改控制台代码页（免得退出后 .bat 里的中文跟着花掉）。
    没有真控制台（重定向 / 测试）时退化成一次性纯文本输出。"""

    def __init__(self):
        self.h = None
        self.live = False
        self.width, self.height = 80, 25
        if os.name == "nt":
            try:
                import ctypes
                from ctypes import wintypes

                class COORD(ctypes.Structure):
                    _fields_ = [("X", ctypes.c_short), ("Y", ctypes.c_short)]

                class SMALL_RECT(ctypes.Structure):
                    _fields_ = [("Left", ctypes.c_short), ("Top", ctypes.c_short),
                                ("Right", ctypes.c_short), ("Bottom", ctypes.c_short)]

                class CSBI(ctypes.Structure):
                    _fields_ = [("dwSize", COORD), ("dwCursorPosition", COORD),
                                ("wAttributes", wintypes.WORD), ("srWindow", SMALL_RECT),
                                ("dwMaximumWindowSize", COORD)]

                k32 = ctypes.WinDLL("kernel32", use_last_error=True)
                k32.CreateFileW.restype = wintypes.HANDLE
                k32.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD,
                                            wintypes.DWORD, wintypes.LPVOID,
                                            wintypes.DWORD, wintypes.DWORD,
                                            wintypes.HANDLE]
                k32.GetConsoleMode.argtypes = [wintypes.HANDLE, ctypes.POINTER(wintypes.DWORD)]
                k32.SetConsoleMode.argtypes = [wintypes.HANDLE, wintypes.DWORD]
                k32.GetConsoleScreenBufferInfo.argtypes = [wintypes.HANDLE,
                                                           ctypes.POINTER(CSBI)]
                k32.WriteConsoleW.restype = wintypes.BOOL
                k32.WriteConsoleW.argtypes = [wintypes.HANDLE, wintypes.LPCWSTR,
                                              wintypes.DWORD,
                                              ctypes.POINTER(wintypes.DWORD),
                                              wintypes.LPVOID]

                h = k32.CreateFileW("CONOUT$", 0x80000000 | 0x40000000, 3, None, 3, 0, None)
                if h and h != wintypes.HANDLE(-1).value:
                    mode = wintypes.DWORD(0)
                    if k32.GetConsoleMode(h, ctypes.byref(mode)):
                        # ENABLE_VIRTUAL_TERMINAL_PROCESSING：让 ANSI 转义生效
                        k32.SetConsoleMode(h, mode.value | 0x0004)
                        self.h = h
                        self._k32 = k32
                        self._CSBI = CSBI
                        self._WORD = wintypes.DWORD
                        self.live = True
            except Exception:
                self.h = None
        self.measure()
        if not self.live:
            ts = shutil.get_terminal_size((80, 25))
            self.width, self.height = ts.columns, ts.lines

    def measure(self):
        if not self.live:
            return
        try:
            import ctypes
            csbi = self._CSBI()
            if self._k32.GetConsoleScreenBufferInfo(self.h, ctypes.byref(csbi)):
                self.width = max(40, csbi.srWindow.Right - csbi.srWindow.Left + 1)
                self.height = max(12, csbi.srWindow.Bottom - csbi.srWindow.Top + 1)
        except Exception:
            pass

    def write(self, text):
        if not text:
            return
        if not self.live:
            sys.stdout.write(text)
            sys.stdout.flush()
            return
        n = len(text.encode("utf-16-le")) // 2
        written = self._WORD(0)
        self._k32.WriteConsoleW(self.h, text, n, self._byref(written), None)

    def _byref(self, v):
        import ctypes
        return ctypes.byref(v)

    def enter(self):
        if self.live:
            self.write("\x1b[?1049h\x1b[?25l\x1b[H\x1b[2J")

    def leave(self):
        if self.live:
            self.write(RST + "\x1b[?25h\x1b[?1049l")

    def show(self, lines):
        if not self.live:
            return
        out = ["\x1b[H"]
        for ln in lines:
            out.append(ln)
            out.append("\x1b[K\r\n")     # 逐行擦到行尾：否则上一条更长的提示会留半截鬼影
        out.append("\x1b[J")
        self.write("".join(out))


# --------------------------------------------------------------------------- 画面
def port_rows(st):
    """返回要显示的端口行（太多时围绕光标开窗）。"""
    n = len(st.ports)
    room = max(3, st.height - 16)   # 固定 16 行（标题/图例/手动行/设置/提示），剩下全给端口
    if n <= room:
        return list(range(n)), n
    start = 0
    if st.idx >= room:
        start = min(st.idx - room + 1, n - room)
    return list(range(start, start + room)), n


def build_lines(st):
    w = st.width
    lines = []

    def add(s="", style=""):
        if style:
            s = style + s + RST
        lines.append(s)

    add(clip("  TC264 串口灰度图 - 选择串口", w), CYAN + BOLD)
    add("  " + "-" * max(10, min(w - 4, 84)), DIM)      # 宽窗口下别拉一条长横线，看着散
    add(clip("  ↑↓ 选串口    ←→ 波特率    +- 放大    D 录像    T 文本    R 刷新", w), DIM)
    add(clip("  Enter 开始    Esc 退出", w), DIM)
    add()

    tag_chip = "★ USB-TTL" if any(classify(p)[0] == "★ USB-TTL" for p in st.ports) else None
    head = "  串口（%d 个）" % len(st.ports)
    if not st.ports:
        add(clip(head + "  —— 一个都没找到，插上 USB-TTL 后按 R 刷新", w), BOLD)
    else:
        add(clip(head + ("    ★ = 外接 USB-TTL，灰度图走这个" if tag_chip else ""), w), BOLD)

    desc_w = max(12, min(38, w - 26))
    rows, total = port_rows(st)
    for i in rows:
        p = st.ports[i]
        tag, _pri, color = classify(p)
        mark = ">>" if i == st.idx else "  "
        prefix = "  %s %s  %s  " % (mark, fit(p.device, 6), fit(p.desc or "(无描述)", desc_w))
        if i == st.idx:
            lines.append(REV + prefix + tag + RST)
        else:
            lines.append(prefix + color + tag + RST)
    if len(rows) < len(st.ports):
        add(clip("      … 还有 %d 个（↑↓ 翻）" % (len(st.ports) - len(rows)), w), DIM)

    i_manual = len(st.ports)
    if st.editing:
        txt = (st.manual or "") + "▌"
        prefix = "  %s %s  %s  " % (">>", fit("输入", 6), fit(txt, desc_w))
        lines.append(REV + prefix + "回车开始 / Esc 取消" + RST)
    else:
        mark = ">>" if st.idx == i_manual else "  "
        prefix = "  %s %s  %s  " % (mark, fit("手动", 6),
                                    fit(st.manual or "手动输入 COMx …", desc_w))
        if st.idx == i_manual:
            lines.append(REV + prefix + "Enter 输入" + RST)
        else:
            lines.append(prefix + DIM + "Enter 输入" + RST)
    add()

    add("  波特率   < %d >  %s      放大   < %dx >" %
        (st.baud, BAUD_NOTE.get(st.baud, ""), st.scale))
    add(clip("  录像     [%s] 全程每帧都存 -> recordings\\录像_…（默认关）" %
             ("x" if st.rec else " "), w))
    add(clip("  拍照     一直开：看图窗口里按空格 -> recordings\\拍照_…（不按就不占磁盘）", w))
    add(clip("  纯文本   [%s] 不看图，只把串口打印到屏幕" %
             ("x" if st.text_mode else " "), w))
    add()
    add(clip("  接线：USB-TTL 的 RXD 接车上 P14_0，GND 共地；进图：长按车上停车键 0.8 秒", w), DIM)

    if st.message:
        add(clip("  " + st.message, w), RED if st.error else DIM)
    else:
        p = st.ports[st.idx] if st.idx < len(st.ports) else None
        if p is not None:
            tag = classify(p)[0]
            if tag == "DAP 口":
                tip = "提示：%s 是 DAP 调试器自己的虚拟串口，里面不会出灰度图" % p.device
            elif tag == "蓝牙":
                tip = "提示：%s 是蓝牙虚拟串口，看着能打开但不会有数据" % p.device
            else:
                tip = "提示：选好后按 Enter，回车就是开始接收"
        else:
            tip = "提示：直接打 COM5 或只打数字 5，回车开始"
        add(clip("  " + tip, w), DIM)
    return lines


def plain_frame(st):
    """无控制台时输出的纯文本画面（去掉 ANSI），用于自检/截图。"""
    txt = "\n".join(build_lines(st))
    return re.sub(r"\x1b\[[0-9;?]*[a-zA-Z]", "", txt)


# --------------------------------------------------------------------------- 交互
def refresh(st):
    keep = st.selected_device()
    st.ports = list_ports()
    st.idx = 0
    for i, p in enumerate(st.ports):
        if p.device.upper() == (keep or "").upper():
            st.idx = i
            break
    st.message = "已重新扫描：%d 个串口" % len(st.ports) if st.ports else "没扫到串口"
    st.error = not st.ports


def handle(st, key):
    if key is None:
        if not st.message:                          # 别盖掉真正的提示/报错
            st.message, st.error = "按键脚本用完了", True
        st.done = True
        return
    if st.editing:
        if key == "enter":
            dev = normalize_port(st.manual)
            if not dev:
                st.message, st.error = "串口号要写成 COM5 这样（也可以只打数字 5）", True
                return
            st.manual = dev
            st.editing = False
            st.finish(dev)
        elif key == "esc":
            st.editing = False
            st.message, st.error = "已取消手动输入", False
        elif key == "backspace":
            st.manual = st.manual[:-1]
        elif key == "space":
            st.manual += " "
        elif len(key) == 1 and key.isprintable():
            st.manual = (st.manual + key.upper())[:12]
        return

    if key in ("esc", "q"):
        st.done = True
    elif key in ("up", "pgup"):
        st.idx = (st.idx - 1) % st.n_rows
        st.message = ""
    elif key in ("down", "pgdn", "tab"):
        st.idx = (st.idx + 1) % st.n_rows
        st.message = ""
    elif key == "left":
        st.baud = BAUDS[(BAUDS.index(st.baud) - 1) % len(BAUDS)]
        st.message = ""
    elif key == "right":
        st.baud = BAUDS[(BAUDS.index(st.baud) + 1) % len(BAUDS)]
        st.message = ""
    elif key in ("plus", "+"):
        st.scale = min(4, st.scale + 1)
    elif key in ("minus", "-"):
        st.scale = max(1, st.scale - 1)
    elif key == "d":
        st.rec = not st.rec
        st.message = ("录像：开（每帧都存 -> recordings\\录像_…）" if st.rec
                      else "录像：关（看图时按空格拍照 -> recordings\\拍照_…）")
        st.error = False
    elif key == "t":
        st.text_mode = not st.text_mode
        st.message = "纯文本模式：%s" % ("开" if st.text_mode else "关")
        st.error = False
    elif key == "r":
        refresh(st)
    elif key == "enter":
        if st.idx >= len(st.ports):
            st.editing = True
            st.manual = st.manual if normalize_port(st.manual) else ""
            st.message = ""
        else:
            st.finish(st.ports[st.idx].device)


def run(args):
    fake = None
    if args.fake is not None:
        fake = []
        for item in args.fake.split(","):
            item = item.strip()
            if not item:
                continue
            dev, _sep, desc = item.partition(":")
            fake.append(PortInfo(dev, desc))
        fake = sorted(fake, key=lambda p: (classify(p)[1], p.num))
    ports = fake if fake is not None else list_ports()

    script = args.script
    if script is None:                                # 自检钩子：让 .bat 也能无键盘跑一遍
        script = os.environ.get("TC264_TUI_KEYS") or None

    cfg = load_cfg()
    scr = Screen()
    if args.script is not None:                       # 自检：画到 stdout，别抢真控制台
        scr.live = False
    if args.width:
        scr.width = max(40, args.width)
    if args.height:
        scr.height = max(14, args.height)
    st = State(ports, cfg, scr.width, scr.height)
    keys = ScriptKeys(script) if script is not None else ConsoleKeys()

    scr.enter()
    try:
        while not st.done:
            st.width, st.height = scr.width, scr.height
            if scr.live:
                scr.measure()
                st.width, st.height = scr.width, scr.height
                scr.show(build_lines(st))
            handle(st, keys.get())
    except KeyboardInterrupt:
        st.done = True
    finally:
        scr.leave()

    if args.script is not None or (script is not None and not scr.live):
        print("=====FRAME=====")                          # 自检：把最后一帧也打出来
        print(plain_frame(st))
        print("=====RESULT=====")

    if st.result:
        cfg.update({"port": st.result, "baud": st.baud, "scale": st.scale,
                    "rec": st.rec, "text_mode": st.text_mode,
                    "manual": st.manual if st.idx >= len(st.ports) else cfg.get("manual", "")})
        save_cfg(cfg)
        line = st.viewer_args()
        if args.out:
            try:
                with open(args.out, "w", encoding="utf-8", newline="") as f:
                    f.write(line + "\r\n")
            except Exception as exc:
                print("写不进 %s：%s" % (args.out, exc), file=sys.stderr)
                return 2
        print(line)
        return 0

    print("（已取消，没选串口）", file=sys.stderr)
    return 1


def main():
    ap = argparse.ArgumentParser(description="TC264 串口灰度图 - 串口选择界面")
    ap.add_argument("--out", metavar="FILE", help="把选中的 viewer 参数写进这个文件（.bat 用它）")
    ap.add_argument("--fake", metavar="LIST",
                    help="自检用：伪造串口列表，如 \"COM5:USB-SERIAL CH340,COM10:Infineon DAS JDS COM\"")
    ap.add_argument("--script", metavar="KEYS",
                    help="自检用：脚本化按键，如 \"down,down,enter\" / \"right,s,t,enter\"")
    ap.add_argument("--list", action="store_true", help="只列串口和标签后退出")
    ap.add_argument("--width", type=int, default=0, help="自检用：强制画面宽度")
    ap.add_argument("--height", type=int, default=0, help="自检用：强制画面高度")
    args = ap.parse_args()

    if args.list:
        ports = list_ports()
        if not ports:
            print("(没找到串口)")
            return 1
        for p in ports:
            print("%-7s %-28s %s" % (p.device, p.desc or "(无描述)", classify(p)[0]))
        return 0
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
