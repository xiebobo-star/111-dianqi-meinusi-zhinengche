#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""TC264 串口灰度图接收/显示（纯标准库，无需 pyserial 也能用）

固件端：patrol_no_encoder 的 user/cpu0_main.c，长按停车键（键4）800 ms 进入
“串口灰度图模式”，调试串口（P14_0 TX）以 460800 波特率整帧发送 188x120 灰度图；
再长按一次退出并恢复 115200。

帧格式（多字节小端，与固件 cam_uart_img_send() 一致）：
    A5 5A | ver | w | h | seq_lo seq_hi | len_lo len_hi | th | payload[len] | sum_lo sum_hi
    len = w*h（行优先、从上到下、每像素 1 字节灰度）
    sum = hdr[2..9] 与 payload 全部字节的 16 位累加（mod 65536）

用法：
    python serial_gray_viewer.py --list                        # 列出串口
    python serial_gray_viewer.py --port COM5                  # 默认 460800
    python serial_gray_viewer.py --port COM5 --baud 921600 --save frames --scale 3
    python serial_gray_viewer.py --selftest                   # 无硬件自检（造帧->解码->PNG）

窗口里按 Esc 或关闭窗口退出；Ctrl+C 也可以。退出前会打印统计。
"""
import argparse
import os
import struct
import sys
import tempfile
import time
import zlib

MAGIC = b"\xA5\x5A"
HDR_LEN = 10          # 到 th 为止
TAIL = 2              # 16 位校验和


# --------------------------------------------------------------------------- PNG（8 位灰度）
def png_gray(width, height, data):
    """把 width*height 的灰度字节写成一个合法 8 位灰度 PNG（颜色类型 0）。"""
    assert len(data) == width * height
    raw = bytearray()
    for y in range(height):
        raw.append(0)                                   # 每行 filter = 0 (None)
        raw += data[y * width:(y + 1) * width]

    def chunk(tag, payload):
        body = tag + payload
        return (struct.pack(">I", len(payload)) + body +
                struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF))

    return (b"\x89PNG\r\n\x1a\n" +
            chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)) +
            chunk(b"IDAT", zlib.compress(bytes(raw), 3)) +
            chunk(b"IEND", b""))


# --------------------------------------------------------------------------- 帧解码
class Decoder:
    """流式解码：吃掉任意字节流，吐出完整且校验通过的帧。"""

    def __init__(self):
        self.buf = bytearray()
        self.bad_checksum = 0
        self.bad_header = 0
        self.dropped = 0
        self.garbage = bytearray()      # 被丢掉的非帧字节（串口里的文字），录制时落盘

    def take_garbage(self):
        out = bytes(self.garbage)
        self.garbage.clear()
        return out

    def feed(self, data):
        self.buf += data
        frames = []
        while True:
            i = self.buf.find(MAGIC)
            if i < 0:
                # 丢掉垃圾，但保留最后 1 字节，万一它正好是 0xA5
                keep = 1 if self.buf.endswith(b"\xA5") else 0
                self.dropped += len(self.buf) - keep
                self.garbage += self.buf[:len(self.buf) - keep]
                del self.buf[:len(self.buf) - keep]
                return frames
            if i:
                self.dropped += i
                self.garbage += self.buf[:i]
                del self.buf[:i]
            if len(self.buf) < HDR_LEN:
                return frames
            ver = self.buf[2]
            w = self.buf[3]
            h = self.buf[4]
            seq = self.buf[5] | (self.buf[6] << 8)
            ln = self.buf[7] | (self.buf[8] << 8)
            th = self.buf[9]
            if ver != 1 or w == 0 or h == 0 or ln != w * h or ln > 400000:
                self.bad_header += 1
                del self.buf[:2]
                continue
            need = HDR_LEN + ln + TAIL
            if len(self.buf) < need:
                return frames
            payload = bytes(self.buf[HDR_LEN:HDR_LEN + ln])
            want = self.buf[HDR_LEN + ln] | (self.buf[HDR_LEN + ln + 1] << 8)
            got = (sum(self.buf[2:HDR_LEN]) + sum(payload)) & 0xFFFF
            if got != want:
                self.bad_checksum += 1
                del self.buf[:2]
                continue
            del self.buf[:need]
            frames.append((w, h, seq, th, payload))


# --------------------------------------------------------------------------- 串口后端
def list_ports():
    try:
        from serial.tools import list_ports as lp          # pyserial 在就用它
        return [p.device for p in lp.comports()]
    except Exception:
        pass
    try:
        import winreg
        key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM")
        out, i = [], 0
        while True:
            try:
                _name, value, _t = winreg.EnumValue(key, i)
            except OSError:
                break
            out.append(str(value))
            i += 1
        return out
    except Exception:
        return []


class SerialPort:
    """优先 pyserial；没有就退回 Win32 的 CreateFile/ReadFile（纯 ctypes）。"""

    def __init__(self, port, baud):
        self.closed = False
        try:
            import serial
            self._impl = "pyserial"
            self.ser = serial.Serial(port, baud, timeout=0.02)
            self.ser.reset_input_buffer()
        except ImportError:
            self._impl = "win32"
            self._open_win32(port, baud)

    # -- Win32 后端 -------------------------------------------------------
    def _open_win32(self, port, baud):
        import ctypes
        from ctypes import wintypes

        GENERIC_READ, GENERIC_WRITE = 0x80000000, 0x40000000
        OPEN_EXISTING = 3
        PURGE_RXCLEAR, PURGE_TXCLEAR = 0x0008, 0x0004
        MAXDWORD = 0xFFFFFFFF

        class DCB(ctypes.Structure):
            _fields_ = [
                ("DCBlength", wintypes.DWORD), ("BaudRate", wintypes.DWORD),
                ("flags", wintypes.DWORD), ("wReserved", wintypes.WORD),
                ("XonLim", wintypes.WORD), ("XoffLim", wintypes.WORD),
                ("ByteSize", ctypes.c_byte), ("Parity", ctypes.c_byte),
                ("StopBits", ctypes.c_byte), ("XonChar", ctypes.c_char),
                ("XoffChar", ctypes.c_char), ("ErrorChar", ctypes.c_char),
                ("EofChar", ctypes.c_char), ("EvtChar", ctypes.c_char),
                ("wReserved1", wintypes.WORD),
            ]

        class COMMTIMEOUTS(ctypes.Structure):
            _fields_ = [("ReadIntervalTimeout", wintypes.DWORD),
                        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
                        ("ReadTotalTimeoutConstant", wintypes.DWORD),
                        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
                        ("WriteTotalTimeoutConstant", wintypes.DWORD)]

        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        k32.CreateFileW.restype = wintypes.HANDLE
        k32.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
                                    wintypes.LPVOID, wintypes.DWORD, wintypes.DWORD,
                                    wintypes.HANDLE]
        k32.SetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
        k32.GetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
        k32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(COMMTIMEOUTS)]
        k32.SetupComm.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.DWORD]
        k32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]
        k32.CloseHandle.argtypes = [wintypes.HANDLE]
        k32.ReadFile.argtypes = [wintypes.HANDLE, wintypes.LPVOID, wintypes.DWORD,
                                 ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID]
        k32.WriteFile.argtypes = [wintypes.HANDLE, wintypes.LPVOID, wintypes.DWORD,
                                  ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID]

        path = "\\\\.\\" + port
        h = k32.CreateFileW(path, GENERIC_READ | GENERIC_WRITE, 0, None,
                            OPEN_EXISTING, 0, None)
        if h is None or h == wintypes.HANDLE(-1).value:
            raise OSError("打不开 %s（串口被占用或不存在？）" % port)
        k32.SetupComm(h, 1 << 20, 1 << 20)
        k32.PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR)

        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        # 先让驱动把自己的配置读回来（标志位不用手搓），只改波特率/数据位/校验/停止位
        if not k32.GetCommState(h, ctypes.byref(dcb)):
            dcb.DCBlength = ctypes.sizeof(DCB)
            # fBinary=1 | DTR_CONTROL_ENABLE<<4 | fTXContinueOnXoff<<7 | RTS_CONTROL_ENABLE<<12
            dcb.flags = (1 << 0) | (1 << 4) | (1 << 7) | (1 << 12)
        dcb.DCBlength = ctypes.sizeof(DCB)
        dcb.BaudRate = int(baud)
        dcb.ByteSize = 8
        dcb.Parity = 0                    # NOPARITY
        dcb.StopBits = 0                  # ONESTOPBIT
        if not k32.SetCommState(h, ctypes.byref(dcb)):
            raise OSError("SetCommState 失败（波特率 %d 不支持？）" % baud)
        k32.SetCommTimeouts(h, ctypes.byref(COMMTIMEOUTS(MAXDWORD, 0, 20, 0, 0)))

        self._k32 = k32
        self._h = h
        self._buf = ctypes.create_string_buffer(65536)
        self._nread = wintypes.DWORD(0)
        self._ctypes = ctypes

    def read(self, size=65536):
        if self._impl == "pyserial":
            return self.ser.read(size)
        ok = self._k32.ReadFile(self._h, self._buf, min(size, 65536),
                                self._ctypes.byref(self._nread), None)
        if not ok:
            return b""
        return self._buf.raw[: self._nread.value]

    def write(self, data):
        """往串口写字节（--text 模式回发用）。"""
        data = bytes(data)
        if self._impl == "pyserial":
            self.ser.write(data)
            return
        n = self._ctypes.c_ulong(0)
        buf = self._ctypes.create_string_buffer(data, len(data))
        self._k32.WriteFile(self._h, buf, len(data), self._ctypes.byref(n), None)

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            if self._impl == "pyserial":
                self.ser.close()
            else:
                self._k32.CloseHandle(self._h)
        except Exception:
            pass


# --------------------------------------------------------------------------- 窗口
class Viewer:
    def __init__(self, scale, title="TC264 串口灰度图"):
        import tkinter as tk
        self.tk = tk
        self.scale = max(1, int(scale))
        self.closed = False
        self.photo = None
        self.path = os.path.join(tempfile.gettempdir(), "tc264_serial_frame.png")
        self.root = tk.Tk()
        self.root.title(title)
        self.root.configure(bg="black")
        try:
            self.root.attributes("-topmost", True)      # 免得窗口被别的东西挡住找不到
        except Exception:
            pass
        self.image_label = tk.Label(self.root, bg="black", bd=0,
                                    text="等待数据…\n长按车上停车键 0.8 秒",
                                    fg="#808080", font=("Microsoft YaHei", 12))
        self.image_label.pack()
        self.text = tk.Label(self.root, anchor="w", bg="black", fg="#d0d0d0",
                             font=("Consolas", 9))
        self.text.pack(fill="x")

        # 「拍照」：按空格 / 点这个按钮，就把屏幕上这帧（连同前几帧）存下来
        bar = tk.Frame(self.root, bg="#101010")
        bar.pack(fill="x")
        self.snap_btn = tk.Button(bar, text="拍照（空格）", command=lambda: self.snap("button"),
                                  bg="#2d2d2d", fg="#7CFFB2", activebackground="#3d3d3d",
                                  activeforeground="#ffffff", bd=0, padx=10, pady=2,
                                  font=("Microsoft YaHei", 10))
        self.snap_btn.pack(side="left", padx=6, pady=4)
        self.snap_label = tk.Label(bar, text="", anchor="w", bg="#101010", fg="#8a8a8a",
                                   font=("Microsoft YaHei", 9))
        self.snap_label.pack(side="left", fill="x", expand=True)

        self.on_snap = None                              # main() 里挂上去的回调
        for seq in ("<space>", "<s>", "<S>", "<F2>"):
            self.root.bind(seq, lambda _e: self.snap("space"))
        self.root.bind("<Escape>", lambda _e: self.close())
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.status_text = ""
        try:
            self.root.focus_force()                      # 让空格立刻能用，不用先点窗口
        except Exception:
            pass

    def snap(self, why="space"):
        """按键/点按钮 → 让 main() 把那几帧写成一次快照。异常只显示，不打断看图。"""
        if self.on_snap is None:
            self.snap_label.configure(text="这次没开拍照功能（--no-snap）", fg="#c08040")
            return
        try:
            result = self.on_snap(why)
        except Exception as exc:
            self.snap_label.configure(text="拍失败：%s" % exc, fg="#ff8080")
            return
        if not result:
            self.snap_label.configure(text="还没收到画面，先长按车上停车键进 IMG 模式", fg="#c08040")
            return
        path, n, count = result
        self.snap_label.configure(text="已存 #%d：%d 帧 → %s" % (count, n, path), fg="#7CFFB2")

    def show(self, w, h, data):
        with open(self.path, "wb") as f:
            f.write(png_gray(w, h, data))
        img = self.tk.PhotoImage(file=self.path)
        if self.scale > 1:
            try:
                img = img.zoom(self.scale)
            except Exception:
                pass
        self.photo = img
        self.image_label.configure(image=img)

    def set_status(self, s):
        if s != self.status_text:
            self.status_text = s
            self.text.configure(text=s)

    def pump(self):
        try:
            self.root.update()
        except Exception:
            self.closed = True

    def close(self):
        self.closed = True
        try:
            self.root.destroy()
        except Exception:
            pass


# --------------------------------------------------------------------------- 自检
def _make_packet(w, h, seq, th, payload):
    hdr = bytes([0xA5, 0x5A, 1, w & 0xFF, h & 0xFF,
                 seq & 0xFF, (seq >> 8) & 0xFF,
                 (w * h) & 0xFF, ((w * h) >> 8) & 0xFF, th & 0xFF])
    s = (sum(hdr[2:]) + sum(payload)) & 0xFFFF
    return hdr + bytes(payload) + struct.pack("<H", s)


def _check_png(blob, w, h, payload):
    """验 PNG：魔数、IHDR、每个 chunk 的 CRC、解压后的扫描线逐像素比对。"""
    assert blob[:8] == b"\x89PNG\r\n\x1a\n", "PNG 魔数不对"
    pos = 8
    got = {}
    while pos < len(blob):
        (ln,) = struct.unpack(">I", blob[pos:pos + 4])
        tag = blob[pos + 4:pos + 8]
        body = blob[pos + 4:pos + 8 + ln]
        (crc,) = struct.unpack(">I", blob[pos + 8 + ln:pos + 12 + ln])
        assert zlib.crc32(body) & 0xFFFFFFFF == crc, "chunk %r CRC 错" % tag
        got[tag] = blob[pos + 8:pos + 8 + ln]
        pos += 12 + ln
    assert b"IHDR" in got and b"IDAT" in got and b"IEND" in got, "PNG 缺 chunk"
    assert got[b"IHDR"][:8] == struct.pack(">II", w, h), "PNG 尺寸不对"
    assert got[b"IHDR"][8] == 8 and got[b"IHDR"][9] == 0, "PNG 不是 8 位灰度"
    raw = zlib.decompress(got[b"IDAT"])
    assert len(raw) == h * (w + 1), "PNG 扫描线长度不对"
    for y in range(h):
        assert raw[y * (w + 1)] == 0, "PNG 行过滤类型不是 0"
        row = raw[y * (w + 1) + 1:(y + 1) * (w + 1)]
        assert row == payload[y * w:(y + 1) * w], "PNG 第 %d 行像素不对" % y


def selftest():
    w, h = 188, 120
    frames = []
    for seq in range(3):
        payload = bytearray(w * h)
        for y in range(h):
            for x in range(w):
                v = (x * 255) // (w - 1) if seq == 0 else ((x + y * 2 + seq * 40) & 0xFF)
                payload[y * w + x] = v
        frames.append(bytes(payload))

    stream = bytearray(b"noise\r\nIMG MODE ON 188x120 460800 baud\r\n")
    for seq, payload in enumerate(frames):
        pkt = _make_packet(w, h, seq, 88, payload)
        cut = 137 + seq * 11
        stream += pkt[:cut]
        stream += pkt[cut:] + b"\x00\x11\x22"

    dec = Decoder()
    out = []
    for i in range(0, len(stream), 97):                    # 碎片化喂，模拟真实串口
        out += dec.feed(bytes(stream[i:i + 97]))
    assert len(out) == 3, "自检应解出 3 帧，实际 %d" % len(out)
    for seq, (gw, gh, gseq, th, payload) in enumerate(out):
        assert (gw, gh, gseq, th) == (w, h, seq, 88), "帧头不对"
        assert payload == frames[seq], "第 %d 帧像素不对" % seq
    assert dec.bad_checksum == 0 and dec.bad_header == 0, "自检不该有坏包"

    blob = png_gray(w, h, frames[1])
    _check_png(blob, w, h, frames[1])
    path = os.path.join(tempfile.gettempdir(), "tc264_selftest.png")
    with open(path, "wb") as f:
        f.write(blob)
    print("selftest PASS: 3 帧解码 + 校验和 + PNG 结构/像素全部正确")
    print("样张: %s（可直接打开看图）" % path)
    return 0


# --------------------------------------------------------------------------- 纯文本终端（测串口用）
def run_text(port, args):
    """把串口当终端：收到的字节打出来，回车一行就发一行（--send 也可以先发一段）。"""
    import threading

    stop = threading.Event()

    def stdin_loop():
        try:
            for line in sys.stdin:
                if stop.is_set():
                    break
                port.write((line.rstrip("\r\n") + "\r\n").encode("gbk", "replace"))
        except Exception:
            pass

    print("文本模式：下面就是串口收到的内容（每 2 秒应有一行 alive；输入一行回车就发给板子，Ctrl+C 退出）")
    if args.send:
        port.write((args.send + "\r\n").encode("gbk", "replace"))
        print("[已发送] %s" % args.send)
    threading.Thread(target=stdin_loop, daemon=True).start()
    try:
        while True:
            data = port.read(4096)
            if data:
                sys.stdout.write(data.decode("gbk", "replace"))
                sys.stdout.flush()
            else:
                time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        port.close()
        print("\n[文本模式结束]")
    return 0


# --------------------------------------------------------------------------- 主流程
def main():
    ap = argparse.ArgumentParser(description="TC264 串口灰度图接收/显示")
    ap.add_argument("--port", help="串口号，例如 COM5")
    ap.add_argument("--baud", type=int, default=460800, help="波特率（要和固件 CAM_UART_IMG_BAUD 一致）")
    ap.add_argument("--scale", type=int, default=2, help="窗口放大倍数，默认 2")
    ap.add_argument("--save", metavar="DIR", help="把每帧存成 PNG 到这个目录（老用法：只有图，没有统计）")
    ap.add_argument("--every", type=int, default=1, help="每 N 帧存一张（默认每帧）")
    ap.add_argument("--snap", dest="snap", action="store_true", default=True,
                    help="拍照（默认开）：窗口里按空格，把屏幕上那一帧+前几帧存下来")
    ap.add_argument("--no-snap", dest="snap", action="store_false", help="关掉拍照按键")
    ap.add_argument("--snaps-dir", metavar="DIR", default=None,
                    help="只改拍照的根目录（默认同 --data-dir）")
    ap.add_argument("--snap-before", type=int, default=3,
                    help="拍照时额外存下之前几帧（默认 3；0 = 只存按键那一刻这一帧）")
    ap.add_argument("--snap-at", type=int, metavar="N", default=None,
                    help="自检用：收到第 N 帧时自动拍一张（没键盘也能验拍照链路）")
    ap.add_argument("--rec", dest="rec", action="store_true", default=False,
                    help="全程连续录制到 recordings\\（默认关；拍照才是日常用法）")
    ap.add_argument("--no-rec", dest="rec", action="store_false", help="（默认就是关）")
    ap.add_argument("--data-dir", metavar="DIR", default=None,
                    help="数据根目录（默认 <工程>\\recordings；拍照和录像都放这里，靠目录名前缀区分）")
    ap.add_argument("--rec-dir", metavar="DIR", default=None,
                    help="只改录像的根目录（默认同 --data-dir）")
    ap.add_argument("--rec-every", type=int, default=1,
                    help="每 N 帧存一张 PNG（原始灰度仍然每帧都存）")
    ap.add_argument("--rec-no-png", action="store_true", help="只存原始灰度和统计，不存 PNG")
    ap.add_argument("--no-gui", action="store_true", help="不开窗口，只收帧/存图/打印统计")
    ap.add_argument("--auto", action="store_true", help="不指定 --port 时逐个试串口，挑第一个能打开的")
    ap.add_argument("--text", action="store_true",
                    help="纯文本模式：串口收到的字节当文字打出来（测串口/E02 例程用，不解析图像帧）")
    ap.add_argument("--send", metavar="TEXT", help="--text 模式下先发这一段（自动补回车换行）")
    ap.add_argument("--list", action="store_true", help="列出本机串口后退出")
    ap.add_argument("--selftest", action="store_true", help="无硬件自检（造帧->解码->PNG）")
    ap.add_argument("--sim", action="store_true", help="无硬件跑通全流程：假串口按帧率造合成画面并录制")
    ap.add_argument("--sim-frames", type=int, default=6, help="--sim 造多少帧（默认 6）")
    ap.add_argument("--sim-fps", type=float, default=2.0, help="--sim 的帧率（默认 2）")
    args = ap.parse_args()

    if args.selftest:
        return selftest()
    if args.list:
        ports = list_ports()
        print("可用串口:", ", ".join(ports) if ports else "(没找到)")
        return 0

    if args.save:
        os.makedirs(args.save, exist_ok=True)

    project = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    data_root = args.data_dir or os.path.join(project, "recordings")
    rec_root = args.rec_dir or data_root
    snaps_root = args.snaps_dir or data_root

    port = None
    if args.sim:
        from gray_record import SimPort
        port = SimPort(fps=args.sim_fps, total=args.sim_frames)
        args.port = "SIM"
        print("自检模式：假串口，造 %d 帧合成画面（用来验录制，不是真数据）" % args.sim_frames)
    elif not args.port and args.auto:
        cand = list_ports()
        print("自动扫描：", ", ".join(cand) if cand else "(一个都没有)")
        for name in cand:
            try:
                port = SerialPort(name, args.baud)
            except Exception as exc:
                print("  %s 打不开：%s" % (name, exc))
                continue
            args.port = name
            break
        if port is None:
            print("没有能打开的串口。插上 USB-TTL（RXD 接 P14_0、GND 共地）后再试。")
            return 2
    elif not args.port:
        cand = list_ports()
        print("本机串口：", ", ".join(cand) if cand else "(一个都没找到)")
        print("（USB-TTL 插上后，设备管理器 -> 端口(COM 和 LPT) 里那个 COMx 就是要填的）")
        try:
            args.port = input("请输入串口号，例如 COM5（直接回车退出）: ").strip()
        except (EOFError, KeyboardInterrupt):
            args.port = ""
        if not args.port:
            print("已退出。也可以一步到位： serial_gray_viewer.bat COM5 460800")
            return 2

    if port is None:
        try:
            port = SerialPort(args.port, args.baud)
        except Exception as exc:
            print("打不开 %s @ %d 波特：%s" % (args.port, args.baud, exc))
            print("  1) 串口号对不对 —— 设备管理器 -> 端口(COM 和 LPT)")
            print("  2) 是不是被串口助手 / 另一个窗口占着（先关掉）")
            print("  3) USB-TTL 插好了吗（插拔后重跑；双击 .bat 的界面里按 R 刷新）")
            return 2

    print("已打开 %s @ %d 波特（%s 后端）" % (args.port, args.baud, port._impl))
    if args.text:
        return run_text(port, args)

    t0 = time.time()
    t0_epoch = t0

    try:
        from gray_record import Recorder, Snapshotter, port_details
        pdesc = port_details(args.port)
    except Exception as exc:                            # 万一 gray_record.py 不在
        Recorder = Snapshotter = None
        pdesc = {}
        print("（录制/拍照模块不可用：%s）" % exc)

    # ---- 「拍照」：内存里只留最近几帧，按空格才写盘 ----
    snap = None
    if args.snap and Snapshotter is not None:
        try:
            snap = Snapshotter(snaps_root, args.port, args.baud, getattr(port, "_impl", ""),
                               pdesc, before=args.snap_before, t0_epoch=t0_epoch)
        except Exception as exc:
            print("（拍照功能开不起来：%s）" % exc)
            snap = None

    def do_snap(why="space", note=""):
        """窗口按键 / --snap-at 都走这里：把缓冲区写成一次快照，返回 (目录, 帧数, 第几张)。"""
        if snap is None:
            return None
        ctx = {"lost_frames": lost, "bad_checksum": dec.bad_checksum,
               "bad_header": dec.bad_header, "garbage_bytes": dec.dropped,
               "first_seq": 0 if first_seq is None else first_seq,
               "last_seq": 0 if last_seq is None else last_seq,
               "frames_received": frames}
        try:
            path, n = snap.snap(why, note=note, extras=ctx)
        except Exception as exc:
            print("[拍照] 失败：%s" % exc)
            return None
        print("[拍照] #%d 已存 %d 帧 → %s" % (snap.count, n, path))
        return path, n, snap.count

    # ---- 「录制」：全程连续写盘（默认关，要显式 --rec）----
    rec = None
    if args.rec and Recorder is not None:
        try:
            rec = Recorder(rec_root, args.port, args.baud, getattr(port, "_impl", ""),
                           port_desc=pdesc, want_png=not args.rec_no_png,
                           png_every=max(1, args.rec_every), t0_epoch=t0_epoch)
            print("录像（全程每帧）→ %s" % rec.dir)
            print("         gray.bin=原始灰度(每帧)  frames.csv=每帧统计  png/=图片  meta.json=串口信息")
        except Exception as exc:
            print("（连续录制开不起来：%s —— 这次只显示/拍照）" % exc)
            rec = None

    print("图像显示在刚弹出的「TC264 串口灰度图 - %s」窗口里（已置顶，Esc 关闭）。" % args.port)
    if snap is not None:
        print("拍照：看到想留的画面就按 【空格】（或点窗口里的「拍照」按钮）——")
        if args.snap_before > 0:
            print("      存「屏幕上那一帧 + 之前 %d 帧」= %d 帧，一次约 %d KB"
                  % (args.snap_before, args.snap_before + 1, (args.snap_before + 1) * 23))
        else:
            print("      只存按键那一刻的那一帧")
        print("      存到 %s\\拍照_<时间>_<串口>_<波特率>\\snap_01（再按一次 snap_02）" % snaps_root)
        print("      不按就不占磁盘；要全程都录才勾「连续录」/ 加 --rec（存成 录像_…）")
    if args.save:
        print("同时每帧存 PNG 到：%s" % os.path.abspath(args.save))
    print("现在长按车上停车键 0.8 秒进入串口灰度图模式。")

    dec = Decoder()
    gui = None
    if not args.no_gui:
        try:
            gui = Viewer(args.scale, "TC264 串口灰度图 - %s @%d" % (args.port, args.baud))
        except Exception as exc:                        # 没装 tk 也能用
            print("（开不了窗口：%s —— 用 --snap-at N 也能自动拍一张）" % exc)
    if gui is not None and snap is not None:
        gui.on_snap = do_snap

    frames = 0
    saved = 0
    last_seq = None
    first_seq = None
    lost = 0
    last_stat = t0
    t_last_rx = t0
    try:
        while True:
            if gui is not None and gui.closed:
                break
            chunk = port.read(65536)
            now = time.time()
            if chunk:
                t_last_rx = now
                for (w, h, seq, th, payload) in dec.feed(chunk):
                    if last_seq is not None and seq != (last_seq + 1) & 0xFFFF:
                        lost += (seq - last_seq - 1) & 0xFFFF
                    last_seq = seq
                    if first_seq is None:
                        first_seq = seq
                    frames += 1
                    if gui is not None:
                        gui.show(w, h, payload)
                    if snap is not None:
                        snap.add(frames - 1, seq, now - t0, w, h, th, payload)
                    if rec is not None:
                        rec.frame(frames - 1, seq, now - t0, w, h, th, payload)
                    if (snap is not None and args.snap_at is not None
                            and frames - 1 == args.snap_at and not snap.count):
                        note = "自检自动触发（--snap-at %d）" % args.snap_at
                        if gui is not None:
                            # 走真实的按键绑定（空格），这样自动化验的就是用户真按的那条路
                            gui.root.event_generate("<space>", when="now")
                        else:
                            do_snap("auto", note=note)
                    if args.save and frames % max(1, args.every) == 0:
                        name = os.path.join(args.save, "frame_%05d.png" % (seq & 0xFFFF))
                        with open(name, "wb") as f:
                            f.write(png_gray(w, h, payload))
                        saved += 1
            junk = dec.take_garbage()                   # 串口里的文字（IMG MODE ON ...）
            if junk:
                if rec is not None:
                    rec.text(junk)
                elif not args.no_gui:
                    pass
            if now - last_stat >= 1.0:
                dt = now - t0
                line = ("帧 %6d  %5.2f fps  %7.1f kB/s  丢 %d  坏校验 %d  阈值 %s  %s"
                        % (frames, frames / dt if dt else 0.0,
                           frames * 12 * (188 * 120) / 1024.0 / dt if dt else 0.0,
                           lost, dec.bad_checksum,
                           "-" if last_seq is None else str(th if frames else "-"),
                           "无数据 %.1fs" % (now - t_last_rx) if now - t_last_rx > 2 else "接收中"))
                if gui is not None:
                    gui.set_status(line)
                else:
                    print(line)
                last_stat = now
            if args.sim and getattr(port, "next_seq", 0) >= getattr(port, "total", 0) and not chunk:
                break                                    # 自检：造完就收工
            if gui is not None:
                gui.pump()
                if not chunk:
                    time.sleep(0.005)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            port.close()
        except Exception:
            pass
        if gui is not None:
            gui.close()
        if rec is not None:
            rec.extras.update({
                "lost_frames": lost,
                "bad_checksum": dec.bad_checksum,
                "bad_header": dec.bad_header,
                "garbage_bytes": dec.dropped,
                "first_seq": 0 if first_seq is None else first_seq,
                "last_seq": 0 if last_seq is None else last_seq,
            })
            rec.close()

    dt = max(1e-6, time.time() - t0)
    print("结束：%d 帧 / %.1f s = %.2f fps，存图 %d 张，丢帧 %d，坏校验 %d"
          % (frames, dt, frames / dt, saved, lost, dec.bad_checksum))
    if snap is not None and snap.count:
        print("拍照：这次存了 %d 张，都在 %s" % (snap.count, snap.session_dir))
        print("  看一张： python tools\\gray_analyze.py \"<上面目录里的 snap_01>\"")
        if snap.last_error:
            print("  （拍照时出过异常：%s）" % snap.last_error)
    elif snap is not None:
        print("拍照：这次没按空格，什么也没存（要自动拍一张可以用 --snap-at N）")
    if rec is not None:
        print("连续录制：%s" % rec.dir)
        if not rec.totals.get("frames"):
            print("  （一帧都没收到：目录里只有 meta.json / 空 gray.bin，是排错用的证据，可以直接删）")
        if rec.last_error:
            print("  （录制期间出过异常：%s）" % rec.last_error)
    return 0


if __name__ == "__main__":
    sys.exit(main())
