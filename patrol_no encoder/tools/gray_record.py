#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""录制模块：把画面数据落盘，供事后分析。两种模式，用的是同一套磁盘格式：

都放在 <工程>\\recordings\\ 下，靠目录名前缀区分：

    拍照（默认）  Snapshotter —— 内存里只留最近 N+1 帧，窗口里按一下键才写盘，
                  存「屏幕上那一帧 + 之前 N 帧」到
                  recordings\\拍照_<时间>_<串口>_<波特率>\\snap_01\\（再按一次 = snap_02）
    录像（要开）  Recorder —— 每帧都写到
                  recordings\\录像_<时间>_<串口>_<波特率>\\

两种目录里的文件结构完全一样（meta.json / gray.bin / frames.csv / png/ / serial.log / README.txt），
所以 gray_analyze.py 对两者一视同仁。

一个会话目录里：

    meta.json      串口信息（口号/波特率/后端/描述/硬件ID）+ 帧格式 + 开始结束时间 + 汇总统计
    gray.bin       全部帧的**原始灰度**按顺序拼接（每帧 w*h 字节，行优先，无压缩、无二值化）
    frames.csv     每帧一行索引与统计（seq/时间/阈值/均值/分位/暗像素比例/PNG 名/在 gray.bin 的偏移）
    png/00000.png  每帧 8 位灰度 PNG（可选，--rec-every N 抽帧）
    serial.log     串口里"不是图像"的字节（IMG MODE ON 这类文字）+ 关键事件，带时间戳
    README.txt     这份格式说明的副本

为什么要 raw + csv：PNG 是给人看的，分析时从 PNG 反解既慢又容易踩色彩空间/位深的坑；
gray.bin + frames.csv 能直接 mmap 出来切片、算阈值/直方图/投影，不用碰图片解码。

写盘全在后台线程里做（队列 + 独立 writer），主循环只负责解帧和显示，
所以磁盘慢/杀毒扫描不会把帧卡掉；队列满了宁可丢录制也不丢接收。
"""
import collections
import datetime
import json
import os
import platform
import queue
import sys
import threading
import time
import zlib

REC_VERSION = 1

CSV_HEADER = ("i,seq,t_s,epoch_ms,w,h,th,mean,min,max,p10,p50,p90,dark_ratio,"
              "png,raw_off,raw_len,crc32\n")

README = """TC264 串口灰度图 —— 数据目录说明
=====================================
这是「看图工具」存下来的一批画面，不依赖原脚本就能分析。

目录长相（都在 <工程>\\recordings\\ 下，看前缀就知道是哪种）
------------------------------------------------------------
recordings\\拍照_<时间>_<串口>_<波特率>\\     ← 拍照：一次看图会话里按的所有张
        snap_01\\  snap_02\\  …              每按一次空格 = 一个 snap_0N 子目录
recordings\\录像_<时间>_<串口>_<波特率>\\     ← 录像：开了「连续录」时，一次运行的每帧
本目录里的文件（两种模式格式完全一样）
------------------------------------

文件
----
meta.json      会话信息：串口号/波特率/串口后端/串口描述/硬件ID/帧格式/起止时间/汇总统计
gray.bin       全部帧的原始灰度，按帧顺序拼接。第 i 帧 = gray.bin[raw_off : raw_off+raw_len]
               每像素 1 字节（0=黑，255=白），行优先、从上到下：
               第 0 行是画面最远处，最后一行是车头前。**没有二值化、没有缩放**。
frames.csv     每帧一行：
               i         帧序号（从 0 开始，录制顺序）
               seq       固件里的帧号（16 位循环，用来查丢帧）
               t_s       相对会话开始的秒数
               epoch_ms  绝对时间（毫秒，Unix 时间）
               w,h       帧尺寸
               th        固件本帧用的大津阈值（仅供参考，raw 是二值化之前的灰度）
               mean/min/max/p10/p50/p90   本帧灰度的统计
               dark_ratio  灰度 < th 的像素比例（近似"黑色占比"）
               png       对应的 PNG 相对路径（抽帧录制时可能为空）
               raw_off/raw_len  gray.bin 里的字节偏移与长度
               crc32     raw 的 CRC32，用来校验文件有没有坏
png/           8 位灰度 PNG（给人看/贴图用）
serial.log     串口里的非图像字节（例如 "IMG MODE ON 188x120 460800 baud"）与关键事件

怎么用
------
    python tools\\gray_analyze.py <本目录>                 查看摘要与逐帧统计
    python tools\\gray_analyze.py <本目录> --sheet 总览.png   生成缩略图总览
    python tools\\gray_analyze.py <本目录> --frame 42 --png 第42帧.png --scale 4

自己写脚本也很简单（不用装任何东西）：

    import json, csv, numpy as np
    meta = json.load(open("meta.json", encoding="utf-8"))
    raw = open("gray.bin", "rb").read()
    w, h = meta["frame"]["width"], meta["frame"]["height"]
    for row in csv.DictReader(open("frames.csv", encoding="utf-8")):
        off, ln = int(row["raw_off"]), int(row["raw_len"])
        img = np.frombuffer(raw[off:off + ln], dtype=np.uint8).reshape(h, w)

注意
----
- 录制只跟"这一帧发过来什么"有关，跟车怎么跑无关；进过一次 IMG 模式才可能有帧。
- 帧号 seq 不连续 = 串口丢帧（frames.csv 里能看出来，meta.json 的 lost_frames 是总数）。
- 同一秒内多次运行会各自建目录（名字带秒级时间戳 + 串口 + 波特率）。
"""


def _stats(payload, th):
    """一帧灰度的统计量：直方图法，O(像素+256)。"""
    hist = [0] * 256
    n = len(payload)
    for b in payload:
        hist[b] += 1
    if n == 0:
        return dict(mean=0.0, min=0, max=0, p10=0, p50=0, p90=0, dark_ratio=0.0)
    mn = next(v for v in range(256) if hist[v])
    mx = next(v for v in range(255, -1, -1) if hist[v])
    mean = sum(v * c for v, c in enumerate(hist)) / float(n)

    def pct(q):
        want = n * q
        acc = 0
        for v in range(256):
            acc += hist[v]
            if acc >= want:
                return v
        return 255

    dark = sum(hist[:max(0, min(256, int(th)))]) / float(n)
    return dict(mean=round(mean, 2), min=mn, max=mx, p10=pct(0.10), p50=pct(0.50),
                p90=pct(0.90), dark_ratio=round(dark, 4))


def png_gray(width, height, data):
    """8 位灰度 PNG（颜色类型 0），和 serial_gray_viewer.png_gray 一致。"""
    assert len(data) == width * height
    raw = bytearray()
    for y in range(height):
        raw.append(0)
        raw += data[y * width:(y + 1) * width]

    def chunk(tag, payload):
        body = tag + payload
        return (len(payload).to_bytes(4, "big") + body +
                (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "big"))

    return (b"\x89PNG\r\n\x1a\n" +
            chunk(b"IHDR", width.to_bytes(4, "big") + height.to_bytes(4, "big") +
                  bytes([8, 0, 0, 0, 0])) +
            chunk(b"IDAT", zlib.compress(bytes(raw), 3)) +
            chunk(b"IEND", b""))


def port_details(device):
    """尽量拿到串口的人类可读信息（描述/硬件ID/类型）—— 借 UI 那份枚举，拿不到就空。"""
    try:
        from serial_port_tui import list_ports, classify      # 同目录，纯标准库
        for p in list_ports():
            if p.device.upper() == str(device).upper():
                return {"description": p.desc, "hwid": p.hwid, "kind": classify(p)[0]}
    except Exception:
        pass
    return {"description": "", "hwid": "", "kind": ""}


class Recorder(object):
    """一个会话 = 一个目录。frame() / text() 都是非阻塞的（扔队列）。"""

    def __init__(self, root, device, baud, backend="", port_desc=None,
                 want_png=True, png_every=1, subdir=None, kind="session",
                 trigger=None, pre_roll=None, t0_epoch=None):
        self.t0 = time.time()
        self.wall0 = datetime.datetime.now().astimezone()
        stamp = self.wall0.strftime("%Y-%m-%d_%H-%M-%S")
        safe = "".join(c if (c.isalnum() or c in "-_") else "_" for c in str(device))
        self.kind = kind
        self.trigger = trigger
        self.pre_roll = pre_roll
        name = subdir if subdir is not None else "录像_%s_%s_%d" % (stamp, safe, int(baud))
        self.dir = os.path.abspath(os.path.join(root, name))
        self.png_dir = os.path.join(self.dir, "png")
        os.makedirs(self.png_dir, exist_ok=True)

        self.raw_path = os.path.join(self.dir, "gray.bin")
        self.csv_path = os.path.join(self.dir, "frames.csv")
        self.log_path = os.path.join(self.dir, "serial.log")
        self.meta_path = os.path.join(self.dir, "meta.json")

        self.device, self.baud, self.backend = device, int(baud), backend
        self.t0_epoch = float(t0_epoch) if t0_epoch else self.wall0.timestamp()
        self.port_desc = port_desc or {}
        self.want_png = bool(want_png)
        self.png_every = max(1, int(png_every))

        self.raw_f = open(self.raw_path, "ab")
        self.csv_f = open(self.csv_path, "w", encoding="utf-8", newline="")
        self.csv_f.write(CSV_HEADER)
        self.csv_f.flush()
        self.log_f = open(self.log_path, "a", encoding="utf-8", newline="")

        self.q = queue.Queue(maxsize=512)
        self.totals = {"frames": 0, "png": 0, "raw_bytes": 0,
                       "write_errors": 0, "queue_drops": 0}
        self.last_error = ""
        self.size = {"w": 0, "h": 0}
        self.extras = {}
        self.closed = False
        self._thread = threading.Thread(target=self._run, name="gray-recorder", daemon=True)
        self.write_meta("recording")
        self._thread.start()

    # -- 对外接口 ---------------------------------------------------------
    def frame(self, i, seq, t, w, h, th, payload):
        payload = bytes(payload)
        try:
            self.q.put_nowait({"kind": "frame", "i": i, "seq": seq, "t": t,
                               "w": w, "h": h, "th": th, "data": payload,
                               "st": _stats(payload, th)})
        except queue.Full:
            self.totals["queue_drops"] += 1

    def text(self, data):
        try:
            s = bytes(data).decode("gbk", "replace")
        except Exception:
            s = repr(bytes(data))
        s = "".join(ch if (ch.isprintable() or ch in "\r\n\t") else "・" for ch in s)
        s = " ".join(s.split())
        if s:
            self._put({"kind": "text", "s": s, "t": time.time() - self.t0})

    def event(self, text):
        self._put({"kind": "text", "s": "[viewer] " + str(text), "t": time.time() - self.t0})

    def _put(self, item):
        try:
            self.q.put_nowait(item)
        except queue.Full:
            self.totals["queue_drops"] += 1

    def close(self):
        if self.closed:
            return self.dir
        self.closed = True
        try:
            self.q.put(None, timeout=10)
        except Exception:
            pass
        self._thread.join(timeout=20)
        self.totals["raw_bytes"] = os.path.getsize(self.raw_path) if os.path.exists(self.raw_path) else 0
        for f in (self.raw_f, self.csv_f, self.log_f):
            try:
                f.close()
            except Exception:
                pass
        self.write_meta("closed")
        try:
            with open(os.path.join(self.dir, "README.txt"), "w", encoding="utf-8",
                      newline="\r\n") as f:
                f.write(README)
        except Exception:
            pass
        return self.dir

    # -- 后台线程 ---------------------------------------------------------
    def _run(self):
        while True:
            item = self.q.get()
            try:
                if item is None:
                    break
                if item["kind"] == "frame":
                    self._write_frame(item)
                else:
                    self._write_text(item)
            except Exception as exc:
                self.totals["write_errors"] += 1
                self.last_error = "%s: %s" % (type(exc).__name__, exc)
            finally:
                self.q.task_done()

    def _write_frame(self, it):
        off = self.raw_f.tell()
        self.raw_f.write(it["data"])
        self.raw_f.flush()
        self.size["w"], self.size["h"] = it["w"], it["h"]

        png_rel = ""
        if self.want_png and it["i"] % self.png_every == 0:
            png_rel = "png/%05d.png" % it["i"]
            with open(os.path.join(self.png_dir, "%05d.png" % it["i"]), "wb") as f:
                f.write(png_gray(it["w"], it["h"], it["data"]))
            self.totals["png"] += 1

        st = it["st"]
        self.csv_f.write("%d,%d,%.3f,%d,%d,%d,%d,%.2f,%d,%d,%d,%d,%d,%.4f,%s,%d,%d,%08x\n" % (
            it["i"], it["seq"], it["t"], int(self.t0_epoch * 1000 + it["t"] * 1000),
            it["w"], it["h"], it["th"], st["mean"], st["min"], st["max"],
            st["p10"], st["p50"], st["p90"], st["dark_ratio"], png_rel,
            off, len(it["data"]), zlib.crc32(it["data"]) & 0xFFFFFFFF))
        self.csv_f.flush()
        self.totals["frames"] += 1
        self.totals["raw_bytes"] = off + len(it["data"])

    def _write_text(self, it):
        stamp = datetime.datetime.now().astimezone().strftime("%H:%M:%S.%f")[:-3]
        self.log_f.write("[%s +%.3fs] %s\n" % (stamp, it["t"], it["s"]))
        self.log_f.flush()

    # -- meta.json --------------------------------------------------------
    def write_meta(self, status):
        now = datetime.datetime.now().astimezone()
        raw_bytes = self.totals.get("raw_bytes", 0)
        meta = {
            "tool": "serial_gray_viewer.py / gray_record.py",
            "rec_version": REC_VERSION,
            "status": status,
            "kind": self.kind,
            "label": "拍照" if self.kind == "snapshot" else "录像",
            "started": self.wall0.isoformat(timespec="milliseconds"),
            "ended": "" if status == "recording" else now.isoformat(timespec="milliseconds"),
            "elapsed_s": round(time.time() - self.t0, 3),
            "host": platform.node(),
            "os": "%s %s" % (platform.system(), platform.release()),
            "python": sys.version.split()[0],
            "serial": {
                "device": self.device,
                "baud": self.baud,
                "bytesize": 8, "parity": "N", "stopbits": 1,
                "backend": self.backend,
                "description": self.port_desc.get("description", ""),
                "hwid": self.port_desc.get("hwid", ""),
                "kind": self.port_desc.get("kind", ""),
            },
            "frame": {
                "width": self.size["w"], "height": self.size["h"],
                "pixel_format": "gray8",
                "wire_format": "A5 5A | ver(=1) | w | h | seq16le | len16le(=w*h) | th | payload | sum16le",
                "row_order": "行优先，第 0 行 = 画面最远处，最后一行 = 车头前",
            },
            "recording": {
                "dir": self.dir, "raw": "gray.bin", "index": "frames.csv",
                "png": "png/", "png_every": self.png_every, "png_enabled": self.want_png,
            },
            "snapshot": self.trigger or {},
            "pre_roll": self.pre_roll,
            "totals": dict(self.totals, **{"raw_mb": round(raw_bytes / 1048576.0, 3)}, **self.extras),
        }
        tmp = self.meta_path + ".tmp"
        try:
            with open(tmp, "w", encoding="utf-8", newline="\n") as f:
                json.dump(meta, f, ensure_ascii=False, indent=2)
                f.write("\n")
            os.replace(tmp, self.meta_path)
        except Exception as exc:
            self.last_error = "meta: %s" % exc


# --------------------------------------------------------------------------- 按需快照（拍照）
class Snapshotter(object):
    """「拍照」模式：平时只在内存里留最近 before+1 帧，按键那一刻才写盘，一个键 = 一次快照。

    - 磁盘上不产生任何东西，除非你按了键（默认 4 帧 ≈ 2 秒内存占用，22560×4 ≈ 88 KB）。
    - 为什么要留几帧：人看见画面再伸手按键，中间通常已经过去 1~2 帧。把「按键这一刻」
      和「之前 before 帧」一起存下来，才包得住你眼睛实际看到的那一帧
      （meta.json 的 snapshot.current_frame_row 标明哪一行是按键时屏幕上的）。
    - 每次按键 = 一个 snap_01 / snap_02 … 子目录，格式和连续录制**完全一样**，
      gray_analyze.py 直接能分析。
    """

    def __init__(self, root, device, baud, backend="", port_desc=None,
                 before=3, want_png=True, t0_epoch=None):
        self.before = max(0, int(before))
        self.buf = collections.deque(maxlen=self.before + 1)
        self.root = os.path.abspath(root)
        self.device, self.baud, self.backend = device, int(baud), backend
        self.port_desc = port_desc or {}
        self.want_png = bool(want_png)
        self.t0_epoch = float(t0_epoch) if t0_epoch else time.time()
        self.stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        safe = "".join(c if (c.isalnum() or c in "-_") else "_" for c in str(device))
        self.session_dir = os.path.join(self.root, "拍照_%s_%s_%d"
                                        % (self.stamp, safe, int(baud)))
        self.count = 0                 # 已拍几张
        self.last_dir = ""
        self.last_error = ""
        self.frames_seen = 0

    def add(self, i, seq, t, w, h, th, payload):
        self.frames_seen += 1
        self.buf.append({"i": i, "seq": seq, "t": t, "w": w, "h": h,
                         "th": th, "data": bytes(payload)})

    def snap(self, key="space", note="", extras=None):
        """把缓冲区写成一次快照，返回 (目录, 帧数)。会阻塞几十毫秒（写 4 张 PNG），可接受。"""
        if not self.buf:
            raise RuntimeError("还没收到帧，没东西可拍")
        frames = list(self.buf)
        cur = frames[-1]
        self.count += 1
        subdir = "snap_%02d" % self.count
        trigger = {
            "key": key,
            "at_seq": cur["seq"],
            "at_time": datetime.datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "frames_saved": len(frames),
            "pre_roll": len(frames) - 1,
            "current_frame_row": len(frames) - 1,
            "note": note or ("按 %s 时屏幕上的是最后一帧；前面 %d 帧是它之前的画面"
                             % (key, len(frames) - 1)),
        }
        rec = Recorder(self.session_dir, self.device, self.baud, self.backend, self.port_desc,
                       want_png=self.want_png, subdir=subdir, kind="snapshot",
                       trigger=trigger, pre_roll=len(frames) - 1, t0_epoch=self.t0_epoch)
        if extras:
            rec.extras.update(extras)      # 丢帧/坏校验这类上下文，一起写进 meta
        try:
            for k, f in enumerate(frames):
                rec.frame(k, f["seq"], f["t"], f["w"], f["h"], f["th"], f["data"])
        finally:
            rec.close()
        self.last_dir = rec.dir
        self.last_error = rec.last_error
        return rec.dir, len(frames)


# --------------------------------------------------------------------------- 无硬件模拟
def sim_packet(w, h, seq, th, payload):
    hdr = bytes([0xA5, 0x5A, 1, w & 0xFF, h & 0xFF,
                 seq & 0xFF, (seq >> 8) & 0xFF,
                 (w * h) & 0xFF, ((w * h) >> 8) & 0xFF, th & 0xFF])
    s = (sum(hdr[2:]) + sum(payload)) & 0xFFFF
    return hdr + bytes(payload) + (s & 0xFF).to_bytes(1, "little") + ((s >> 8) & 0xFF).to_bytes(1, "little")


def sim_frame(w, h, seq):
    """造一帧"像赛道"的灰度图：远处亮、近处暗 + 两条黑线随帧号左右移动 + 噪声。"""
    payload = bytearray(w * h)
    center = w // 2 + int(30 * (seq % 9 - 4) / 4.0)
    for y in range(h):
        base = 210 - 90 * y // max(1, h - 1)               # 远处亮 -> 近处暗
        half = max(2, (w // 14) * (1 + y // 40))           # 线越近越粗（透视）
        for x in range(w):
            v = base
            if abs(x - (center - half * 3)) < half or abs(x - (center + half * 3)) < half:
                v = 30 + (seq * 7 + y) % 20                # 黑线
            elif (x * 7 + y * 13 + seq) % 23 == 0:
                v -= 25                                    # 一点纹理/噪声
            payload[y * w + x] = max(0, min(255, v))
    return bytes(payload), 120 + (seq % 7) * 3              # 顺带一个变化的阈值


class SimPort(object):
    """假串口：按帧率持续吐出合法数据包，用来在没有车/没有板子时验证整条链路。"""

    _impl = "sim"

    def __init__(self, w=188, h=120, fps=2.0, total=6, every=0.0):
        self.w, self.h, self.fps, self.total = w, h, float(fps), int(total)
        self.buf = bytearray(b"IMG MODE ON 188x120 460800 baud\r\n")
        self.next_seq = 0
        self.t_next = time.time() + max(0.0, every)
        self.closed = False

    def read(self, size=65536):
        now = time.time()
        while self.next_seq < self.total and now >= self.t_next:
            payload, th = sim_frame(self.w, self.h, self.next_seq)
            self.buf += sim_packet(self.w, self.h, self.next_seq, th, payload)
            self.next_seq += 1
            self.t_next += 1.0 / self.fps
        out = bytes(self.buf[:min(size, len(self.buf))])
        del self.buf[:len(out)]
        return out

    def write(self, data):
        pass

    def close(self):
        self.closed = True
