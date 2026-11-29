#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验一份「拍照」快照或「连续录制」会话有没有坏 —— 数据对不对，不是能不能跑。

    python verify_recording.py                  # 验 snaps / recordings 里最新的一份
    python verify_recording.py <会话目录或 snap_01 目录>

检查四件事（全过才算录对）：
  1. gray.bin 的字节数 == 帧数 × w × h
  2. frames.csv 里 raw_off/raw_len 首尾相接：没有洞、没有重叠
  3. 每帧按 raw_off 取出来的字节，crc32 和 csv 里记的一致
  4. 每张 PNG 解出来的像素，和 raw 里那一段**逐字节相同**

退出码：0 全过 / 1 有问题 / 2 参数或文件不对。
"""
import csv
import glob
import json
import os
import struct
import sys
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(HERE)


def _has_meta(d):
    return os.path.isfile(os.path.join(d, "meta.json"))


def resolve_session(path):
    """允许直接给 `拍照_<时间>_...` 那种会话目录：自动取里面最新的一张。"""
    path = os.path.abspath(path)
    if _has_meta(path):
        return path
    snaps = sorted(glob.glob(os.path.join(path, "snap_*")), key=os.path.getmtime)
    snaps = [s for s in snaps if _has_meta(s)]
    if snaps:
        return snaps[-1]
    raise SystemExit("%s 里没有 meta.json，也没有 snap_01/… —— 不是拍照或录像目录。" % path)


def find_latest():
    cand = [os.path.dirname(p) for p in
            glob.glob(os.path.join(PROJECT, "recordings", "**", "meta.json"), recursive=True)]
    cand += [s for s in glob.glob(os.path.join(PROJECT, "snaps", "*", "snap_*")) if _has_meta(s)]
    if not cand:
        raise SystemExit("recordings/ 里没有数据，先用界面拍一张。")
    return max(cand, key=os.path.getmtime)


def png_pixels(path, w, h):
    blob = open(path, "rb").read()
    if blob[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("不是 PNG")
    pos, idat = 8, b""
    while pos < len(blob):
        ln = struct.unpack(">I", blob[pos:pos + 4])[0]
        tag = blob[pos + 4:pos + 8]
        body = blob[pos + 4:pos + 8 + ln]
        crc = struct.unpack(">I", blob[pos + 8 + ln:pos + 12 + ln])[0]
        if (zlib.crc32(body) & 0xFFFFFFFF) != crc:
            raise ValueError("chunk %r 的 CRC 不对" % tag)
        if tag == b"IDAT":
            idat += blob[pos + 8:pos + 8 + ln]
        pos += 12 + ln
    dec = zlib.decompress(idat)
    return b"".join(dec[y * (w + 1) + 1:(y + 1) * (w + 1)] for y in range(h))


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else find_latest()
    path = resolve_session(path)

    meta = json.load(open(os.path.join(path, "meta.json"), encoding="utf-8"))
    rows = list(csv.DictReader(open(os.path.join(path, "frames.csv"), encoding="utf-8")))
    raw = open(os.path.join(path, "gray.bin"), "rb").read()
    kind = meta.get("kind") or "session"
    label = "拍照快照" if kind == "snapshot" else "连续录制"

    print("%s：%s" % (label, path))
    if kind == "snapshot":
        trig = meta.get("snapshot") or {}
        print("  按 %s 触发，存了 %s 帧，其中第 %s 行是按键那一刻屏幕上的帧"
              % (trig.get("key", "?"), trig.get("frames_saved", "?"),
                 trig.get("current_frame_row", "?")))
    if not rows:
        print("  ⚠ 一帧都没有（没进 IMG 模式 / 波特率不对 / RXD 没接 P14_0）")
        return 1

    w, h = int(rows[0]["w"]), int(rows[0]["h"])
    problems = []

    expect = len(rows) * w * h
    if len(raw) != expect:
        problems.append("gray.bin 是 %d 字节，按 %d 帧×%d×%d 应该是 %d"
                        % (len(raw), len(rows), w, h, expect))

    prev_end = 0
    for r in rows:
        off, ln = int(r["raw_off"]), int(r["raw_len"])
        if off != prev_end:
            problems.append("帧 %s 的 raw_off=%d，上一帧结束在 %d（有洞或重叠）"
                            % (r["i"], off, prev_end))
        prev_end = off + ln
        seg = raw[off:off + ln]
        if len(seg) != ln:
            problems.append("帧 %s 取不满 %d 字节" % (r["i"], ln))
            continue
        if (zlib.crc32(seg) & 0xFFFFFFFF) != int(r["crc32"], 16):
            problems.append("帧 %s 的 crc32 对不上" % r["i"])
        png_rel = r.get("png") or ""
        if png_rel:
            png_path = os.path.join(path, png_rel.replace("/", os.sep))
            if not os.path.exists(png_path):
                problems.append("帧 %s 的 PNG 找不到：%s" % (r["i"], png_rel))
            else:
                try:
                    if png_pixels(png_path, int(r["w"]), int(r["h"])) != seg:
                        problems.append("帧 %s 的 PNG 像素和 raw 不一致" % r["i"])
                except Exception as exc:
                    problems.append("帧 %s 的 PNG 读不了：%s" % (r["i"], exc))

    tot = meta.get("totals") or {}
    print("  帧数 %d，尺寸 %d×%d，原始灰度 %d 字节，PNG %s 张"
          % (len(rows), w, h, len(raw), tot.get("png", "?")))
    if tot.get("lost_frames"):
        print("  （录制期间串口丢了 %s 帧，不影响这份数据本身）" % tot["lost_frames"])
    if problems:
        print("\n✗ 有问题 %d 处：" % len(problems))
        for p in problems[:20]:
            print("  · " + p)
        return 1
    print("✓ 全过：字节数、偏移连续、逐帧 crc32、PNG 像素与 raw 逐字节一致")
    return 0


if __name__ == "__main__":
    sys.exit(main())
