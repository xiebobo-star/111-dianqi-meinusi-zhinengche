#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""录下来的画面数据怎么看 —— 分析小工具（纯标准库，不需要 numpy/PIL）

    python gray_analyze.py                          # 分析 recordings\\ 里最新的一次
    python gray_analyze.py <会话目录>                 # 摘要 + 逐帧统计表 + 异常提示
    python gray_analyze.py <会话目录> --all           # 表里不限帧数（默认最多 40 行）
    python gray_analyze.py <会话目录> --sheet 总览.png   # 缩略图总览（每帧缩小拼成网格）
    python gray_analyze.py <会话目录> --frame 42 --png 第42帧.png --scale 4
    python gray_analyze.py <会话目录> --frame 42 --profile   # 打印第 42 帧的行/列投影

数据本身就在会话目录里（README.txt 有格式说明）：
    meta.json 串口信息/帧格式/汇总    gray.bin 原始灰度    frames.csv 每帧统计    png/ 图片
"""
import argparse
import csv
import glob
import json
import os
import sys
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(HERE)


# --------------------------------------------------------------------------- 数据读取
def _has_meta(d):
    return os.path.isfile(os.path.join(d, "meta.json"))


def resolve_session(path):
    """允许把 `拍照_<时间>_...` 这种"一次看图会话"整个丢进来：自动取里面最新那张。"""
    path = os.path.abspath(path)
    if _has_meta(path):
        return path
    snaps = sorted(glob.glob(os.path.join(path, "snap_*")), key=os.path.getmtime)
    snaps = [s for s in snaps if _has_meta(s)]
    if snaps:
        return snaps[-1]
    raise SystemExit("%s 里没有 meta.json，也没有 snap_01/… —— 不是拍照或录像目录。" % path)


def find_session(path=None):
    """不给路径就找最新的一份（拍照的每一张、录像的每一次，谁最新用谁）。"""
    if path:
        return resolve_session(path)
    cand = [os.path.dirname(p) for p in
            glob.glob(os.path.join(PROJECT, "recordings", "**", "meta.json"), recursive=True)]
    cand += [s for s in glob.glob(os.path.join(PROJECT, "snaps", "*", "snap_*")) if _has_meta(s)]  # 老版本
    if not cand:
        raise SystemExit("没找到数据：%s\\recordings 里什么都没有。"
                         "先在 .bat 界面里选好口，看到想留的画面按空格拍一张。"
                         % PROJECT)
    return max(cand, key=os.path.getmtime)


def load(session):
    meta_p = os.path.join(session, "meta.json")
    if not os.path.exists(meta_p):
        raise SystemExit("%s 里没有 meta.json —— 这不像一次录制目录。" % session)
    with open(meta_p, encoding="utf-8") as f:
        meta = json.load(f)
    rows = []
    with open(os.path.join(session, "frames.csv"), encoding="utf-8") as f:
        for r in csv.DictReader(f):
            for k in ("i", "seq", "w", "h", "th", "min", "max", "p10", "p50", "p90",
                      "raw_off", "raw_len"):
                r[k] = int(r[k])
            for k in ("t_s", "epoch_ms", "mean", "dark_ratio"):
                r[k] = float(r[k])
            rows.append(r)
    raw = open(os.path.join(session, "gray.bin"), "rb").read()
    return meta, rows, raw


def frame_pixels(rows, raw, i):
    r = rows[i]
    return raw[r["raw_off"]:r["raw_off"] + r["raw_len"]]


# --------------------------------------------------------------------------- PNG 写出
def write_png(path, w, h, data):
    raw = bytearray()
    for y in range(h):
        raw.append(0)
        raw += data[y * w:(y + 1) * w]

    def chunk(tag, payload):
        body = tag + payload
        return (len(payload).to_bytes(4, "big") + body +
                (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "big"))

    blob = (b"\x89PNG\r\n\x1a\n" +
            chunk(b"IHDR", w.to_bytes(4, "big") + h.to_bytes(4, "big") + bytes([8, 0, 0, 0, 0])) +
            chunk(b"IDAT", zlib.compress(bytes(raw), 6)) +
            chunk(b"IEND", b""))
    with open(path, "wb") as f:
        f.write(blob)
    return path


def scale_nn(w, h, data, k):
    """最近邻放大 k 倍（看细节用，不插值，别把像素值改掉）。"""
    k = max(1, int(k))
    out = bytearray(w * k * h * k)
    for y in range(h):
        row = data[y * w:(y + 1) * w]
        big = bytearray()
        for v in row:
            big += bytes([v]) * k
        for dy in range(k):
            o = (y * k + dy) * w * k
            out[o:o + len(big)] = big
    return w * k, h * k, bytes(out)


def block_mean(w, h, data, k):
    """按 k x k 取平均缩小（做总览用，比抽点干净）。"""
    k = max(1, int(k))
    nw, nh = w // k, h // k
    out = bytearray(nw * nh)
    for ny in range(nh):
        for nx in range(nw):
            s = 0
            for dy in range(k):
                base = (ny * k + dy) * w + nx * k
                s += sum(data[base:base + k])
            out[ny * nw + nx] = s // (k * k)
    return nw, nh, bytes(out)


def make_sheet(meta, rows, raw, out, cols=4, gap=6, bg=120, max_frames=24, k=2):
    if not rows:
        raise SystemExit("这次录制一帧都没有（是不是没进 IMG 模式？）")
    w, h = rows[0]["w"], rows[0]["h"]
    nw, nh, _ = block_mean(w, h, frame_pixels(rows, raw, 0), k)
    picks = rows if len(rows) <= max_frames else \
        [rows[int(i * (len(rows) - 1) / (max_frames - 1))] for i in range(max_frames)]
    cols = max(1, min(cols, len(picks)))
    nrows = (len(picks) + cols - 1) // cols
    W = cols * nw + (cols + 1) * gap
    H = nrows * nh + (nrows + 1) * gap
    canvas = bytearray([bg]) * (W * H)
    for idx, r in enumerate(picks):
        cx, cy = idx % cols, idx // cols
        tw, th, small = block_mean(r["w"], r["h"], frame_pixels(rows, raw, rows.index(r)), k)
        x0 = gap + cx * (nw + gap)
        y0 = gap + cy * (nh + gap)
        for y in range(min(th, nh)):
            o = (y0 + y) * W + x0
            canvas[o:o + tw] = small[y * tw:(y + 1) * tw]
    write_png(out, W, H, bytes(canvas))
    return out, len(picks), W, H


# --------------------------------------------------------------------------- 分析报告
def analyze(session, show_all=False, limit=40):
    meta, rows, raw = load(session)
    ser = meta.get("serial", {})
    fr = meta.get("frame", {})
    tot = meta.get("totals", {})
    w, h = fr.get("width") or (rows[0]["w"] if rows else 0), fr.get("height") or (rows[0]["h"] if rows else 0)

    kind = meta.get("kind") or "session"
    if kind == "snapshot":
        trig = meta.get("snapshot") or {}
        print("拍照：%s（按 %s 存下 %s 帧，其中第 %s 行是按键那一刻屏幕上的）"
              % (session, trig.get("key", "?"), trig.get("frames_saved", "?"),
                 trig.get("current_frame_row", "?")))
    else:
        print("录像（全程每帧）：%s" % session)
    print("  串口：%s @ %s 波特（%s 后端）" % (ser.get("device"), ser.get("baud"), ser.get("backend")))
    if ser.get("description"):
        print("        描述：%s   硬件ID：%s   %s" % (ser.get("description"), ser.get("hwid"), ser.get("kind")))
    if kind == "snapshot" and rows:
        print("  时间：%s 触发，覆盖 t=%.2f~%.2f s（约 %.1f s 的画面）"
              % ((meta.get("snapshot") or {}).get("at_time", "?"),
                 rows[0]["t_s"], rows[-1]["t_s"], rows[-1]["t_s"] - rows[0]["t_s"]))
    else:
        print("  时间：%s → %s（%.1f s）" % (meta.get("started"), meta.get("ended"), meta.get("elapsed_s") or 0))
    print("  画面：%d×%d  灰度 8 位（原始、未二值化）" % (w, h))
    print("  帧数：%d   丢帧：%s   坏校验：%s   非图像字节：%s 字节"
          % (tot.get("frames", 0), tot.get("lost_frames", "?"),
             tot.get("bad_checksum", "?"), tot.get("garbage_bytes", "?")))
    if tot.get("write_errors"):
        print("  ⚠ 录制写盘出错 %s 次：%s" % (tot["write_errors"], tot.get("last_error", "")))
    if tot.get("queue_drops"):
        print("  ⚠ 磁盘跟不上，有 %s 帧没录进去（接收没受影响）" % tot["queue_drops"])

    expect = (tot.get("frames") or 0) * w * h
    print("  原始灰度 gray.bin：%d 字节（应为 %d）%s"
          % (len(raw), expect, "  ✓" if len(raw) == expect else "  ⚠ 不一致"))

    if not rows:
        print("\n没有帧。可能原因：没长按停车键进 IMG 模式 / 波特率不一致 / RXD 没接 P14_0。")
        return 0

    # 完整性抽查（每帧 crc32 对一遍，很快）
    bad = 0
    for r in rows:
        if (zlib.crc32(frame_pixels(rows, raw, rows.index(r))) & 0xFFFFFFFF) != int(r["crc32"], 16):
            bad += 1
    print("  crc32 校验：%d 帧里 %d 帧不对%s" % (len(rows), bad, "  ✓" if bad == 0 else "  ⚠"))

    # 趋势
    ths = [r["th"] for r in rows]
    means = [r["mean"] for r in rows]
    darks = [r["dark_ratio"] for r in rows]
    print("\n趋势")
    print("  阈值 TH ：%d ~ %d（首 %d / 末 %d）%s"
          % (min(ths), max(ths), ths[0], ths[-1],
             "  ← 变化较大，光线/环境可能变了" if max(ths) - min(ths) > 15 else ""))
    print("  平均灰度：%.1f ~ %.1f（首 %.1f / 末 %.1f）%s"
          % (min(means), max(means), means[0], means[-1],
             "  ← 整体亮度变化大" if max(means) - min(means) > 15 else ""))
    print("  暗像素比：%.3f ~ %.3f（首 %.3f / 末 %.3f）"
          % (min(darks), max(darks), darks[0], darks[-1]))

    # 逐帧表
    show = rows if show_all else rows[:limit]
    head = ("%4s %6s %7s %5s %7s %5s %5s %5s %5s %5s %6s %s"
            % ("i", "seq", "t(s)", "TH", "mean", "min", "max", "p10", "p50", "p90", "dark", "png"))
    print("\n逐帧（%d 帧%s）" % (len(rows), "" if len(show) == len(rows) else "，只显示前 %d 帧，--all 看全部" % limit))
    print("  " + head)
    for r in show:
        print("  %4d %6d %7.2f %5d %7.2f %5d %5d %5d %5d %5d %6.3f %s"
              % (r["i"], r["seq"], r["t_s"], r["th"], r["mean"], r["min"], r["max"],
                 r["p10"], r["p50"], r["p90"], r["dark_ratio"], r["png"] or "-"))

    # 提示
    warns = []
    seqs = [r["seq"] for r in rows]
    gaps = [(seqs[i - 1], seqs[i]) for i in range(1, len(seqs))
            if seqs[i] != (seqs[i - 1] + 1) & 0xFFFF]
    if gaps:
        warns.append("seq 有 %d 处不连续（例：%s → %s）= 串口丢帧" % (len(gaps), gaps[0][0], gaps[0][1]))
    jumps = [(rows[i - 1]["i"], rows[i]["i"]) for i in range(1, len(rows))
             if abs(rows[i]["mean"] - rows[i - 1]["mean"]) > 20]
    if jumps:
        warns.append("平均灰度相邻帧突变 >20 的地方 %d 处（例：帧 %s→%s）" % (len(jumps), jumps[0][0], jumps[0][1]))
    flat = [r["i"] for r in rows if r["max"] - r["min"] < 4]
    if flat:
        warns.append("几乎全同色的帧 %d 个（例：帧 %s）—— 镜头被挡/过曝/没对准线" % (len(flat), flat[0]))
    if warns:
        print("\n留意")
        for s in warns:
            print("  · " + s)
    print("\n再往下看：--sheet 总览.png / --frame N --png 单帧.png --scale 4 / --frame N --profile")
    return 0


def profile(session, idx, step=4):
    """单帧的行/列亮度投影：找黑线在哪、上下亮度怎么变。"""
    meta, rows, raw = load(session)
    if not rows:
        raise SystemExit("没有帧")
    idx = max(0, min(idx, len(rows) - 1))
    r = rows[idx]
    w, h = r["w"], r["h"]
    px = frame_pixels(rows, raw, idx)
    print("帧 %d（seq=%d，TH=%d）%d×%d" % (r["i"], r["seq"], r["th"], w, h))

    print("\n行亮度（每行一根，第 0 行=最远，最后一行=车头前；# 越长越亮）")
    for y in range(0, h, 4):
        m = sum(px[y * w:(y + 1) * w]) / float(w)
        print("  y=%3d %6.1f %s" % (y, m, "#" * int(m / 4)))

    vals = []
    for x in range(0, w, step):
        s = 0
        for xx in range(x, min(x + step, w)):
            s += sum(px[y * w + xx] for y in range(h))
        vals.append((x, s / float(h * min(step, w - x))))
    lo = min(m for _x, m in vals)
    hi = max(m for _x, m in vals)
    span = max(1e-6, hi - lo)

    print("\n列亮度（每 %d 列一个数字：0=本帧最黑，9=最亮，直接看黑线落在哪个 x）" % step)
    print("  x=0" + " " * max(0, len(vals) - 6) + "x=%d" % (vals[-1][0] + step - 1))
    print("    " + "".join("%d" % min(9, int((m - lo) / span * 9.999)) for _x, m in vals))
    darkest = sorted(vals, key=lambda t: t[1])[:6]
    print("    最黑的几列：%s" % ", ".join("x=%d(%.0f)" % d for d in sorted(darkest)))
    print("    本帧列亮度范围 %.0f ~ %.0f（差 %.0f，差得少 = 画面里横向对比弱）" % (lo, hi, hi - lo))

    # 每帧的阈值切在哪里、黑像素集中在哪些行
    print("\n按 TH=%d 二值化后，每 8 行里黑像素占该行的比例" % r["th"])
    for y in range(0, h, 8):
        row = px[y * w:(y + 1) * w]
        dk = sum(1 for v in row if v < r["th"]) / float(w)
        print("  y=%3d %.2f %s" % (y, dk, "#" * int(dk * 50)))
    return 0


def main():
    ap = argparse.ArgumentParser(description="TC264 串口灰度图录制分析")
    ap.add_argument("session", nargs="?", help="会话目录（不给就分析 recordings 里最新的一次）")
    ap.add_argument("--all", action="store_true", help="逐帧表不限行数")
    ap.add_argument("--sheet", metavar="OUT.png", help="生成缩略图总览")
    ap.add_argument("--cols", type=int, default=4, help="总览每行几张（默认 4）")
    ap.add_argument("--max-frames", type=int, default=24, help="总览最多用几帧（默认 24，均匀抽取）")
    ap.add_argument("--frame", type=int, metavar="N", help="导出/分析第 N 帧（从 0 开始）")
    ap.add_argument("--png", metavar="OUT.png", help="配合 --frame：导出 PNG")
    ap.add_argument("--scale", type=int, default=1, help="配合 --frame --png：放大倍数")
    ap.add_argument("--profile", action="store_true", help="配合 --frame：打印行/列投影")
    args = ap.parse_args()

    session = find_session(args.session)
    if args.frame is not None and args.png:
        meta, rows, raw = load(session)
        if not rows:
            raise SystemExit("没有帧")
        i = max(0, min(args.frame, len(rows) - 1))
        r = rows[i]
        w, h, data = r["w"], r["h"], frame_pixels(rows, raw, i)
        if args.scale > 1:
            w, h, data = scale_nn(w, h, data, args.scale)
        out = write_png(args.png, w, h, data)
        print("已导出第 %d 帧（seq=%d，TH=%d）%d×%d → %s"
              % (i, r["seq"], r["th"], w, h, os.path.abspath(out)))
        return 0
    if args.frame is not None and args.profile:
        return profile(session, args.frame)
    if args.sheet:
        meta, rows, raw = load(session)
        out, n, W, H = make_sheet(meta, rows, raw, args.sheet, cols=args.cols,
                                  max_frames=args.max_frames)
        print("总览：%d 帧 → %s（%d×%d）" % (n, os.path.abspath(out), W, H))
        return 0
    return analyze(session, show_all=args.all)


if __name__ == "__main__":
    sys.exit(main())