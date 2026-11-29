#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把录下来的画面喂给**真的** car_image.c，逐行看清它算出了什么（诊断"车为什么往那边走"）

    python vision_xcheck.py                                  # recordings\\ 里最新的一次抓拍
    python vision_xcheck.py "recordings\\出十字前参考画面"       # 一个目录（里面可以有 snap_01/ snap_02/…）
    python vision_xcheck.py "recordings\\出十字前参考画面\\snap_01"
    python vision_xcheck.py <目录> --rows 40:60               # 再逐行 dump 第 40~59 个扫描行
    python vision_xcheck.py <目录> --rows all --csv 表.csv     # 全部 60 行，存 CSV
    python vision_xcheck.py <目录> --define CAR_IMG_ERR_SKIP_LOST=1    # 临时改开关再跑（对比用）

为什么要有这个
    屏上只有一根绿线：出偏差到底是边界选错、路宽被撑开、还是采样行没测到线，肉眼看不出来。
    这里把 tests/vision_xcheck.c.txt 和 user/car_image.c 一起编成宿主机程序（zig cc，工程外），
    每帧跑一遍 car_image_process_gray()，把 state / 阈值 / 有效行 / 近中远 / err_norm 和
    **每个扫描行的左右边界、中线、路宽、row_flag、候选段**全打出来。

依赖：Python 3 + zig（本机用 `python -m ziglang cc`，见 tests/run_*_tests.py 里的用法）。
"""
import argparse
import csv
import glob
import json
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(HERE)
SCAN_ROWS = 60
SCAN_STEP = 2
CENTER = 94


def find_python_with_zig():
    """找一个装了 ziglang 的 python 解释器（本机是 C:\\Program Files\\Python312）。"""
    cands = [sys.executable]
    for pat in (r"C:\Program Files\Python3*\python.exe", r"C:\Python3*\python.exe",
                os.path.expanduser(r"~\AppData\Local\Programs\Python\Python3*\python.exe")):
        cands += sorted(glob.glob(pat))
    for exe in cands:
        try:
            r = subprocess.run([exe, "-c", "import ziglang"], capture_output=True, timeout=20)
        except Exception:
            continue
        if 0 == r.returncode:
            return exe
    return None


def build(tmp, defines):
    py = find_python_with_zig()
    if not py:
        raise SystemExit("没找到带 ziglang 的 python（pip install ziglang）。"
                         "也可以用任何 C 编译器手工编 tests/vision_xcheck.c.txt。")
    exe = os.path.join(tmp, "vision_xcheck.exe")
    cmd = [py, "-m", "ziglang", "cc", "-std=c99", "-w",
           "-I" + os.path.join(PROJECT, "tests"), "-I" + os.path.join(PROJECT, "user")]
    cmd += ["-D" + d for d in defines]
    cmd += [os.path.join(PROJECT, "user", "car_image.c"), "-x", "c",
            os.path.join(PROJECT, "tests", "vision_xcheck.c.txt"), "-o", exe]
    r = subprocess.run(cmd, cwd=PROJECT, capture_output=True, text=True)
    if 0 != r.returncode:
        raise SystemExit("编译失败：\n" + (r.stderr or r.stdout)[-2000:])
    return exe


def snapshots(path):
    """返回 [(标签, 目录)]；目录里既可以直接有 meta.json，也可以有一堆 snap_0N。"""
    path = os.path.abspath(path)
    if os.path.isfile(os.path.join(path, "meta.json")):
        return [(os.path.basename(path), path)]
    subs = sorted(d for d in glob.glob(os.path.join(path, "*")) if os.path.isfile(os.path.join(d, "meta.json")))
    if subs:
        return [(os.path.basename(d), d) for d in subs]
    if not path or path == ".":
        latest = None
        for meta in glob.glob(os.path.join(PROJECT, "recordings", "**", "meta.json"), recursive=True):
            if not latest or os.path.getmtime(meta) > os.path.getmtime(latest):
                latest = meta
        if latest:
            return [(os.path.basename(os.path.dirname(latest)), os.path.dirname(latest))]
    raise SystemExit("%s 里没有 meta.json，也没有 snap_0N —— 不是抓拍目录。" % path)


def load_snaps(snaps):
    raws, ths, tags = [], [], []
    for label, d in snaps:
        rows = list(csv.DictReader(open(os.path.join(d, "frames.csv"), encoding="utf-8")))
        raw = open(os.path.join(d, "gray.bin"), "rb").read()
        for r in rows:
            off, ln = int(r["raw_off"]), int(r["raw_len"])
            raws.append(raw[off:off + ln])
            ths.append(int(r["th"]))
            tags.append("%s/f%s" % (label, r["i"]))
    return raws, ths, tags


def run(exe, tmp, raws, ths, force_th=0):
    fb = os.path.join(tmp, "frames.bin")
    with open(fb, "wb") as f:
        f.write(b"".join(raws))
    cmd = [exe, fb, str(len(raws)), "--reset", "4"] + [str(t) for t in ths]
    if force_th:
        cmd += ["--th", str(force_th)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if 0 != r.returncode:
        raise SystemExit("运行失败：%s" % (r.stderr[-800:] or r.returncode))
    hdr, rows = {}, {}
    for line in r.stdout.splitlines():
        if line.startswith("#F,"):
            d = line.split(",")[1:]
            hdr[int(d[0])] = dict(valid=int(d[1]), state=int(d[2]), th=int(d[3]), vr=int(d[4]), lr=int(d[5]),
                                  near=int(d[6]), far=int(d[7]), en=int(d[8]), em=int(d[9]), ef=int(d[10]),
                                  err=int(d[11]), errn=int(d[12]), wp=int(d[13]), fork=int(d[14]),
                                  fork_rows=int(d[15]), route=int(d[16]), bend=int(d[17]))
        elif line.startswith("#FORK,"):
            d = line.split(",")[1:]
            hdr[int(d[0])].update(fork_state=int(d[1]), fork_track=int(d[2]), fork_score=int(d[3]))
        elif line and not line.startswith("frame"):
            p = line.split(",")
            rows.setdefault(int(p[0]), {})[int(p[1])] = dict(y=int(p[2]), left=int(p[3]), right=int(p[4]),
                                                            center=int(p[5]), width=int(p[6]), flag=int(p[7]),
                                                            cand=int(p[8]), c0=(int(p[9]), int(p[10])),
                                                            c1=(int(p[11]), int(p[12])))
    return hdr, rows


def summary(hdr, tags):
    print("帧             有效行 丢线 阈值  近/中/远          err_norm  岔口行  状态")
    for i, t in enumerate(tags):
        h = hdr.get(i)
        if not h:
            continue
        mid = CENTER + h["em"]
        print("%-16s %3d %4d %4d  %3d/%3d/%3d   %+6d   %2d      %d"
              % (t, h["vr"], h["lr"], h["th"], h["near"], mid, h["far"],
                 h["errn"], h["fork_rows"], h["state"]))
    print("\n说明：err_norm > 0 = 中线在图像中心右边（车要往右打），< 0 = 往左。"
          "近/中/远是三条采样行的中线列（图像中心是 94）。")


def dump_rows(rows, tags, lo, hi, csv_path=None):
    out = []
    for i, t in enumerate(tags):
        if i not in rows:
            continue
        out.append("== %s ==" % t)
        out.append(" row   y | left right width flag cand | cand0        cand1        | center")
        for j in range(lo, hi + 1):
            d = rows[i].get(j)
            if not d:
                continue
            out.append("%4d %3d | %3d %5d %5d %2d %d | %-12s %-12s | %3d"
                       % (j, d["y"], d["left"], d["right"], d["width"], d["flag"], d["cand"],
                          d["c0"], d["c1"], d["center"]))
    text = "\n".join(out)
    if csv_path:
        with open(csv_path, "w", encoding="utf-8", newline="") as f:
            w = csv.writer(f)
            w.writerow(["frame", "tag", "row", "y", "left", "right", "width", "flag", "cand",
                        "c0l", "c0r", "c1l", "c1r", "center"])
            for i, t in enumerate(tags):
                for j in sorted(rows.get(i, {})):
                    d = rows[i][j]
                    w.writerow([i, t, j, d["y"], d["left"], d["right"], d["width"], d["flag"],
                                d["cand"], d["c0"][0], d["c0"][1], d["c1"][0], d["c1"][1], d["center"]])
        print("CSV → %s" % os.path.abspath(csv_path))
    return text


def main():
    ap = argparse.ArgumentParser(description="用真 car_image.c 跑实拍帧，逐行诊断识别结果")
    ap.add_argument("session", nargs="?", default=None, help="抓拍目录 / 含 snap_0N 的目录（默认最新一次）")
    ap.add_argument("--rows", default=None, help="逐行 dump：'40:59' 或 'all'")
    ap.add_argument("--csv", default=None, help="逐行数据存成 CSV")
    ap.add_argument("--define", action="append", default=[], help="临时改一个开关，如 CAR_IMG_ERR_SKIP_LOST=1")
    ap.add_argument("--th", type=int, default=0, help="强制阈值（等价于车上按键3 手动阈值），如 --th 58")
    a = ap.parse_args()

    snaps = snapshots(a.session)
    raws, ths, tags = load_snaps(snaps)
    tmp = tempfile.mkdtemp(prefix="vision_xcheck_")
    try:
        exe = build(tmp, a.define)
        print("编译好：%s（%d 帧）\n" % (os.path.basename(exe), len(raws)))
        hdr, rows = run(exe, tmp, raws, ths, a.th)
        summary(hdr, tags)
        if a.rows or a.csv:
            if a.rows and ":" in a.rows:
                lo, hi = (int(v) for v in a.rows.split(":"))
            elif a.rows == "all" or a.csv:
                lo, hi = 0, SCAN_ROWS - 1
            else:
                lo, hi = 0, SCAN_ROWS - 1
            print()
            print(dump_rows(rows, tags, lo, hi, a.csv))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
