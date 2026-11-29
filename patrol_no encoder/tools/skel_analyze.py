#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把录下来的实拍帧丢进「火烧法」跑一遍 —— 看清楚十字/环岛这类地方固件到底看见了什么

    python skel_analyze.py                                   # recordings\\实拍视觉参考 下所有场景
    python skel_analyze.py "recordings\\实拍视觉参考\\十字环（正）"
    python skel_analyze.py "recordings\\实拍视觉参考\\十字环（正）" --all           # 4 帧全跑（默认只跑按键那帧）
    python skel_analyze.py "recordings\\实拍视觉参考\\十字环（正）" --frame 0 --scale 8
    python skel_analyze.py --selftest                        # 拿固件 tests/skeleton_suite.c 的合成用例验证本移植

为什么要这个工具
    车上的火烧法（user/car_skeleton.c，跑在 CPU1，只在停车时算）屏上是 126×80 缩图、
    紫色 1 像素线，十字/岔口到底烧成了什么样，屏上根本看不清，也没法逐行对数。
    这里把**同一套算法**在 PC 上逐像素重放一遍，输出放大彩图 + 逐行统计：
        洋红 = 骨架（火烧到熄灭的点）
        青   = 逐行跟踪出来的中线（car_skel.row_center）
        黄   = 岔口结合点：同一行「另一股」骨架离中线 <= CAR_SKEL_ALT_MARK_MAX 的位置
               （car_skel.alt_center）：十字的横向臂、环岛的另一侧
        蓝   = 图像中心列 CAR_IMG_CENTER=94
        橙   = 近/中/远三条采样行的中线点

与固件的对应关系（改固件里的开关，这里跟着改，别各说各话）
    car_skeleton.h 里的默认值全部照抄：
        CAR_SKEL_TH_MODE=1     大津法，隔 2 点采样，限幅 30..200
        CAR_SKEL_WHITE_MAX=255 过曝也算路面
        CAR_SKEL_DENOISE=1 / DENOISE_MIN=1   只删完全孤立的点
        CAR_SKEL_GAP_MAX=3     横竖各补 <=3 像素的暗缝
        CAR_SKEL_METHOD=0      Zhang-Suen，最多 120 轮
        最外一圈不参与细化（烧完再丢掉）—— 这条不做就会在画面底下留一条横杠
        逐行跟踪：从车头往上，每行取「中心离上一行最近」的那一段
    gray_analyze.py 负责"这帧亮不亮"，本工具负责"这帧烧出来长什么样"。

纯标准库（不需要 numpy/PIL），和 tools/ 其它脚本一样。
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
DEFAULT_ROOT = os.path.join(PROJECT, "recordings", "实拍视觉参考")
OUT_ROOT = os.path.join(PROJECT, "recordings", "火烧法_分析")

# ---------------------------------------------------------------- 固件参数（car_skeleton.h）
W = 188                     # CAR_IMG_W
H = 120                     # CAR_IMG_H
CENTER = W // 2             # CAR_IMG_CENTER = 94
STRIDE = W + 2              # CAR_SKEL_STRIDE：左右各留 1 列背景，省掉细化时的越界判断
ROWS = H                    # CAR_SKEL_ROWS（ROW_TOP=0，全图）
TH_MIN, TH_MAX = 30, 200    # CAR_SKEL_TH_MIN / TH_MAX
WHITE_MAX = 255            # CAR_SKEL_WHITE_MAX
DENOISE_MIN = 1             # CAR_SKEL_DENOISE_MIN
GAP_MAX = 3                 # CAR_SKEL_GAP_MAX
MAX_ITER = 120              # CAR_SKEL_MAX_ITER
ALT_MARK_MAX = 12           # CAR_SKEL_ALT_MARK_MAX：屏上把「另一股」标黄的门限（岔口结合点）
ROW_NEAR, ROW_MID, ROW_FAR = ROWS - 6, ROWS * 56 // 100, 4
W_NEAR, W_MID, W_FAR = 2, 3, 5
NONE = 0xFF                 # CAR_SKEL_NONE

# ---------------------------------------------------------------- 对比用的 car_image 参数
IMG_WHITE_MAX = 220         # CAR_IMG_WHITE_MAX
IMG_ROAD_MIN_LEN = 12       # CAR_IMG_ROAD_MIN_LEN
IMG_JUMP_MAX = 40           # CAR_IMG_JUMP_MAX
IMG_EDGE_JUMP = 6           # CAR_IMG_EDGE_JUMP
SCAN_STEP = 2               # CAR_IMG_SCAN_STEP


# ================================================================= 数据读取（同 gray_analyze.py）
def load(session):
    with open(os.path.join(session, "meta.json"), encoding="utf-8") as f:
        meta = json.load(f)
    rows = []
    with open(os.path.join(session, "frames.csv"), encoding="utf-8") as f:
        for r in csv.DictReader(f):
            for k in ("i", "seq", "w", "h", "th", "raw_off", "raw_len"):
                r[k] = int(r[k])
            for k in ("t_s", "mean"):
                r[k] = float(r[k])
            rows.append(r)
    raw = open(os.path.join(session, "gray.bin"), "rb").read()
    return meta, rows, raw


def pick_session(path):
    """允许传场景目录，也允许传 recordings\\实拍视觉参考（那就逐个场景跑）。"""
    path = os.path.abspath(path)
    if os.path.isfile(os.path.join(path, "meta.json")):
        return [path]
    out = sorted(d for d in glob.glob(os.path.join(path, "*"))
                 if os.path.isfile(os.path.join(d, "meta.json")))
    if not out:
        raise SystemExit("%s 里没有 meta.json —— 不是拍照/录像目录。" % path)
    return out


# ================================================================= 一、大津法（隔 2 点采样）
def otsu(gray):
    hist = [0] * 256
    total = 0
    sum_all = 0
    for y in range(0, ROWS, 2):
        base = y * W
        for x in range(0, W, 2):
            v = gray[base + x]
            hist[v] += 1
            total += 1
            sum_all += v
    if not total:
        return TH_MIN
    w_bg = 0
    sum_bg = 0
    best = 0.0
    best_th = TH_MIN
    for k in range(256):
        w_bg += hist[k]
        if not w_bg:
            continue
        sum_bg += k * hist[k]
        w_fg = total - w_bg
        if not w_fg:
            break
        d = sum_bg // w_bg - (sum_all - sum_bg) // w_fg
        v = float(w_bg) * float(w_fg) * float(d) * float(d)
        if v > best:
            best = v
            best_th = k
    return max(TH_MIN, min(TH_MAX, best_th))


# ================================================================= 二、点火：二值 → 去孤立点 → 补暗缝
def ignite(gray, th):
    """返回 (带边框的掩码, 外接矩形)。掩码每行 STRIDE 字节，ROI 第 y 行第 x 列 = mask[(y+1)*STRIDE+x+1]。"""
    mask = bytearray(STRIDE * (ROWS + 2))
    for y in range(ROWS):
        base = y * W
        md = (y + 1) * STRIDE
        for x in range(W):
            g = gray[base + x]
            if g > th and g <= WHITE_MAX:
                mask[md + x + 1] = 1

    # 去孤立点：8 邻域路面不足 DENOISE_MIN 个就删（默认只删完全孤立的点）
    for y in range(ROWS):
        up = y * STRIDE
        md = (y + 1) * STRIDE
        dn = (y + 2) * STRIDE
        for x in range(1, W + 1):
            if not mask[md + x]:
                continue
            n = (mask[up + x - 1] + mask[up + x] + mask[up + x + 1] +
                 mask[md + x - 1] + mask[md + x + 1] +
                 mask[dn + x - 1] + mask[dn + x] + mask[dn + x + 1])
            if n < DENOISE_MIN:
                mask[md + x] = 0

    # 横向补暗缝
    for y in range(ROWS):
        md = (y + 1) * STRIDE
        x = 1
        while x <= W:
            if mask[md + x]:
                x += 1
                continue
            s = x
            while x <= W and not mask[md + x]:
                x += 1
            gap = x - s
            if s > 1 and x <= W and gap <= GAP_MAX and mask[md + s - 1] and mask[md + x]:
                for k in range(s, x):
                    mask[md + k] = 1

    # 竖向补暗缝（横影子会把路面切成上下两截）
    for x in range(1, W + 1):
        y = 1
        while y <= ROWS:
            if mask[y * STRIDE + x]:
                y += 1
                continue
            s = y
            while y <= ROWS and not mask[y * STRIDE + x]:
                y += 1
            gap = y - s
            if s > 1 and y <= ROWS and gap <= GAP_MAX and \
                    mask[(s - 1) * STRIDE + x] and mask[y * STRIDE + x]:
                for k in range(s, y):
                    mask[k * STRIDE + x] = 1

    y0, x0, y1, x1 = ROWS, W, 0, 0
    for y in range(ROWS):
        md = (y + 1) * STRIDE
        for x in range(W):
            if mask[md + x + 1]:
                if y < y0:
                    y0 = y
                if y > y1:
                    y1 = y
                if x < x0:
                    x0 = x
                if x > x1:
                    x1 = x
    return mask, (y0, y1, x0, x1)


# ================================================================= 三、烧：Zhang-Suen 两个子迭代
def _zsub(mask, box, step, del_bits):
    y0, y1, x0, x1 = box
    for i in range(len(del_bits)):          # 对应 C 里的 memset(skel_del, 0, ...)：每一遍都要重清
        del_bits[i] = 0
    y_lo = y0 if y0 > 1 else 1
    y_hi = y1 if y1 < ROWS - 2 else ROWS - 2
    x_lo = (x0 + 1) if (x0 + 1) > 2 else 2
    x_hi = (x1 + 1) if (x1 + 1) < W - 1 else W - 1
    if y_lo > y_hi or x_lo > x_hi:
        return 0
    n = 0
    for y in range(y_lo, y_hi + 1):
        up = y * STRIDE
        md = (y + 1) * STRIDE
        dn = (y + 2) * STRIDE
        row_del = y * W
        for x in range(x_lo, x_hi + 1):
            if not mask[md + x]:
                continue
            p2 = mask[up + x]           # 上
            p3 = mask[up + x + 1]       # 右上
            p4 = mask[md + x + 1]       # 右
            p5 = mask[dn + x + 1]       # 右下
            p6 = mask[dn + x]           # 下
            p7 = mask[dn + x - 1]       # 左下
            p8 = mask[md + x - 1]       # 左
            p9 = mask[up + x - 1]       # 左上
            b = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9
            if b < 2 or b > 6:
                continue                # 端点 / 孤点 / 内部点
            a = ((not p2) and p3) + ((not p3) and p4) + ((not p4) and p5) + ((not p5) and p6)
            a += ((not p6) and p7) + ((not p7) and p8) + ((not p8) and p9) + ((not p9) and p2)
            if a != 1:
                continue
            if step == 0:
                if p2 and p4 and p6:
                    continue
                if p4 and p6 and p8:
                    continue
            else:
                if p2 and p4 and p8:
                    continue
                if p2 and p6 and p8:
                    continue
            i = row_del + (x - 1)
            del_bits[i >> 3] |= 1 << (i & 7)
            n += 1
    if not n:
        return 0
    for y in range(y_lo, y_hi + 1):
        md = (y + 1) * STRIDE
        row_del = y * W
        for x in range(x_lo, x_hi + 1):
            i = row_del + (x - 1)
            if del_bits[i >> 3] & (1 << (i & 7)):
                mask[md + x] = 0
    return n


def drop_border(mask):
    """保护用的一圈不能算骨架 —— 不清掉，画面底边那条横杠 + 中线就成了屏上的「十字」。"""
    for x in range(1, W + 1):
        mask[1 * STRIDE + x] = 0
        mask[ROWS * STRIDE + x] = 0
    for y in range(1, ROWS + 1):
        mask[y * STRIDE + 1] = 0
        mask[y * STRIDE + W] = 0


# ================================================================= 四、逐行跟踪 + 三条采样行
def track(mask):
    """从车头往上：每行可能有好几段（岔口就是两股），取中心离上一行最近的那一段。
    返回 (px, row_center[], row_segments[y] = [(start, end, center), ...], alt_center[], forks)。
    alt_center[y] = 这一行「另一股」的中心（十字的横向臂 / 环的另一侧），没有就是 NONE。"""
    ref = CENTER
    px = 0
    forks = 0
    row_center = [NONE] * ROWS
    alt_center = [NONE] * ROWS
    segments = []
    for y in range(ROWS - 1, -1, -1):
        md = (y + 1) * STRIDE
        best = -1
        best_dist = 0x7FFF
        alt = -1
        alt_dist = 0x7FFF
        segs = []
        x = 0
        while x < W:
            while x < W and not mask[md + x + 1]:
                x += 1
            if x >= W:
                break
            s = x
            while x < W and mask[md + x + 1]:
                px += 1
                x += 1
            c = (s + x - 1) // 2
            segs.append((s, x - 1, c))
            dist = c - ref if c > ref else ref - c
            if dist < best_dist:
                alt = best                       # 原来的最近股降级成次近股
                alt_dist = best_dist
                best_dist = dist
                best = c
            elif dist < alt_dist:
                alt_dist = dist
                alt = c
        segments.append(segs)
        if best < 0:
            row_center[y] = NONE
            alt_center[y] = NONE
        else:
            row_center[y] = best
            ref = best
            if alt >= 0:
                alt_center[y] = alt
                forks = min(255, forks + 1)
    segments.reverse()                  # 变回 y=0 在最远
    return px, row_center, segments, alt_center, forks


def metrics(row_center):
    c_near, c_mid, c_far = row_center[ROW_NEAR], row_center[ROW_MID], row_center[ROW_FAR]
    if c_near == NONE:
        c_near = c_mid if c_mid != NONE else c_far
    if c_mid == NONE:
        c_mid = c_near
    if c_far == NONE:
        c_far = c_mid
    err = 0
    if c_near != NONE:
        err = (c_near - CENTER) * W_NEAR + (c_mid - CENTER) * W_MID + (c_far - CENTER) * W_FAR
        err = int(err / (W_NEAR + W_MID + W_FAR))       # C 的整数除法向零截断
        err = int(err * 1000 / CENTER)                  # 这里也不能用 //：负数会向下取整，和 C 差 1
        err = max(-1000, min(1000, err))
    return c_near, c_mid, c_far, err


# ================================================================= 五、逐行几何（十字/岔口在哪一行分开的）
def row_geometry(binary_rows):
    """binary_rows[y] 里 1 = 路面（已跨缝）。返回每行 (最左, 最右, 路面像素数)。"""
    spans = []
    for y in range(ROWS):
        row = binary_rows[y]
        lo = hi = -1
        cnt = 0
        for x in range(W):
            if row[x]:
                if lo < 0:
                    lo = x
                hi = x
                cnt += 1
        spans.append((lo, hi, cnt))
    return spans


def row_center_simple(binary_rows, th):
    """car_image 单线模式的**简化版**行中线：每 2 行扫一次，取最长的一段白路面（>=12 像素、
    最多跨 1 个暗点），中心离上一行超过 40 就不跟。不是固件那套 fork 跟踪的全貌，
    只用来给"老算法在十字这儿会飘到哪"一个数量级参考。"""
    centers = {}
    ref = CENTER
    for y in range(ROWS - 1, -1, -SCAN_STEP):
        row = binary_rows[y]
        segs = []
        x = 0
        while x < W:
            while x < W and not row[x]:
                x += 1
            if x >= W:
                break
            s = x
            gap = 0
            while x < W:
                if row[x]:
                    gap = 0
                    x += 1
                elif gap < 1 and (x + 1) < W and row[x + 1]:
                    gap += 1
                    x += 1
                else:
                    break
            e = x - 1
            if e - s + 1 >= IMG_ROAD_MIN_LEN:
                segs.append((s, e, (s + e) // 2))
        if not segs:
            centers[y] = NONE
            continue
        best = min(segs, key=lambda t: abs(t[2] - ref))
        if abs(best[2] - ref) > IMG_JUMP_MAX:
            centers[y] = NONE
            continue
        centers[y] = best[2]
        ref = best[2]
    return centers


# ================================================================= 六、出一帧
def analyze_frame(gray, fw_th):
    th = otsu(gray)
    mask, box = ignite(gray, th)

    # 二值结果留一份（烧完就没了）
    binary_rows = []
    for y in range(ROWS):
        md = (y + 1) * STRIDE
        binary_rows.append(bytes(mask[md + 1:md + 1 + W]))

    skel = bytearray(mask)
    rounds = 0
    del_bits = bytearray((ROWS * W + 7) // 8)
    while rounds < MAX_ITER:
        rounds += 1
        if _zsub(skel, box, 0, del_bits) + _zsub(skel, box, 1, del_bits) == 0:
            break
    drop_border(skel)

    px, row_center, segments, alt_center, forks = track(skel)
    c_near, c_mid, c_far, err = metrics(row_center)

    spans = row_geometry(binary_rows)
    simple = row_center_simple(binary_rows, fw_th)

    # 岔口行：这一行骨架有两段以上（十字中央一定有一横段穿过中线，这时就 ≥2 段）
    fork_rows = [y for y in range(ROWS) if len(segments[y]) >= 2]
    # 跟踪跳行：相邻两行中线一次挪 > 4（固件 CAR_IMG_CENTER_SLEW 的量级），十字选错股就会这样
    jumps = []
    last = None
    for y in range(ROWS - 1, -1, -1):
        c = row_center[y]
        if c == NONE:
            continue
        if last is not None and abs(c - last) > 4:
            jumps.append((y, last, c))
        last = c
    # 路宽突跳：相邻两次扫描行之间路宽差 > 6（CAR_IMG_EDGE_JUMP 判"支路并入"用的就是这个）
    width_jumps = []
    prev = None
    for y in range(ROWS - 1, -1, -SCAN_STEP):
        wdt = spans[y][2]
        if prev is not None:
            prev_y, prev_w = prev
            if abs(wdt - prev_w) > IMG_EDGE_JUMP:
                width_jumps.append((y, prev_w, wdt))
        prev = (y, wdt)

    return {
        "th": th, "fw_th": fw_th, "rounds": rounds, "px": px,
        "near": c_near, "mid": c_mid, "far": c_far, "err": err,
        "fork_rows": fork_rows, "segments": segments, "jumps": jumps,
        "width_jumps": width_jumps, "spans": spans,
        "row_center": row_center, "alt_center": alt_center, "forks": forks, "simple": simple,
        "road_px": sum(s[2] for s in spans),
        "skel": skel, "binary_rows": binary_rows,
    }


# ================================================================= 七、出图（纯标准库 PNG）
def write_png_rgb(path, w, h, rgb):
    raw = bytearray()
    for y in range(h):
        raw.append(0)
        raw += rgb[y * w * 3:(y + 1) * w * 3]

    def chunk(tag, payload):
        body = tag + payload
        return (len(payload).to_bytes(4, "big") + body +
                (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "big"))

    blob = (b"\x89PNG\r\n\x1a\n" +
            chunk(b"IHDR", w.to_bytes(4, "big") + h.to_bytes(4, "big") +
                  bytes([8, 2, 0, 0, 0])) +
            chunk(b"IDAT", zlib.compress(bytes(raw), 6)) +
            chunk(b"IEND", b""))
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "wb") as f:
        f.write(blob)
    return path


def render(gray, res, scale, crop=None):
    """彩色叠图：原图压暗 → 路面染深青 → 中心列蓝 → 岔口行黄刻度 → 骨架洋红 → 中线青 → 采样行橙。
    crop=(y0, y1) 只画这几行（贴车头那段看不清十字时用它放大局部）。"""
    y0, y1 = crop if crop else (0, ROWS - 1)
    y0 = max(0, min(y0, ROWS - 1))
    y1 = max(y0, min(y1, ROWS - 1))
    hh = y1 - y0 + 1
    fgset = [[False] * W for _ in range(ROWS)]
    sklset = [[False] * W for _ in range(ROWS)]
    for y in range(ROWS):
        md = (y + 1) * STRIDE
        row = res["binary_rows"][y]
        for x in range(W):
            fgset[y][x] = bool(row[x])
            sklset[y][x] = bool(res["skel"][md + x + 1])

    objs = bytearray(W * hh * 3)
    for yy, y in enumerate(range(y0, y1 + 1)):
        c = res["row_center"][y]
        for x in range(W):
            i = yy * W + x
            v = gray[y * W + x] // 3
            col = (v, v, v)
            if fgset[y][x]:
                col = (v, min(255, v + 45), min(255, v + 70))
            if x == CENTER and (y // 4) % 2 == 0:
                col = (90, 90, 255)
            if sklset[y][x]:
                col = (255, 0, 255)
            if c != NONE and x == c:
                col = (255, 140, 0) if y in (ROW_NEAR, ROW_MID, ROW_FAR) else (0, 255, 255)
            a = res["alt_center"][y]
            if a != NONE and c != NONE and abs(a - c) <= ALT_MARK_MAX and x == a:
                col = (255, 255, 0)          # 岔口结合点：另一股在这儿（十字横向臂 / 环的另一侧）
            objs[i * 3:i * 3 + 3] = bytes(col)

    # 最近邻放大
    k = max(1, int(scale))
    ow, oh = W * k, hh * k
    out = bytearray(ow * oh * 3)
    for yy in range(hh):
        rowbits = objs[yy * W * 3:(yy + 1) * W * 3]
        big = bytearray()
        for x in range(W):
            big += rowbits[x * 3:x * 3 + 3] * k
        for dy in range(k):
            o = (yy * k + dy) * ow * 3
            out[o:o + len(big)] = big
    return ow, oh, out


DIS_W, DIS_H = 126, 80      # 车上 1.8 寸屏的图像区（CAM_IMG_DIS_W/H）


def render_screen(res, scale):
    """模拟车上屏上看到的样子，配色与 cpu0_main.c 的 cam_draw_overlay 一致：
    二值底图（白=路面） + 洋红骨架（按屏幕像素块取或） + 青中线 + 黄岔口结合点 + 蓝中心列。"""
    img = [[(0, 0, 0)] * DIS_W for _ in range(DIS_H)]
    for sy in range(DIS_H):
        y = sy * ROWS // DIS_H
        for sx in range(DIS_W):
            if res["binary_rows"][y][sx * W // DIS_W]:
                img[sy][sx] = (255, 255, 255)
    for sy in range(DIS_H):
        y0 = sy * ROWS // DIS_H
        y1 = max(y0 + 1, (sy + 1) * ROWS // DIS_H)
        for sx in range(DIS_W):
            x0 = sx * W // DIS_W
            x1 = max(x0 + 1, (sx + 1) * W // DIS_W)
            hit = any(res["skel"][(ry + 1) * STRIDE + rx + 1]
                      for ry in range(y0, min(y1, ROWS)) for rx in range(x0, min(x1, W)))
            if hit:
                img[sy][sx] = (255, 0, 255)
    for sy in range(DIS_H):
        ry = sy * ROWS // DIS_H
        c = res["row_center"][ry]
        if c != NONE:
            img[sy][c * DIS_W // W] = (0, 255, 255)
        a = res["alt_center"][ry]
        if a != NONE and c != NONE and abs(a - c) <= ALT_MARK_MAX:
            img[sy][a * DIS_W // W] = (255, 255, 0)
    for sy in range(0, DIS_H, 4):
        img[sy][CENTER * DIS_W // W] = (80, 80, 255)

    k = max(1, int(scale))
    out = bytearray(DIS_W * k * DIS_H * k * 3)
    for sy in range(DIS_H):
        for dy in range(k):
            o = ((sy * k + dy) * DIS_W * k) * 3
            for sx in range(DIS_W):
                out[o + sx * k * 3: o + sx * k * 3 + 3 * k] = bytes(img[sy][sx]) * k
    return DIS_W * k, DIS_H * k, out


def tile(images, cols, gap=6, bg=(20, 20, 20)):
    w, h = images[0][0], images[0][1]
    rows = (len(images) + cols - 1) // cols
    tw = cols * w + (cols + 1) * gap
    th = rows * h + (rows + 1) * gap
    out = bytearray(bytes(bg) * (tw * th))
    for idx, (iw, ih, data) in enumerate(images):
        r, c = divmod(idx, cols)
        ox = gap + c * (w + gap)
        oy = gap + r * (h + gap)
        for y in range(ih):
            src = data[y * iw * 3:(y + 1) * iw * 3]
            o = ((oy + y) * tw + ox) * 3
            out[o:o + len(src)] = src
    return tw, th, out


# ================================================================= 八、自检（固件 tests/skeleton_suite.c 的合成用例）
def selftest():
    def make_road(center, top_half, bot_half):
        g = bytearray(W * H)
        for y in range(H):
            half = top_half + (bot_half - top_half) * y // (H - 1)
            for x in range(center - half, center + half + 1):
                if 0 <= x < W:
                    g[y * W + x] = 200
        return g

    def run(g):
        # 自检时用固定 TH=100（等价于 CAR_SKEL_TH_MODE=0），才能和 C 用例对上
        mask, box = ignite(g, 100)
        sk = bytearray(mask)
        rounds = 0
        db = bytearray((ROWS * W + 7) // 8)
        while rounds < MAX_ITER:
            rounds += 1
            if _zsub(sk, box, 0, db) + _zsub(sk, box, 1, db) == 0:
                break
        drop_border(sk)
        px, rc, _segs, _alt, _forks = track(sk)
        return px, rounds, rc, metrics(rc)

    fails = []

    def check(name, ok, detail=""):
        print("  %-28s %s %s" % (name, "PASS" if ok else "FAIL", detail))
        if not ok:
            fails.append(name)

    g = make_road(CENTER, 34, 52)
    px, rounds, rc, (cn, cm, cf, err) = run(g)
    road_px = sum(1 for v in g if v)
    check("直道 px>0", px > 0, "px=%d rounds=%d" % (px, rounds))
    check("骨架 < 路面/5", px * 5 < road_px, "%d vs road %d" % (px, road_px))
    check("三行都贴着中心", all(v != NONE and abs(v - CENTER) < 8 for v in (cn, cm, cf)),
          "near=%d mid=%d far=%d" % (cn, cm, cf))
    check("|err|<80", -80 < err < 80, "err=%d" % err)

    px, _r, rc, (cn, cm, cf, err) = run(make_road(CENTER + 24, 34, 52))
    check("右移 24 → err>150", err > 150, "err=%d" % err)
    px, _r, rc, (cn, cm, cf, err) = run(make_road(CENTER - 24, 34, 52))
    check("左移 24 → err<-150", err < -150, "err=%d" % err)

    blank = bytearray(W * H)
    mask, box = ignite(blank, 100)
    sk = bytearray(mask)
    db = bytearray((ROWS * W + 7) // 8)
    for _ in range(MAX_ITER):
        if _zsub(sk, box, 0, db) + _zsub(sk, box, 1, db) == 0:
            break
    drop_border(sk)
    px, rc, _s, _a, _f = track(sk)
    check("空图 px=0", px == 0, "px=%d" % px)

    noise = bytearray(W * H)
    for i in range(40):
        noise[((i * 7) % H) * W + ((i * 13) % W)] = 240
    mask, box = ignite(noise, 100)
    sk = bytearray(mask)
    db = bytearray((ROWS * W + 7) // 8)
    for _ in range(MAX_ITER):
        if _zsub(sk, box, 0, db) + _zsub(sk, box, 1, db) == 0:
            break
    drop_border(sk)
    px, rc, _s, _a, _f = track(sk)
    check("孤立噪点 px=0", px == 0, "px=%d" % px)

    print("\n%s" % ("自检全部通过（移植与 car_skeleton.c 的合成用例一致）" if not fails
                    else "有 %d 项没过：%s" % (len(fails), ", ".join(fails))))
    return 0 if not fails else 1


# ================================================================= 九、报告
def row_ranges(rows):
    if not rows:
        return "无"
    out = []
    s = p = rows[0]
    for y in rows[1:]:
        if y == p + 1:
            p = y
            continue
        out.append((s, p))
        s = p = y
    out.append((s, p))
    return "、".join("y%d" % a if a == b else "y%d~%d" % (a, b) for a, b in out)


def run_scene(session, args, report):
    meta, rows, raw = load(session)
    name = os.path.basename(os.path.normpath(session))
    if args.frame is not None:
        want = [max(0, min(args.frame, len(rows) - 1))]
    elif args.all:
        want = range(len(rows))
    else:
        want = [len(rows) - 1]
    out_dir = os.path.join(args.out or OUT_ROOT, name.replace("（", "_").replace("）", "_"))
    imgs = []
    report.append("\n## %s\n" % name)
    report.append("| 帧 | seq | 固件TH | 骨架TH(大津) | 路面px | 骨架px | 轮数 | 近/中/远 | err_norm | 多股行(fork) | 跟踪跳行 |")
    report.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for i in want:
        r = rows[i]
        gray = raw[r["raw_off"]:r["raw_off"] + r["raw_len"]]
        res = analyze_frame(gray, r["th"])
        crop = None
        if args.crop:
            crop = tuple(int(v) for v in args.crop.replace(":", ",").split(","))
        ow, oh, data = render(gray, res, args.scale, crop)
        tag = "frame%02d_seq%d" % (i, r["seq"])
        if crop:
            tag += "_y%d-%d" % (crop[0], crop[1])
        p = write_png_rgb(os.path.join(out_dir, tag + ".png"), ow, oh, data)
        if args.screen:
            sw, sh, sdata = render_screen(res, args.screen)
            p2 = write_png_rgb(os.path.join(out_dir, tag + "_screen.png"), sw, sh, sdata)
            print("    屏上模拟 → %s" % p2)
        imgs.append((ow, oh, data))
        report.append("| %d | %d | %d | %d | %d | %d | %d | %d/%d/%d | %+d | %d(%d) | %d |" % (
            i, r["seq"], r["th"], res["th"], res["road_px"], res["px"], res["rounds"],
            res["near"], res["mid"], res["far"], res["err"],
            len(res["fork_rows"]), res["forks"], len(res["jumps"])))
        print("%s 帧%d(seq=%d)  TH固件=%d 骨架大津=%d  路面=%dpx 骨架=%dpx %d轮  "
              "近/中/远=%d/%d/%d err=%+d  多股行=%d(alt %d)  跳行=%d  → %s"
              % (name, i, r["seq"], r["th"], res["th"], res["road_px"], res["px"],
                 res["rounds"], res["near"], res["mid"], res["far"], res["err"],
                 len(res["fork_rows"]), res["forks"], len(res["jumps"]), p))
        report.append("- 帧 %d：多股行 %s；跟踪跳行 %s；路宽突跳 %s" % (
            i, row_ranges(res["fork_rows"]), row_ranges([j[0] for j in res["jumps"]]),
            row_ranges([j[0] for j in res["width_jumps"]])))
        big = res["segments"][ROW_MID]
        if len(big) >= 2:
            report.append("  中段 y=%d 的骨架分段：%s（跟踪取 %d）" %
                          (ROW_MID, ", ".join("[%d..%d 中心%d]" % s for s in big), res["mid"]))
        if res["jumps"]:
            report.append("  跳行明细（行, 上一行中心, 本行中心）：%s" %
                          ", ".join("y%d %d→%d" % (y, a, b) for y, a, b in res["jumps"][:12]))
        if res["width_jumps"]:
            report.append("  路宽突跳（行, 上一行宽, 本行宽）：%s" %
                          ", ".join("y%d %d→%d" % (y, a, b) for y, a, b in res["width_jumps"][:12]))
    if len(imgs) > 1:
        tw, th_, data = tile(imgs, cols=min(len(imgs), 4))
        p = write_png_rgb(os.path.join(out_dir, "sheet.png"), tw, th_, data)
        print("  总览 → %s" % p)
        report.append("\n![sheet](%s)\n" % os.path.basename(p))
    else:
        report.append("\n![f](%s)\n" % os.path.basename(
            os.path.join(out_dir, "frame%02d_seq%d.png" % (want[-1], rows[want[-1]]["seq"]))))
    return out_dir


def main():
    ap = argparse.ArgumentParser(description="实拍帧 → 火烧法骨架（PC 端逐像素重放固件算法）")
    ap.add_argument("session", nargs="?", default=DEFAULT_ROOT,
                    help="场景目录 / recordings\\实拍视觉参考（默认整个参考目录）")
    ap.add_argument("--all", action="store_true", help="4 帧全跑（默认只跑按键那一帧）")
    ap.add_argument("--frame", type=int, default=None, help="只跑第 N 帧")
    ap.add_argument("--scale", type=int, default=5, help="放大倍数（默认 5）")
    ap.add_argument("--crop", default=None, help="只画这几行，如 20:100（放大看十字/环岛时用）")
    ap.add_argument("--screen", type=int, default=0, metavar="K",
                    help="再出一张\"模拟车上屏\"的图（126x80 块取或，放大 K 倍），配色与 cpu0_main.c 一致")
    ap.add_argument("--out", default=None, help="输出目录（默认 recordings\\火烧法_分析\\<场景>）")
    ap.add_argument("--report", default=None, help="把统计写成 markdown")
    ap.add_argument("--selftest", action="store_true", help="用固件合成用例验证本移植")
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    sessions = pick_session(args.session)
    report = ["# 火烧法看实拍（%s）\n" % os.path.basename(os.path.normpath(args.session)),
              "洋红=骨架，青=逐行跟踪中线，黄=岔口结合点(另一股离中线<=12px)，蓝=图像中心列 94，橙=近/中/远采样行。\n"
              "骨架 TH 是 car_skeleton 自己按大津法算的（隔 2 点采样、限幅 30..200）；固件 TH 是 car_image 给的那一个。\n"]
    for s in sessions:
        run_scene(s, args, report)

    if args.report:
        os.makedirs(os.path.dirname(os.path.abspath(args.report)), exist_ok=True)
        with open(args.report, "w", encoding="utf-8") as f:
            f.write("\n".join(report) + "\n")
        print("\n报告 → %s" % os.path.abspath(args.report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
