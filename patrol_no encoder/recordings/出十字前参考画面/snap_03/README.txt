TC264 串口灰度图 —— 数据目录说明
=====================================
这是「看图工具」存下来的一批画面，不依赖原脚本就能分析。

目录长相（都在 <工程>\recordings\ 下，看前缀就知道是哪种）
------------------------------------------------------------
recordings\拍照_<时间>_<串口>_<波特率>\     ← 拍照：一次看图会话里按的所有张
        snap_01\  snap_02\  …              每按一次空格 = 一个 snap_0N 子目录
recordings\录像_<时间>_<串口>_<波特率>\     ← 录像：开了「连续录」时，一次运行的每帧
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
    python tools\gray_analyze.py <本目录>                 查看摘要与逐帧统计
    python tools\gray_analyze.py <本目录> --sheet 总览.png   生成缩略图总览
    python tools\gray_analyze.py <本目录> --frame 42 --png 第42帧.png --scale 4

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
