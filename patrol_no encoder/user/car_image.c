/*********************************************************************************************************************
* TC264 智能车 —— 摄像头图像识别（巡线）模块  car_image.c
*
* 一帧图的处理流程（这就是整个"识别"的全部内容）
*   1. 取阈值      大津法自动算一个"黑白分界灰度"，加限幅、加低通
*   2. 逐行二值化  把一行 188 个像素按阈值变成 0/1（1 = 线）
*   3. 找线段      在这一行里找出每一段连续的 1，记下起点、终点、中心
*   4. 定中线      单线模式挑一段；双线模式取最左段和最右段的中点
*   5. 算偏差      近 / 中 / 远 三行的中线减图像中心，加权合成
*   6. 判状态      直道 / 左偏 / 右偏 / 大弯 / 丢线
*
* 为什么从下往上扫（而不是从上往下）
*   图像最下面那几行贴着车头，一定看得见线；越往上越远越容易断。
*   从下往上扫，上面某一行断了就可以拿"下面已经算出来的中线"撑住，
*   这就是最简单的跟踪（逐行连续），比每行各自独立去猜要稳得多。
********************************************************************************************************************/
#include "car_image.h"
#include <string.h>

#pragma section all "cpu0_dsram"
// 下面这些变量只有 CPU0 用，放在 CPU0 的 RAM 里

static uint16 img_threshold  = 0;                                       // 当前阈值（跨帧保持，做低通用）
static uint16 img_manual_th  = 0;                                       // 0 = 自动（大津法）；非 0 = 用这个固定阈值
static uint8  img_last_width = 0;                                       // 上一帧量到的赛道宽度（双线模式补线用）
static uint8  info_white_pct = 0;                                       // 本帧白像素占比（%），写进 info 供遥测

static uint8  img_row_buf[CAR_IMG_W];                                   // 一行的二值化结果：1 = 线
static uint8  img_seg_start[CAR_IMG_SEG_MAX];                           // 本行第 n 段线的起始列
static uint8  img_seg_end  [CAR_IMG_SEG_MAX];                           // 本行第 n 段线的结束列
static uint8  img_seg_center[CAR_IMG_SEG_MAX];                          // 本行第 n 段线的中心列
static uint8  img_seg_count = 0;                                        // 本行找到几段线
#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK && CAR_IMG_ROAD_CONNECTED
static uint8 img_road_reach[CAR_IMG_W];                           // 上一像素行可从车前白路到达的列，188 字节
#endif

/* 边界轨迹：把同一行条边界在相邻扫描行里串成一条，用曲率挑"最柔和"的那条。 */
typedef struct {
    uint8  last;                                                        // 最近一次（最靠车）的中心列
    uint8  start;                                                       // 起始扫描行号（越界时取最靠下的那一行）
    uint8  start_center;                                                // 起始行的中心列，用来跟上一帧比连续性
    uint8  rows;                                                        // 覆盖了多少扫描行
    uint8  start_width;                                                 // 起始行那一段的宽度（多段都贴底时取最宽的）
    uint16 score;                                                       // 相邻扫描行中心偏移量累计（曲率分子）
} img_track_t;

static int8        img_route = 0;                              // 控制层请求的环道侧或出口直道，只选真实连续白路
static uint16      img_entry_count = 0;                         // 入口识别累计次数，不保存控制阶段
static uint8       img_ref_center = CAR_IMG_CENTER;                     // 上一帧的最近中线（选支参考点）
#if CAR_ISLAND_DETECT
#if (CAR_RING_AIM_ENABLE || CAR_RING_AIM_TELEMETRY)
static uint8       img_aim_zone   = 0;                                  // 环岛区剩余帧数（>0 才允许 aim）
#endif
static uint8       img_island_map[CAR_ISLAND_GH * CAR_ISLAND_GW];       // 0=亮 1=暗(未定) 2=暗且与图像边界连通
static uint8       img_island_n = 0;                                    // 本帧岛格数（>=CAR_ISLAND_MIN = 环在眼前）
#endif
static uint8       img_entry_gate = 1;                                  // 旧入环角度门：1 = 放行；默认未启用（由 cpu0_main 设置）
static uint8       img_tr_assign[CAR_IMG_SCAN_ROWS][CAR_FORK_CAND_MAX]; // 每个候选属于哪条轨迹，0xFF = 未归属
static img_track_t img_tr[CAR_FORK_TRACK_MAX];

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     大津法（Otsu）自动阈值
// 参数说明     image        图像首地址，传 &mt9v03x_image[0][0]
// 返回参数     uint16       阈值 0~255
// 逻辑说明
//     把 0~255 每一个灰度都当成"切一刀"，把像素分成"暗的一堆"和"亮的一堆"，
//     然后衡量这两堆分得有多开：
//         类间方差 = 暗堆像素数 x 亮堆像素数 x (暗堆平均灰度 - 亮堆平均灰度)^2
//     哪一刀让这个值最大，哪一刀就是阈值。
//     好处：光线变亮变暗它自己会跟着变，不用每换个场地就手调阈值。
//-------------------------------------------------------------------------------------------------------------------
static uint16 img_otsu_threshold (const uint8 *image)
{
    uint16 hist[256];                                                   // 灰度直方图：每个灰度有多少个像素
    uint32 total   = 0;                                                 // 取样像素总数
    uint32 sum     = 0;                                                 // 所有像素灰度之和
    uint32 sum_b   = 0;                                                 // 暗堆灰度之和
    uint32 w_b     = 0;                                                 // 暗堆像素数
    uint32 w_f;                                                         // 亮堆像素数
    float  mean_b;                                                      // 暗堆平均灰度
    float  mean_f;                                                      // 亮堆平均灰度
    float  diff;
    float  var;
    float  var_max = -1.0f;
    uint16 i;
    uint16 row;
    uint16 col;
    uint16 best    = 128;

    for(i = 0; i < 256; i ++)
    {
        hist[i] = 0;
    }

    // 隔行隔列取样：只统计 1/4 的像素，阈值几乎不变，速度快 4 倍
    for(row = 0; row < CAR_IMG_H; row += 2)
    {
        const uint8 *line = image + (uint32)row * CAR_IMG_W;
        for(col = 0; col < CAR_IMG_W; col += 2)
        {
            hist[line[col]] ++;
            total ++;
        }
    }
    if(0 == total)
    {
        return 128;                                                     // 空图，给个中间值
    }

    for(i = 0; i < 256; i ++)
    {
        sum += (uint32)i * hist[i];
    }

    for(i = 0; i < 256; i ++)
    {
        w_b += hist[i];                                                 // 灰度 <= i 的都归到暗堆
        if(0 == w_b)
        {
            continue;                                                   // 暗堆是空的，算不了方差
        }
        w_f = total - w_b;                                              // 剩下的归亮堆
        if(0 == w_f)
        {
            break;                                                      // 亮堆空了，后面不用看了
        }
        sum_b += (uint32)i * hist[i];
        mean_b = (float)sum_b / (float)w_b;
        mean_f = (float)(sum - sum_b) / (float)w_f;
        diff   = mean_b - mean_f;
        var    = (float)w_b * (float)w_f * diff * diff;
        if(var > var_max)
        {
            var_max = var;
            best    = i;
        }
    }
    return best;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     更新本帧阈值：自动（大津法）或手动，加限幅和一阶低通
// 参数说明     image        图像首地址
// 返回参数     uint16       本帧要用的阈值
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     统计某个阈值下"白路"占整幅画面的百分比（隔行隔列采样）
// 参数说明     image        图像首地址；th 待检验的阈值
// 返回参数     uint8        0..100 的百分比
// 逻辑说明     判定规则与识别完全一致（TH < 灰度 <= CAR_IMG_WHITE_MAX），所以它就是"这一刀切出来多少白"。
//-------------------------------------------------------------------------------------------------------------------
static uint8 img_white_percent (const uint8 *image, uint16 th)
{
    uint16 x, y;
    uint32 total = 0, white = 0;

    for(y = 0; y < CAR_IMG_H; y += 2)
    {
        for(x = 0; x < CAR_IMG_W; x += 2)
        {
            total ++;
            if(CAR_IMG_PIXEL_WHITE(image[(uint32)y * CAR_IMG_W + x], th)) white ++;
        }
    }
    if(0 == total) return 0;
    return (uint8)(white * 100u / total);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     更新本帧阈值：自动（大津法）或手动，加限幅、合理性闸门和一阶低通
// 参数说明     image        图像首地址
// 返回参数     uint16       本帧要用的阈值
// 逻辑说明     实测环岛灯下大津法会把 TH 算到 30，此时整幅画面几乎都是白路、左右两条路糊成一块，
//             屏幕上根本看不到左侧支路。所以这里加一道闸门：白像素占比过高就往上抬阈值，直到切出来的
//             白色占比合理；占比低得离谱则保持上一帧的阈值，不跟着这帧一起崩。
//-------------------------------------------------------------------------------------------------------------------
static uint16 img_update_threshold (const uint8 *image)
{
    uint16 th;
    uint8  pct, tries;

    if(0 != img_manual_th)                                              // 手动模式：直接用调试时定下的值
    {
        img_threshold = img_manual_th;
        info_white_pct = img_white_percent(image, img_threshold);
        return img_threshold;
    }

    th = img_otsu_threshold(image);
#if (0 != CAR_IMG_TH_BIAS)
    th = (uint16)(((int)th + (int)CAR_IMG_TH_BIAS < 0) ? 0 : ((int)th + (int)CAR_IMG_TH_BIAS));
#endif
    if(th < CAR_IMG_TH_MIN)                                             // 限幅：极端光照下别让它算出离谱的值
    {
        th = CAR_IMG_TH_MIN;
    }
    if(th > CAR_IMG_TH_MAX)
    {
        th = CAR_IMG_TH_MAX;
    }

    /* 闸门 1：白像素占比过高说明这一刀切错了（把背景/灯照地面也算成白路），往上抬阈值。 */
    pct = img_white_percent(image, th);
    for(tries = 0; (pct > CAR_IMG_WHITE_RATIO_MAX) && (tries < CAR_IMG_TH_HUNT_MAX); tries ++)
    {
        th = (uint16)(th + CAR_IMG_TH_HUNT_STEP);
        if(th > CAR_IMG_TH_MAX) { th = CAR_IMG_TH_MAX; break; }
        pct = img_white_percent(image, th);
    }
    /* 闸门 2：切出来的白色太少（画面过暗/镜头被挡），别让这一帧把历史阈值一起拖崩。 */
    if((pct < CAR_IMG_WHITE_RATIO_MIN) && (0 != img_threshold))
    {
        info_white_pct = img_white_percent(image, img_threshold);
        return img_threshold;
    }

    if(0 == img_threshold)                                              // 第一帧没有历史值，直接用
    {
        img_threshold = th;
    }
    else
    {
        // 一阶低通：新阈值只占 1/2^SHIFT，阈值平滑过渡，边线才不会一帧一跳
        img_threshold = (uint16)(((uint32)img_threshold * ((1 << CAR_IMG_TH_LOWPASS_SHIFT) - 1) + th)
                                 >> CAR_IMG_TH_LOWPASS_SHIFT);
    }
    /* 遥测里的白色占比按"真正拿去扫描的阈值"统计，才和屏上看到的一致。 */
    info_white_pct = img_white_percent(image, img_threshold);
    return img_threshold;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把图像的某一行二值化到 img_row_buf
// 参数说明     image        图像首地址
// 参数说明     row          行号 0~119
// 参数说明     threshold    阈值
// 返回参数     void
// 说明         img_row_buf 里 1 表示"线的颜色"，0 表示背景
//-------------------------------------------------------------------------------------------------------------------
static void img_load_row (const uint8 *image, uint16 row, uint16 threshold)
{
    const uint8 *line = image + (uint32)row * CAR_IMG_W;
    uint16 col;

    for(col = 0; col < CAR_IMG_W; col ++)
    {
        img_row_buf[col] = CAR_IMG_PIXEL_IS_LINE(line[col], threshold) ? 1 : 0;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     在一行里找出所有"连续的线段"
// 返回参数     void
// 说明         结果放在 img_seg_start / img_seg_end / img_seg_center / img_seg_count 里
//              长度小于 CAR_IMG_SEG_MIN_LEN 的段直接丢掉（那是噪点，不是线）
// 逻辑说明     这是最经典的"跳变检测"：一直往右走，碰到 1 就记下起点，
//              再一直走到变回 0 为止，就得到一段 [起点, 终点]。

//-------------------------------------------------------------------------------------------------------------------
static void img_find_segments (void)
{
    uint16 col   = 0;
    uint16 start;
    uint16 min_len = CAR_IMG_SEG_MIN_LEN;
#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK
    uint16 gap_end, next_end, gap_total;
    min_len = CAR_IMG_ROAD_MIN_LEN;
#endif

    img_seg_count = 0;

    while((col < CAR_IMG_W) && (img_seg_count < CAR_IMG_SEG_MAX))
    {
        if(0 == img_row_buf[col])                                       // 背景，不是线，跳过
        {
            col ++;
            continue;
        }

        start = col;                                                    // 线的起点
        while((col < CAR_IMG_W) && (0 != img_row_buf[col]))
        {
            col ++;                                                     // 一直走，直到又变回背景
        }

#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK
        /* 只跨越两侧均够宽的细暗缝；每个候选段累计暗像素不超过 GAP_MAX。
         * 累计超限就结束本段，避免反复跨缝把大量暗块拼成一条白路。 */
        gap_total = 0;
        while((col - start >= min_len) && (col < CAR_IMG_W))
        {
            gap_end = col;
            while((gap_end < CAR_IMG_W) && !img_row_buf[gap_end] &&
                  (gap_total + gap_end - col <= CAR_IMG_ROAD_GAP_MAX)) gap_end++;
            if((gap_end == CAR_IMG_W) || (gap_total + gap_end - col > CAR_IMG_ROAD_GAP_MAX)) break;
            next_end = gap_end;
            while((next_end < CAR_IMG_W) && img_row_buf[next_end]) next_end++;
            if(next_end - gap_end < min_len) break;
            gap_total += gap_end - col;
            col = next_end;
        }
#endif
        /* Discard speckles before they consume one of the segment slots. */
        if((col - start) >= min_len)
        {
            img_seg_start [img_seg_count] = (uint8)start;
            img_seg_end   [img_seg_count] = (uint8)(col - 1);
            img_seg_center[img_seg_count] = (uint8)((start + col - 1) / 2);
            img_seg_count ++;
        }
    }
}

#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK && CAR_IMG_ROAD_CONNECTED
//-------------------------------------------------------------------------------------------------------------------
// 功能描述     将本像素行限制为从上一行真实白路连续到达的白段
// 参数说明     无；img_row_buf 为当前二值行，img_road_reach 为靠车一侧的上一像素行
// 返回参数     void；当前行被就地过滤，并更新上一行缓存
// 逻辑说明     每条严格连续白段必须与上一行可达白像素上下或斜向相接；整行中断后不再远处重启。
//              不做补线，也不跨暗块；只需单行缓存，时间随像素数线性增长。
//-------------------------------------------------------------------------------------------------------------------
static void img_road_connect_row(void)
{
    uint16 x = 0, left, right, k, lo, hi;
    uint8 connected;
    while(x < CAR_IMG_W)
    {
        if(!img_row_buf[x]) { x ++; continue; }
        left = x;
        while((x < CAR_IMG_W) && img_row_buf[x]) { x ++; }
        right = (uint16)(x - 1);
        lo = (left > 0) ? (uint16)(left - 1) : 0;
        hi = (right + 1 < CAR_IMG_W) ? (uint16)(right + 1) : (CAR_IMG_W - 1);
        connected = 0;
        for(k = lo; k <= hi; k ++)
        {
            if(img_road_reach[k]) { connected = 1; break; }
        }
        if(!connected)
            for(k = left; k <= right; k ++) { img_row_buf[k] = 0; }
    }
    memcpy(img_road_reach, img_row_buf, sizeof(img_road_reach));
}

//-------------------------------------------------------------------------------------------------------------------
// 功能描述     在近端首个可用扫描行选择车前白路作为连通起点
// 参数说明     无；调用前 img_find_segments() 已填好当前行的白段
// 返回参数     1 = 找到非满幅且足够宽的起点；0 = 本行无起点
// 逻辑说明     沿用近端最宽段优先；同宽取左侧。不把隔壁独立白段一起设为起点。
//-------------------------------------------------------------------------------------------------------------------
static uint8 img_road_seed(void)
{
    uint8 k, best = 0xFF;
    uint16 width, best_width = 0, x;
    for(k = 0; k < img_seg_count; k ++)
    {
        width = (uint16)(img_seg_end[k] - img_seg_start[k] + 1);
        if((width >= CAR_IMG_ROAD_MIN_LEN) && (width < CAR_IMG_SEG_FULL_LEN) && (width > best_width))
        {
            best = k;
            best_width = width;
        }
    }
    memset(img_row_buf, 0, sizeof(img_row_buf));
    if(0xFF == best) { return 0; }
    for(x = img_seg_start[best]; x <= img_seg_end[best]; x ++) { img_row_buf[x] = 1; }
    memcpy(img_road_reach, img_row_buf, sizeof(img_road_reach));
    return 1;
}
#endif

#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE)
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     两个 uint8 的绝对差（单线模式判断"跳变"用）
//-------------------------------------------------------------------------------------------------------------------
static uint8 img_abs_diff (uint8 a, uint8 b)
{
    return (a > b) ? (uint8)(a - b) : (uint8)(b - a);
}
#endif

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     逐行扫描，算出每一行的左 / 右 / 中线
// 参数说明     image        图像首地址
// 参数说明     info         结果结构体
// 返回参数     void
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把本行的合格候选段存进 info（同时也是屏上红点的数据源）
// 参数说明     n            扫描行序号（0 = 最远，59 = 最近）
// 参数说明     info         结果结构体
// 参数说明     min_len      本模式下的最小段宽
// 返回参数     void
// 逻辑说明     只有"够宽且不是整幅全白"的段才算候选；同帧内顺带统计分叉行数。
//-------------------------------------------------------------------------------------------------------------------
static void img_store_candidates (uint8 n, car_image_info_struct *info, uint8 min_len)
{
    uint8 k, c = 0;
    uint8 len;

    info->cand_cnt[n] = 0;
    for(k = 0; k < img_seg_count; k ++)
    {
        len = (uint8)(img_seg_end[k] - img_seg_start[k] + 1);
        if((len < min_len) || (len >= CAR_IMG_SEG_FULL_LEN)) continue;
        if(c >= CAR_FORK_CAND_MAX) break;
        info->cand_left [n][c] = img_seg_start[k];
        info->cand_right[n][c] = img_seg_end[k];
        c ++;
    }
    info->cand_cnt[n] = c;

    /* 同一行两个候选中心相距够远 = 这一行分叉（反光/窄缝不算）。 */
    if(c >= 2)
    {
        uint8 a, b;
        for(a = 0; (a + 1) < c; a ++)
        {
            for(b = (uint8)(a + 1); b < c; b ++)
            {
                uint8 ca = (uint8)((info->cand_left[n][a] + info->cand_right[n][a]) / 2);
                uint8 cb = (uint8)((info->cand_left[n][b] + info->cand_right[n][b]) / 2);
                if(img_abs_diff(ca, cb) >= CAR_FORK_MIN_SEP)
                {
                    info->fork_rows ++;
                    return;
                }
            }
        }
    }
}

#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK && CAR_IMG_ROAD_CONNECTED
//-------------------------------------------------------------------------------------------------------------------
// 功能描述     当前目标必须落在本帧已通过白色连通检查的原始候选内
// 参数说明     info 本帧候选；n 扫描行；x 图像列（像素）
// 返回参数     1 = 有连续白路支撑；0 = 黑区、断路或越界，禁止作为道路目标
//-------------------------------------------------------------------------------------------------------------------
static uint8 img_road_target_ok(const car_image_info_struct *info, uint8 n, uint8 x)
{
    uint8 c;
    if(n >= CAR_IMG_SCAN_ROWS) { return 0; }
    for(c = 0; c < info->cand_cnt[n]; c ++)
        if((x >= info->cand_left[n][c]) && (x <= info->cand_right[n][c])) { return 1; }
    return 0;
}

#if CAR_ISLAND_DETECT && (CAR_RING_AIM_ENABLE || CAR_RING_AIM_TELEMETRY)
//-------------------------------------------------------------------------------------------------------------------
// 功能描述     出入环判断的前置门：近端必须存在连续的可信白路
// 返回参数     1 = 近端起点后至少 TRACK_MIN_ROWS 个扫描行有连通候选；0 = 否决几何事件
//-------------------------------------------------------------------------------------------------------------------
static uint8 img_road_near_ready(const car_image_info_struct *info)
{
    int n, count = 0;
    for(n = CAR_IMG_SCAN_ROWS - 1; n >= 0; n --)
    {
        if(!count && n < CAR_IMG_SCAN_ROWS - CAR_FORK_TRACK_MIN_BOTTOM) { return 0; }
        if(info->cand_cnt[n])
        {
            if(++count >= CAR_FORK_TRACK_MIN_ROWS) { return 1; }
        }
        else if(count) { return 0; }
    }
    return 0;
}
#endif
#endif

#if CAR_ISLAND_DETECT
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     岛检测：画面里有没有"被白路围住的暗块"（= 前方有一个闭合的环）
// 参数说明     image  灰度图首地址；th 本帧阈值
// 返回参数     岛格数（47x30 的格子里属于"岛"的个数）
// 逻辑说明     4x4 降采样 -> 从图像边界出发把连通的暗格标成 2 -> 剩下还是 1 的就是岛。
//              一次 1410 格 + 几轮扫描，约 0.2 ms，不阻塞主循环；不做每块连通域统计，只要总面积。
//-------------------------------------------------------------------------------------------------------------------
static uint8 img_island_scan (const uint8 *image, uint16 th)
{
    uint8  gx, gy, dx, dy, sweep, changed;
    uint16 cnt, area = 0;

    for(gy = 0; gy < CAR_ISLAND_GH; gy ++)
    {
        for(gx = 0; gx < CAR_ISLAND_GW; gx ++)
        {
            cnt = 0;
            for(dy = 0; dy < CAR_ISLAND_CELL; dy ++)
            {
                for(dx = 0; dx < CAR_ISLAND_CELL; dx ++)
                {
                    uint16 x = (uint16)(gx * CAR_ISLAND_CELL + dx);
                    uint16 y = (uint16)(gy * CAR_ISLAND_CELL + dy);
                    if((x >= CAR_IMG_W) || (y >= CAR_IMG_H)) { cnt ++; continue; }
                    if(!CAR_IMG_PIXEL_WHITE(image[(uint32)y * CAR_IMG_W + x], th)) { cnt ++; }
                }
            }
            img_island_map[gy * CAR_ISLAND_GW + gx] = (cnt >= CAR_ISLAND_DARK_MIN) ? 1 : 0;
        }
    }

    for(sweep = 0; sweep < CAR_ISLAND_SWEEPS; sweep ++)
    {
        changed = 0;
        for(gx = 0; gx < CAR_ISLAND_GW; gx ++)                          /* 上下边界 */
        {
            if(1 == img_island_map[gx]) { img_island_map[gx] = 2; changed = 1; }
            if(1 == img_island_map[(CAR_ISLAND_GH - 1) * CAR_ISLAND_GW + gx])
            { img_island_map[(CAR_ISLAND_GH - 1) * CAR_ISLAND_GW + gx] = 2; changed = 1; }
        }
        for(gy = 0; gy < CAR_ISLAND_GH; gy ++)                          /* 左右边界 */
        {
            if(1 == img_island_map[gy * CAR_ISLAND_GW]) { img_island_map[gy * CAR_ISLAND_GW] = 2; changed = 1; }
            if(1 == img_island_map[gy * CAR_ISLAND_GW + CAR_ISLAND_GW - 1])
            { img_island_map[gy * CAR_ISLAND_GW + CAR_ISLAND_GW - 1] = 2; changed = 1; }
        }
        for(gy = 0; gy < CAR_ISLAND_GH; gy ++)                          /* 左->右、右->左 */
        {
            for(gx = 1; gx < CAR_ISLAND_GW; gx ++)
            {
                if((1 == img_island_map[gy * CAR_ISLAND_GW + gx]) &&
                   (2 == img_island_map[gy * CAR_ISLAND_GW + gx - 1]))
                { img_island_map[gy * CAR_ISLAND_GW + gx] = 2; changed = 1; }
            }
            for(gx = CAR_ISLAND_GW - 1; gx > 0; gx --)
            {
                if((1 == img_island_map[gy * CAR_ISLAND_GW + gx - 1]) &&
                   (2 == img_island_map[gy * CAR_ISLAND_GW + gx]))
                { img_island_map[gy * CAR_ISLAND_GW + gx - 1] = 2; changed = 1; }
            }
        }
        for(gx = 0; gx < CAR_ISLAND_GW; gx ++)                          /* 上->下、下->上 */
        {
            for(gy = 1; gy < CAR_ISLAND_GH; gy ++)
            {
                if((1 == img_island_map[gy * CAR_ISLAND_GW + gx]) &&
                   (2 == img_island_map[(gy - 1) * CAR_ISLAND_GW + gx]))
                { img_island_map[gy * CAR_ISLAND_GW + gx] = 2; changed = 1; }
            }
            for(gy = CAR_ISLAND_GH - 1; gy > 0; gy --)
            {
                if((1 == img_island_map[(gy - 1) * CAR_ISLAND_GW + gx]) &&
                   (2 == img_island_map[gy * CAR_ISLAND_GW + gx]))
                { img_island_map[(gy - 1) * CAR_ISLAND_GW + gx] = 2; changed = 1; }
            }
        }
        if(!changed) { break; }
    }

    for(gy = 0; gy < CAR_ISLAND_GH; gy ++)
        for(gx = 0; gx < CAR_ISLAND_GW; gx ++)
            if(1 == img_island_map[gy * CAR_ISLAND_GW + gx]) { area ++; }
    return (uint8)((area > 255) ? 255 : area);
}

#if CAR_IMG_MOUTH_HOLD
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     环在眼前时"保持车道宽"：别跟着并流进来的环道走
// 参数说明     info  本帧结果（已回填每行的边界和中线）
// 返回参数     无
// 逻辑说明     只动那些"明显比透视该有的宽"的行：以锚定侧边界为准，把中线放回车道中间。
//              岛不在画面里（CAR_ISLAND_MIN 以下）时一行都不动 —— 真岔口、直道、出环段完全不受影响。
//-------------------------------------------------------------------------------------------------------------------
static void img_mouth_hold_center (car_image_info_struct *info)
{
    uint8 n;
    int   wmax, half;

    if(img_island_n < CAR_ISLAND_MIN) { return; }
    for(n = 0; n < CAR_IMG_SCAN_ROWS; n ++)
    {
        if(CAR_ROW_FLAG_LOST == info->row_flag[n]) { continue; }
        if((int)info->width[n] < CAR_IMG_MOUTH_MIN_W) { continue; }
        wmax = (int)CAR_IMG_MOUTH_MAX_W - (int)(CAR_IMG_SCAN_ROWS - 1 - n) * (int)CAR_IMG_MOUTH_SLOPE;
        if(wmax < CAR_IMG_MOUTH_MIN_HALF) { wmax = CAR_IMG_MOUTH_MIN_HALF; }
        if((int)info->width[n] <= wmax) { continue; }                   /* 宽度正常：不是并流，不动 */
        half = wmax / 2;
        if(CAR_IMG_MOUTH_ANCHOR > 0)
        {
            if((int)info->right[n] >= CAR_IMG_MOUTH_EDGE) { continue; } /* 右边界也出画了，不能当锚 */
            info->center[n] = (uint8)((int)info->right[n] - half);
            info->left  [n] = (uint8)((((int)info->center[n] - half) > 0) ? ((int)info->center[n] - half) : 0);
        }
        else
        {
            if((int)info->left[n] <= (CAR_IMG_W - 1 - CAR_IMG_MOUTH_EDGE)) { continue; }
            info->center[n] = (uint8)((int)info->left[n] + half);
            info->right [n] = (uint8)((((int)info->center[n] + half) < (CAR_IMG_W - 1)) ? ((int)info->center[n] + half) : (CAR_IMG_W - 1));
        }
        info->width[n]    = (uint8)((int)info->right[n] - (int)info->left[n] + 1);
        info->mouth_hold  = 1;
    }
}
#endif
#if (CAR_RING_AIM_ENABLE || CAR_RING_AIM_TELEMETRY)
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     进环岔口：找出"左边那条真支路"的中心，当转向目标用
// 参数说明     info  本帧结果（cand_* 已填好）
// 返回参数     目标列（0 = 本帧不需要特别处理）
// 逻辑说明     1) 岛 >= CAR_ISLAND_MIN 直接返回 0 —— 那是"环整个在画面里、该直行过去"的口；
//              2) 从扫描行 26（y≈53）往车头方向逐行看候选段：最左那段够宽、且和它右边那段隔开 25+ px
//                 = 一条独立的左支路（环道入口）；
//              3) 取"最宽那一行"的左段中心当目标。实测更靠近分叉那 4 帧 aim = 40~42（err -553~-574），
//                 而只用近/中带平均只有 -98~-126 —— 差的就是"拐不进去"。
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     进环岔口的目标列：等"第二道左边界"看不见了就拐进去
// 参数说明     info 本帧结果（cand_* 已填好）
// 返回参数     目标列（0 = 本帧不 aim，走正常中线）
// 逻辑说明     1) 扫 row >= CAR_RING_AIM_ROW_MIN：某一行同时满足
//                 左支路起点 <= LANE_X(10)（贴着画面左边缘）、主路起点 >= MAIN_X(80)（第二道左边界看得见）、
//                 左支路宽 >= MIN_W(18) —— 就算"这一行看得见第二道左边界"。
//              2) 看得见的行数 >= MIN_ROWS：记下"看见过"（有效期 SEEN_FRAMES）和此时左支路的中心。
//              3) 一眼都看不见了（行数 <= CNT2_TRIGGER，默认 0）：口就在脚下 -> 用刚记住的中心拐进去，
//                 并保持 HOLD_FRAMES 帧（拐一半不许撤）。
//              实测：`圆环-第二个弯（岔口上）` 8~9 行、目标列 40~42（err -553~-574）。
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     进环岔口的目标列：看着"第二道左边界"拐进去
// 参数说明     info 本帧结果（cand_* 已填好）
// 返回参数     目标列（0 = 本帧不 aim，走正常中线）
// 逻辑说明     1) 扫 row >= CAR_RING_AIM_ROW_MIN，找"第二道左边界"看得见的行：某一行同时满足
//                 左支路起点 <= LANE_X(10)（贴着画面左边缘）、主路起点 >= MAIN_X(80)（那道边界看得见）、
//                 左支路宽 >= MIN_W(18)（是条车道不是碎块）。
//              2) 这样的行数 >= MIN_ROWS(2)：路口就在眼前 —— 记下左支路中心（最宽那行）当目标，
//                 立刻开始拐，并把 HOLD_FRAMES 帧的保持时间充满。
//              3) 再往前开，"第二道左边界"会并流掉、看不见了 —— 这时候靠 HOLD 继续拐，不许中途回正。
//              实测：`圆环-第二个弯（岔口上）` 8~9 行、目标列 40~42（err -553~-574）；
//                    口1(圆环前)/岔口前/出环/直道/十字环 全是 0 行（十字环只在 row20~21 露 2 行，被 ROW_MIN 挡掉）。
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     环岛区检测：路面"突然往左延伸一大块、几行后又收回来"（接近直角的左突出）—— 这就是口1
// 参数说明     info 本帧结果（left/right/width 已填好）
// 返回参数     1 = 本帧认出来了
// 逻辑说明     见 car_image.h 里 CAR_RING_ZONE_* 的注释。实测 56 帧只有 `圆环前一段` 的 4 帧命中。
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
// 参数说明     info 本帧结果（cand_* 已填好）
// 返回参数     合格行数（0 = 正前方看不出有路）
//-------------------------------------------------------------------------------------------------------------------

#if CAR_RING_AIM_EDGE_ON
//-------------------------------------------------------------------------------------------------------------------
// 功能描述     取本行最宽的单个连续白段；同宽取左，不跨黑区合并候选
// 参数说明     info 本帧结果；n 扫描行；l/r 输出（找不到时 l=W-1、r=0）
//-------------------------------------------------------------------------------------------------------------------
static void img_row_span (const car_image_info_struct *info, uint8 n, uint8 *l, uint8 *r)
{
    uint8 k, width = 0;
    *l = (uint8)(CAR_IMG_W - 1);
    *r = 0;
    for(k = 0; k < info->cand_cnt[n]; k ++)
    {
        uint8 w = (uint8)(info->cand_right[n][k] - info->cand_left[n][k] + 1);
        /* 连续白段优先：绝不把两段之间的黑区包成一条宽路。 */
        if(w > width)
        {
            width = w;
            *l = info->cand_left[n][k];
            *r = info->cand_right[n][k];
        }
    }
}


#endif                                                          /* 原始连续白段查询 */

#if CAR_RING_ABC_ENABLE
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从原始候选识别左环 A/B/C：近端开口 -> 岛边向右凸起 -> 远端再次合并
// 参数说明     info：本帧候选；输出三点原图列、扫描行（原图 y=行*2+1）
// 返回参数     1 = 三点完整；0 = 不满足。不会因部分点、丢失行或旧帧坐标触发
// 逻辑说明     最右侧白段是主路；环侧可以出画，右边界必须连续且不能出画。
//              A 近侧三行支撑、远侧三行开口；B 连续凸起且峰值有邻行支撑；C 两侧各两行确认回落。
//-------------------------------------------------------------------------------------------------------------------
static uint8 img_ring_abc_scan(car_image_info_struct *info)
{
    int a, n, k, b, peak, count, opened, smooth;
    int left[CAR_IMG_SCAN_ROWS], right[CAR_IMG_SCAN_ROWS];
    for(n = 0; n < CAR_IMG_SCAN_ROWS; n ++)
    {
        k = (int)info->cand_cnt[n] - 1;
        left[n] = (k >= 0) ? info->cand_left[n][k] : -1;
        right[n] = (k >= 0) ? info->cand_right[n][k] : -1;
    }
    for(a = CAR_IMG_SCAN_ROWS - 4; a >= CAR_RING_ABC_A_MIN_ROW; a --)
    {
        if(left[a] < CAR_RING_ABC_A_MIN_X || left[a - 1] < 0 ||
           left[a] - left[a - 1] < CAR_RING_ABC_OPEN_STEP) { continue; }
        /* A 必须是近端道路边界的真实开口，单行尖刺不能充当 A。 */
        smooth = 1;
        for(n = a; n < a + 2; n ++) {
            if(left[n + 1] < CAR_RING_ABC_A_MIN_X ||
               img_abs_diff((uint8)left[n], (uint8)left[n + 1]) > CAR_RING_ABC_RIGHT_STEP)
            { smooth = 0; break; }
        }
        if(!smooth) { continue; }
        for(n = 2; n < a + 2; n ++)
        {
            int d = right[n] - right[n + 1];
            if(left[n] < 0 || left[n + 1] < 0 || right[n] >= CAR_IMG_W - 2 ||
               d > CAR_RING_ABC_RIGHT_STEP || d < -CAR_RING_ABC_RIGHT_STEP)
            { smooth = 0; break; }
        }
        if(!smooth) { continue; }
        opened = 0;
        for(n = a - 3; n < a; n ++)
            if(left[n] >= 0 && left[n] <= CAR_RING_ABC_EDGE_X) { opened ++; }
        if(opened < 3) { continue; }
        b = -1; count = 0;
        for(n = a - 5; n >= 2; n --)
        {
            /* B 的支撑行必须连续；峰值两侧都要有邻行，不能累计零散噪点。 */
            if(left[n] >= left[a] + CAR_RING_ABC_B_RISE) { count ++; }
            else { count = 0; }
            if(count >= CAR_RING_ABC_B_ROWS) {
                peak = n + 1;
                if(left[peak] >= left[n] && left[peak] >= left[n + 2] &&
                   left[peak] - left[n] <= CAR_RING_ABC_RIGHT_STEP &&
                   left[peak] - left[n + 2] <= CAR_RING_ABC_RIGHT_STEP &&
                   (b < 0 || left[peak] > left[b])) { b = peak; }
            }
            /* C 必须位于 B 远侧：岛边从 B 回落，再以足够台阶接到远端开口。
             * 两侧各两行真实边界支撑，不把缓慢贴边或一行尖点当成 C。 */
            if(b > n + 1 && left[n] >= 0 && left[n] <= CAR_RING_ABC_EDGE_X &&
               left[n - 1] >= 0 && left[n - 1] <= CAR_RING_ABC_EDGE_X &&
               left[b] - left[n + 1] >= CAR_RING_ABC_B_RISE &&
               left[n + 1] - left[n] >= CAR_RING_ABC_OPEN_STEP &&
               left[n + 2] - left[n - 1] >= CAR_RING_ABC_OPEN_STEP)
            {
                info->ring_abc = 7;
                info->ring_abc_x[0] = (uint8)left[a]; info->ring_abc_row[0] = (uint8)a;
                info->ring_abc_x[1] = (uint8)left[b]; info->ring_abc_row[1] = (uint8)b;
                info->ring_abc_x[2] = (uint8)left[n + 1]; info->ring_abc_row[2] = (uint8)(n + 1);
                return 1;
            }
            /* 已离开这段岛边仍未确认 C：丢弃 B，不能借用另一段边界拼成 ABC。 */
            if(left[n] <= CAR_RING_ABC_EDGE_X) { b = -1; count = 0; }
        }
    }
    return 0;
}
/* 补充图中的 B/C：B 是岛侧凸点，C 是左侧开口远端收回主路的拐点。
 * 不要求 A 同时可见；C 两侧各三行支撑、对侧连续，坐标全部来自连续白路候选。
 * C 不要求居中，画面约 1/8 或 7/8 处也可识别；形状与连续白路条件仍需满足。
 * 这里只提供本帧点位，是否属于“再次出现”由运行中的控制器判定。 */
static void img_ring_bc_scan(car_image_info_struct *info)
{
    int l[CAR_IMG_SCAN_ROWS], r[CAR_IMG_SCAN_ROWS];
    int n, k, c, b, good, near_max, near_min, far_min, far_max;
    for(n = 0; n < CAR_IMG_SCAN_ROWS; n ++) {
        k = (int)info->cand_cnt[n] - 1;
        l[n] = k >= 0 ? info->cand_left[n][k] : -1;
        r[n] = k >= 0 ? info->cand_right[n][k] : -1;
    }
    for(c = CAR_IMG_SCAN_ROWS - 7; c >= CAR_RING_BC_SUPPORT; c --) {
        good = 1; near_max = far_max = 0; far_min = near_min = CAR_IMG_W;
        for(n = c - CAR_RING_BC_SUPPORT + 1; n <= c + CAR_RING_BC_SUPPORT; n ++) {
            if(l[n] < 0 || r[n] >= CAR_IMG_W - 2) { good = 0; break; }
            if(n > c - CAR_RING_BC_SUPPORT + 1 &&
               img_abs_diff((uint8)r[n], (uint8)r[n-1]) > CAR_RING_ABC_RIGHT_STEP) { good = 0; break; }
            if(n <= c && l[n] < far_min) far_min = l[n];
            if(n <= c && l[n] > far_max) far_max = l[n];
            if(n > c && l[n] > near_max) near_max = l[n];
            if(n > c && l[n] < near_min) near_min = l[n];
        }
        if(!good || far_min - near_max < CAR_RING_BC_STEP ||
           far_max - far_min > 2 * CAR_RING_ABC_RIGHT_STEP ||
           near_max - near_min > 2 * CAR_RING_ABC_RIGHT_STEP) continue;
        info->ring_abc |= 4;
        info->ring_abc_x[2] = (uint8)l[c]; info->ring_abc_row[2] = (uint8)c;
        /* B 可先离开画面：C 本身仍有效；B 可见时补充岛侧凸点标注。 */
        for(b = c + 4; b < CAR_IMG_SCAN_ROWS - 3; b ++) {
            good = 1;
            for(n = c + 1; n <= b + 3; n ++) {
                if(l[n] < 0 || r[n] >= CAR_IMG_W - 2 ||
                   img_abs_diff((uint8)r[n], (uint8)r[n-1]) > CAR_RING_ABC_RIGHT_STEP) { good = 0; break; }
            }
            if(good && l[b] - l[b-3] >= CAR_RING_ABC_B_RISE &&
               l[b] - l[b+3] >= CAR_RING_ABC_B_RISE &&
               l[b-1] >= l[b] - 3 && l[b+1] >= l[b] - 3) {
                info->ring_abc |= 2;
                info->ring_abc_x[1] = (uint8)l[b]; info->ring_abc_row[1] = (uint8)b;
                break;
            }
        }
        return;
    }
}
#endif

#if CAR_RING_ZONE_DETECT && !CAR_RING_ABC_ENABLE
static uint8 img_ring_zone_scan (const car_image_info_struct *info)
{
    uint8 n, k, inband = 0, start = 0, h;
    uint8 wmax, rmax, w_out, cnt, cmin, cmax, cen, wide;
    uint16 sum;                                                 /* 必须 16 位：4 行宽度加起来会超 255 */
    int16 d;

    /* ---- 附加条件 A：直道要一直往前延伸（远带有线 + 中线不摆） ---- */
    cnt = 0; cmin = 255; cmax = 0;
    for(k = 0; (k <= CAR_RING_ZONE_FAR_ROW) && (k < CAR_IMG_SCAN_ROWS); k ++)
    {
        if(0 == info->width[k]) { continue; }
        cen = (uint8)(((uint16)info->left[k] + info->right[k]) / 2);
        if(cen < cmin) { cmin = cen; }
        if(cen > cmax) { cmax = cen; }
        cnt ++;
    }
    if(cnt < CAR_RING_ZONE_FAR_ROWS) { return 0; }              /* 远处没有连续的路 → 不是"直道一直延伸" */
    if((uint8)(cmax - cmin) > CAR_RING_ZONE_FAR_SPAN) { return 0; }   /* 远处中线在摆 = 路在拐 */

    /* ---- 附加条件 B：不许是十字（不能同时向左右两端垂直延伸） ---- */
    wide = 0;
    for(k = 0; k < CAR_IMG_SCAN_ROWS; k ++)
    {
        if(info->width[k] >= CAR_RING_ZONE_WIDE_W) { wide ++; }
    }
    if(wide > CAR_RING_ZONE_WIDE_MAX) { return 0; }

    for(n = CAR_RING_ZONE_ROW_MIN; (uint8)(n + 1) < CAR_IMG_SCAN_ROWS; n ++)
    {
        d = (int16)info->left[n + 1] - (int16)info->left[n];
        if(0 == inband)
        {
            if(d <= -(int16)CAR_RING_ZONE_STEP)                 /* 左边界猛地左移：突出开始 */
            {
                inband = 1;
                start  = n;
            }
            continue;
        }
        h = (uint8)(n - start);
        if((d >= (int16)CAR_RING_ZONE_STEP) || (h > CAR_RING_ZONE_MAX_H))  /* 又跳回来 / 太长：一块结束 */
        {
            if((h >= CAR_RING_ZONE_MIN_H) && (start >= CAR_RING_ZONE_ROW_MIN))
            {
                wmax = 0; rmax = 0;
                for(k = start; k <= n; k ++)
                {
                    if(info->width[k] > wmax) { wmax = info->width[k]; }
                    if(info->right[k] > rmax) { rmax = info->right[k]; }
                }
                /* 上下各取 4 行的平均宽度当"平常路宽" */
                sum = 0; cnt = 0;
                for(k = (start > 4) ? (uint8)(start - 4) : 0; k < start; k ++)
                {
                    if(info->width[k] > 0) { sum += info->width[k]; cnt ++; }
                }
                w_out = (cnt > 0) ? (uint8)(sum / cnt) : 0;
                sum = 0; cnt = 0;
                for(k = (uint8)(n + 1); (k <= (uint8)(n + 4)) && (k < CAR_IMG_SCAN_ROWS); k ++)
                {
                    if(info->width[k] > 0) { sum += info->width[k]; cnt ++; }
                }
                if(cnt > 0)
                {
                    uint8 avg = (uint8)(sum / cnt);
                    if(avg > w_out) { w_out = avg; }
                }
                if((wmax >= CAR_RING_ZONE_MIN_W) && (rmax <= CAR_RING_ZONE_MAX_R) && (w_out > 0) &&
                   (((uint16)wmax * 10) >= ((uint16)w_out * CAR_RING_ZONE_RATIO_X10)))
                {
                    return 1;
                }
            }
            inband = 0;
        }
    }
    return 0;
}

#endif                                                          /* CAR_RING_ZONE_DETECT */

static uint8 img_ring_aim(const car_image_info_struct *info)
{
    uint8 n, rows = 0, widest_w = 0, widest_c = 0;
#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK && CAR_IMG_ROAD_CONNECTED
    if(!img_road_near_ready(info)) { return 0; }
#endif
    if(!img_aim_zone) { return 0; }
#if CAR_RING_ENTRY_ANGLE_ENABLE
    if(!img_entry_gate) { return 0; }
#endif
#if CAR_RING_AIM_BLACK_VETO
    if(img_island_n >= CAR_ISLAND_MIN) { return 0; }
#endif
    /* 只识别本帧入口，不保持目标，不改变舵机和电机。 */
    for(n = CAR_RING_AIM_ROW_MIN; n < CAR_IMG_SCAN_ROWS; n ++)
    {
        uint8 l, r, w;
        if(info->cand_cnt[n] < 2) { continue; }
        l = info->cand_left[n][0]; r = info->cand_right[n][0];
        w = (uint8)(r - l + 1);
        if(l > CAR_RING_AIM_LANE_X || info->cand_left[n][1] < CAR_RING_AIM_MAIN_X || w < CAR_RING_AIM_MIN_W) { continue; }
        rows ++;
        if(w > widest_w) { widest_w = w; widest_c = (uint8)(((uint16)l + r) / 2); }
    }
#if CAR_RING_AIM_RULE_B
    if((rows >= CAR_RING_AIM_EDGE_MIN_ROWS) && (rows < CAR_RING_AIM_MIN_ROWS))
    {
        uint8 l, r, w, to_l, to_r;
        img_row_span(info, CAR_IMG_SCAN_ROWS - 1, &l, &r);
        if(r > l)
        {
            w = (uint8)(r - l);
            to_l = (uint8)(l <= CAR_RING_AIM_EDGE_TOL && CAR_IMG_W - 1 - r >= CAR_RING_AIM_EDGE_OTHER);
            to_r = (uint8)(r + CAR_RING_AIM_EDGE_TOL >= CAR_IMG_W - 1 && l >= CAR_RING_AIM_EDGE_OTHER);
            if(w >= CAR_RING_AIM_EDGE_W && to_l != to_r)
            {
                img_aim_zone = 0;
                return (uint8)(((uint16)l + r) / 2);
            }
        }
    }
#endif
#if CAR_RING_AIM_RULE_A
    if(rows >= CAR_RING_AIM_MIN_ROWS) { img_aim_zone = 0; return widest_c; }
#else
    (void)widest_c;
    (void)rows; /* 与十字环模块 v1 一致：关闭入口 A 时避免无用计数告警。 */
#endif
    return 0;
}
#endif

#endif

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把所有候选段串成边界轨迹，沿近端道路回填每行的边界/中线
// 参数说明     info         本帧结果（cand_* 已填好）
// 返回参数     void
// 逻辑说明     自下而上把"相邻扫描行中心跳变 <= CAR_FORK_TRACK_JUMP"的候选归到同一条轨迹；
//             可信轨迹要求覆盖 >= CAR_FORK_TRACK_MIN_ROWS 行、且从画面底部开始（车所在的那条路）。
//             优先选择近端起始轨迹，同起点取较宽者；无底部轨迹时沿用最近轨迹。
//             曲率和分支仅作诊断，不再触发入环后换路或保持。
//-------------------------------------------------------------------------------------------------------------------
/* 出口选支评分：比较候选轨迹与车下近端道路延长线的平均横向距离。
 * 只用于给已经连通的候选排序；实际每一行仍由逐像素连通检查放行。
 * 坐标为原图像素/扫描行，返回按近端行距放大的平均距离，越小越直。 */
static int img_exit_track_score(const car_image_info_struct *info, int row, int candidate,
                                int base_x, int base_row, int near_x, int near_row)
{
    int n,k,found,count=0,sum=0,span=base_row-near_row;
    uint8 track=img_tr_assign[row][candidate];
    if(span<=0) span=1;
    for(n=row;n>=0 && row-n<CAR_RING_EXIT_LOOK_ROWS;n--) {
        found=0;
        for(k=0;k<info->cand_cnt[n];k++) {
            int x,d;
            if(track==0xFF ? (n!=row || k!=candidate) : img_tr_assign[n][k]!=track) continue;
            x=(info->cand_left[n][k]+info->cand_right[n][k])/2;
            d=(x-base_x)*span-(near_x-base_x)*(base_row-n);
            sum+=d<0?-d:d; count++; found=1; break;
        }
        if(!found) break;
    }
    return count ? sum/count+(count<3 ? CAR_IMG_W*span : 0) : CAR_IMG_W*span*2;
}

static void img_track_select (const uint8 *image, car_image_info_struct *info)
{
    uint8 ii, n, c, t, cnt = 0;
    uint8 center, d, d_best, t_best;
    uint8 chosen = 0xFF, cont = 0xFF, bottom = 0xFF, branch = 0xFF;
    uint8 last_center = CAR_IMG_CENTER;
    uint8 used[CAR_FORK_TRACK_MAX];
    uint8 route_started = 0, route_broken = 0;
    uint8 selected[CAR_IMG_SCAN_ROWS];
    int route_base_x=CAR_IMG_CENTER,route_base_row=0,route_near_x=CAR_IMG_CENTER,route_near_row=0;
    uint8 route_axis_locked=0;
    (void)image;
    (void)selected; /* 连通保护关闭的编译变体不读取此数组。 */


    for(t = 0; t < CAR_FORK_TRACK_MAX; t ++)
    {
        img_tr[t].last = 0; img_tr[t].start = 0; img_tr[t].start_center = 0;
        img_tr[t].rows = 0; img_tr[t].score = 0; img_tr[t].start_width = 0;
    }
    for(n = 0; n < CAR_IMG_SCAN_ROWS; n ++)
        for(c = 0; c < CAR_FORK_CAND_MAX; c ++)
            img_tr_assign[n][c] = 0xFF;

    /* ---- 1. 自下而上建轨迹 ---- */
    for(ii = CAR_IMG_SCAN_ROWS; ii > 0; ii --)
    {
        n = (uint8)(ii - 1);
        for(t = 0; t < CAR_FORK_TRACK_MAX; t ++) used[t] = 0;

        for(c = 0; c < info->cand_cnt[n]; c ++)
        {
            center = (uint8)((info->cand_left[n][c] + info->cand_right[n][c]) / 2);

            t_best = 0xFF; d_best = 255;
            for(t = 0; t < cnt; t ++)
            {
                if(0 == img_tr[t].rows || used[t]) continue;   /* 一行里一条轨迹只吃一个候选 */
                d = img_abs_diff(center, img_tr[t].last);
                if((d <= CAR_FORK_TRACK_JUMP) && (d < d_best))
                {
                    t_best = t; d_best = d;
                }
            }

            if(0xFF == t_best)
            {
                if(cnt >= CAR_FORK_TRACK_MAX) continue;
                t_best = cnt ++;
                img_tr[t_best].start = n;
                img_tr[t_best].start_center = center;
                img_tr[t_best].start_width = (uint8)(info->cand_right[n][c] - info->cand_left[n][c] + 1);
                img_tr[t_best].rows = 0;
                img_tr[t_best].score = 0;
            }
            else
            {
                img_tr[t_best].score = (uint16)(img_tr[t_best].score + d_best);
            }
            img_tr[t_best].last = center;
            img_tr[t_best].rows ++;
            used[t_best] = 1;
            img_tr_assign[n][c] = t_best;
        }
    }

    /* ---- 2. 找"车所在的路"(bottom)、连续性参考(cont) 和岔口支路(branch) ---- */
    for(t = 0; t < cnt; t ++)
    {
        if(img_tr[t].rows < CAR_FORK_TRACK_MIN_ROWS) continue;
        if(img_tr[t].start < (uint8)(CAR_IMG_SCAN_ROWS - CAR_FORK_TRACK_MIN_BOTTOM)) continue;
        /* 贴底的那条 = 车现在走的路；多条都贴底时取起始段最宽的（与旧的"首行取最长"一致）。 */
        if((0xFF == bottom) || (img_tr[t].start > img_tr[bottom].start) ||
           ((img_tr[t].start == img_tr[bottom].start) && (img_tr[t].start_width > img_tr[bottom].start_width)))
            bottom = t;
        if((0xFF == cont) ||
           (img_abs_diff(img_tr[t].start_center, img_ref_center) <
            img_abs_diff(img_tr[cont].start_center, img_ref_center)))
            cont = t;
    }

    /* 岔口支路：比车底下那条明显晚出现（从更高一行才开始）的轨迹；多条时先记下最柔和的那条。 */
    if(0xFF != bottom)
    {
        for(t = 0; t < cnt; t ++)
        {
            if(t == bottom) continue;
            if(img_tr[t].rows < CAR_FORK_TRACK_MIN_ROWS) continue;
            /* 支路不要求贴底：它在岔口处才从主路分出去，本来就比主路晚出现。 */
            if((uint8)(img_tr[bottom].start - img_tr[t].start) < CAR_FORK_TRACK_BRANCH_ROWS) continue;
            if(0xFF == branch) branch = t;
            else if((uint16)(img_tr[t].score * 10 / img_tr[t].rows) <
                    (uint16)(img_tr[branch].score * 10 / img_tr[branch].rows)) branch = t;
        }
    }

    /* 先定位车下道路；控制层请求环道时，回填阶段沿相接的入口侧白段选中线。 */
    if(0xFF != bottom) { chosen = bottom; }
    else if(0xFF != cont) { chosen = cont; }
    else if(cnt)
    {
        chosen = 0;
        for(t = 1; t < cnt; t ++)
            if(img_tr[t].rows > img_tr[chosen].rows) { chosen = t; }
    }

    /* ---- 3. 按选中轨迹回填每行的边界和中线 ---- */
    for(ii = CAR_IMG_SCAN_ROWS; ii > 0; ii --)
    {
        n = (uint8)(ii - 1);
        selected[n] = 0xFF;
        info->row_flag[n] = CAR_ROW_FLAG_LOST;
        info->left [n] = last_center;
        info->right[n] = last_center;
        info->center[n] = last_center;
        info->width[n] = 0;
        if(0xFF == chosen) continue;

        /* 环内选入口侧，出环选近端方向的直支路；只选相接白段，不跨丢失行续接。 */
        if(img_route && route_started) {
            uint8 pick = 0xFF;
            int best_score=0;
#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK && CAR_IMG_ROAD_CONNECTED
            uint16 y;
            /* 从上一已选白段逐像素传播，不能经另一支路绕回，也不能略过中间黑行。 */
            for(y = (uint16)(n + 2) * CAR_IMG_SCAN_STEP - 2;
                y >= (uint16)n * CAR_IMG_SCAN_STEP + CAR_IMG_SCAN_STEP - 1; y --) {
                img_load_row(image, y, info->threshold); img_road_connect_row();
            }
#endif
            if(!route_broken) for(c = 0; c < info->cand_cnt[n]; c ++) {
                uint8 cc = (uint8)((info->cand_left[n][c] + info->cand_right[n][c]) / 2);
                if(img_abs_diff(cc, last_center) > CAR_IMG_JUMP_MAX) continue;
#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK && CAR_IMG_ROAD_CONNECTED
                if(!img_road_reach[cc]) continue;
#endif
                if(img_route == CAR_ROUTE_STRAIGHT) {
                    int score=img_exit_track_score(info,n,c,route_base_x,route_base_row,route_near_x,route_near_row);
                    if(pick==0xFF || score<best_score) { pick=c; best_score=score; }
                } else if(pick == 0xFF || (img_route < 0 && cc < (info->cand_left[n][pick] + info->cand_right[n][pick]) / 2) ||
                          (img_route > 0 && cc > (info->cand_left[n][pick] + info->cand_right[n][pick]) / 2)) pick = c;
            }
            if(pick == 0xFF) { route_broken = 1; continue; }
            selected[n] = pick;
            info->left[n] = info->cand_left[n][pick]; info->right[n] = info->cand_right[n][pick];
            info->center[n] = (uint8)((info->left[n] + info->right[n]) / 2);
            info->width[n] = (uint8)(info->right[n] - info->left[n] + 1);
            info->row_flag[n] = CAR_ROW_FLAG_REAL; last_center = info->center[n];
            /* 仅用近端单支路估计前进方向；见分支后冻结，不能被环道拉偏。 */
            if(img_route == CAR_ROUTE_STRAIGHT) {
                if(n<CAR_IMG_ROW_NEAR || info->cand_cnt[n]!=1) route_axis_locked=1;
                if(!route_axis_locked) { route_near_x=last_center; route_near_row=n; }
            }
#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK && CAR_IMG_ROAD_CONNECTED
            memset(img_road_reach, 0, sizeof(img_road_reach));
            for(y = info->left[n]; y <= info->right[n]; y ++) img_road_reach[y] = 1;
#endif
            continue;
        }
        for(c = 0; c < info->cand_cnt[n]; c ++)
        {
            if(img_tr_assign[n][c] != chosen) continue;
            selected[n] = c;
            info->left [n] = info->cand_left [n][c];
            info->right[n] = info->cand_right[n][c];
            info->center[n] = (uint8)((info->cand_left[n][c] + info->cand_right[n][c]) / 2);
            info->width[n] = (uint8)(info->cand_right[n][c] - info->cand_left[n][c] + 1);
            info->row_flag[n] = CAR_ROW_FLAG_REAL;
            last_center = info->center[n]; route_started = 1;
            route_base_x=route_near_x=last_center; route_base_row=route_near_row=n;
#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK && CAR_IMG_ROAD_CONNECTED
            if(img_route) {
                uint16 x;
                memset(img_road_reach, 0, sizeof(img_road_reach));
                for(x = info->left[n]; x <= info->right[n]; x ++) img_road_reach[x] = 1;
            }
#endif
            break;
        }
    }

    /* ---- 3.5 边界连续性：路宽局部被撑开 = 旁边并进了支路/挂着的圈 ----
     * 真实赛道宽度沿路基本不变（透视只会让它随距离平滑地略微变化）。
     * 而"直道旁边挂一个圈"的地方，圈和直道相切的那几行会在同一条扫描行里合成一段：
     * 宽度被撑开，中线就跟着往圈那边偏（实测偏 14 像素，KP=240 直接就把车拉进去了）。
     * 做法：从最近的行往远处推，拿最近一次"没被撑开"的行的宽度当基准，
     * 宽度超出基准就砍掉偏得多的那一侧。 */
#if CAR_IMG_EDGE_JUMP > 0
    {
        uint8  ref_n = 0xFF;
        int    ref_w = 0, ref_l = 0, ref_r = 0;

        for(n = CAR_IMG_SCAN_ROWS - 1; n > 0; n --)                     /* 从最近的行往远处推 */
        {
            int d_l, d_r;

            if(CAR_ROW_FLAG_LOST == info->row_flag[n]) { continue; }
            if(0xFF == ref_n)
            {
                ref_w = (int)info->width[n];
                ref_l = (int)info->left [n];
                ref_r = (int)info->right[n];
                ref_n = n;
                continue;
            }

            if((int)info->width[n] <= (ref_w + CAR_IMG_EDGE_JUMP))
            {
                ref_w = (int)info->width[n];                            /* 宽度合理：更新基准 */
                ref_l = (int)info->left [n];
                ref_r = (int)info->right[n];
                continue;
            }

            d_l = (int)info->left [n] - ref_l;
            d_r = (int)info->right[n] - ref_r;
            if(d_l < 0) { d_l = -d_l; }
            if(d_r < 0) { d_r = -d_r; }

            /* 只有"另一侧几乎没动"才砍 —— 斜着走的弯道会让两侧边界一起平移、行宽同时变大，
             * 那种是真实的透视，不能砍（砍了会把路当成支路截断）。 */
            if(d_r >= d_l)
            {
                if(d_l > CAR_IMG_EDGE_SIDE_TOL) { continue; }           /* 两侧都在动：真实弯道 */
                info->right[n] = (uint8)(ref_r + CAR_IMG_EDGE_KEEP);    /* 只有右侧被撑开 */
            }
            else
            {
                if(d_r > CAR_IMG_EDGE_SIDE_TOL) { continue; }
                info->left[n]  = (uint8)(ref_l - CAR_IMG_EDGE_KEEP);    /* 只有左侧被撑开 */
            }
            if(info->right[n] <= info->left[n]) { continue; }

            info->center[n] = (uint8)((info->left[n] + info->right[n]) / 2);
            info->width [n] = (uint8)(info->right[n] - info->left[n] + 1);
        }
    }
#endif

    /* ---- 3.6 中线限速：一行之内中线最多挪 CAR_IMG_CENTER_SLEW 像素 ----
     * 真弯道每行只挪 1~2 像素；被旁边挂着的圈、蓝底、反光拽走时会一下跳 5~15。
     * 这一步从最近的行往远处推，超过限制就按住 —— 保证中线始终"顺着"上一行走。 */
#if CAR_IMG_CENTER_SLEW > 0
    for(n = CAR_IMG_SCAN_ROWS - 1; n > 0; n --)
    {
        uint8 nf = (uint8)(n - 1);
        int   c_near, c_far, lim;

        if((CAR_ROW_FLAG_LOST == info->row_flag[n]) ||
           (CAR_ROW_FLAG_LOST == info->row_flag[nf])) { continue; }

        c_near = (int)info->center[n];
        c_far  = (int)info->center[nf];
        lim    = (int)CAR_IMG_CENTER_SLEW;

        if(c_far > (c_near + lim))
        {
            info->center[nf] = (uint8)(c_near + lim);
        }
        else if(c_far < (c_near - lim))
        {
            info->center[nf] = (uint8)(c_near - lim);
        }
        else
        {
            continue;
        }
        /* 限速后把左右边界跟着挪回去，宽高才不会自相矛盾 */
        if((int)info->width[nf] > 0)
        {
            int half = (int)info->width[nf] / 2;
            int l = (int)info->center[nf] - half;
            int r = (int)info->center[nf] + half;
            if(l < 0) { l = 0; }
            if(r > (CAR_IMG_W - 1)) { r = CAR_IMG_W - 1; }
            info->left [nf] = (uint8)l;
            info->right[nf] = (uint8)r;
        }
    }
#endif

#if CAR_ISLAND_DETECT && CAR_IMG_MOUTH_HOLD
    /* 3.7 环在画面里：把被并流撑开的行按锚定侧拉回车道中间（岛不在画面里时一行都不动） */
    img_mouth_hold_center(info);
#endif
#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK && CAR_IMG_ROAD_CONNECTED
    /* 白路边界优先于修补/限速：不能把 REAL 中线及边界平移到黑区或隔壁候选。 */
    for(n = 0; n < CAR_IMG_SCAN_ROWS; n ++)
    {
        if(CAR_ROW_FLAG_LOST == info->row_flag[n]) { continue; }
        for(c = 0; c < info->cand_cnt[n]; c ++)
        {
            uint8 l, r;
            if(c != selected[n]) { continue; }
            l = info->cand_left[n][c]; r = info->cand_right[n][c];
            if((info->left[n] < l) || (info->right[n] > r) ||
               (info->left[n] > info->right[n]) ||
               (info->center[n] < info->left[n]) || (info->center[n] > info->right[n]) ||
               (info->center[n] < l) || (info->center[n] > r) ||
               !img_road_target_ok(info, n, info->center[n]))
            {
                info->left[n] = l; info->right[n] = r;
                info->center[n] = (uint8)(((uint16)l + r) / 2);
                info->width[n] = (uint8)(r - l + 1);
            }
            break;
        }
    }
#endif
#if CAR_ISLAND_DETECT && (CAR_RING_AIM_ENABLE || CAR_RING_AIM_TELEMETRY)
    /* 3.8 ABC 齐全启动入口识别窗口；入口事件消费此窗口。
     * zone 只用于确认后续入口，不产生转向或入环后状态。 */
#if CAR_RING_ABC_ENABLE
    if(img_ring_abc_scan(info)
       )
    {
        img_aim_zone = CAR_RING_ZONE_FRAMES;
    }
    else {
        img_ring_bc_scan(info);
        if(img_aim_zone > 0) img_aim_zone --;
    }
#elif CAR_RING_ZONE_DETECT
    if(img_ring_zone_scan(info)) { img_aim_zone = CAR_RING_ZONE_FRAMES; }
    else if(img_aim_zone > 0) { img_aim_zone --; }
#endif
    info->ring_zone = img_aim_zone;
    /* 3.9 岔口（第二道左边界）= 该拐进去的口 → 标出左支路中心 */
    info->ring_aim = img_ring_aim(info);                 /* 本帧入口位置，仅诊断 */
    info->ring_in = (uint8)(info->ring_aim != 0);         /* IN 改为单帧入口识别事件 */
    if(info->ring_in && img_entry_count < 65535u) { img_entry_count ++; }
    info->ring_zone = img_aim_zone;
#endif

    /* ---- 4. 统计与调试字段 ---- */
    for(n = 0; n < CAR_IMG_SCAN_ROWS; n ++)
    {
        if(CAR_ROW_FLAG_LOST == info->row_flag[n]) info->lost_rows ++;
        else info->valid_rows ++;
    }
    info->fork        = (uint8)((0xFF != branch) ? 1 : 0);              /* 有岔口支路 */
    info->fork_track  = chosen;
    info->fork_score  = (uint8)((0xFF != chosen && img_tr[chosen].rows) ? (img_tr[chosen].score / img_tr[chosen].rows) : 0);
    info->route_dir   = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     逐行扫描（单线模式：先存所有候选，再按轨迹选一条）
// 参数说明     image        图像首地址
// 参数说明     info         结果结构体
// 返回参数     void
//-------------------------------------------------------------------------------------------------------------------
static void img_scan (const uint8 *image, car_image_info_struct *info)
{
    uint8  n;
#if (CAR_IMG_MODE != CAR_IMG_MODE_SINGLE) || CAR_IMG_LINE_DARK || !CAR_IMG_ROAD_CONNECTED
    uint8  r;
#endif
    uint8  last_width;
#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE)
    uint8  min_len;
#else
    uint8  last_center_d = CAR_IMG_CENTER;                              // 双线模式：上一行中线，补线时参考
#endif

    last_width = img_last_width;                                        // 接上一帧的宽度，第一帧是 0
#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE)
#if !CAR_IMG_LINE_DARK
    min_len = CAR_IMG_ROAD_MIN_LEN;
#else
    min_len = CAR_IMG_SEG_MIN_LEN;
#endif
#endif
    info->valid_rows = 0;
    info->lost_rows  = 0;

#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE)
#if !CAR_IMG_LINE_DARK && CAR_IMG_ROAD_CONNECTED
    {
        uint16 y;
        uint8 seeded = 0;
        memset(img_road_reach, 0, sizeof(img_road_reach));
        /* 从近到远检查每一像素行，扫描间隔不能掩盖横向黑缝。 */
        for(y = CAR_IMG_H; y > 0; )
        {
            y --;
            img_load_row(image, y, info->threshold);
            if(seeded) { img_road_connect_row(); }
            if((y % CAR_IMG_SCAN_STEP) != (CAR_IMG_SCAN_STEP - 1)) { continue; }
            n = (uint8)(y / CAR_IMG_SCAN_STEP);
            if(!seeded)
            {
                /* 只在原有近端范围寻找起点；近处全无路时不抓远处的隔壁路。 */
                if(n < (CAR_IMG_SCAN_ROWS - CAR_FORK_TRACK_MIN_BOTTOM)) { continue; }
                img_find_segments();
                seeded = img_road_seed();
            }
            img_find_segments();
            img_store_candidates(n, info, min_len);
        }
    }
#else
    /* 第一遍：逐行二值化、找段，把合格候选全部存下来（屏上的红点就是这些）。 */
    for(r = CAR_IMG_SCAN_ROWS; r > 0; r --)
    {
        n = (uint8)(r - 1);
        img_load_row(image, (uint16)n * CAR_IMG_SCAN_STEP + (CAR_IMG_SCAN_STEP - 1), info->threshold);
        img_find_segments();
        img_store_candidates(n, info, min_len);
    }
#endif
    /* 第二遍：串轨迹、按曲率选最柔和的一条、回填每行。 */
    img_track_select(image, info);
    (void)last_width;
#else
    for(r = CAR_IMG_SCAN_ROWS; r > 0; r --)
    {
        uint8  last_center = last_center_d;
        n = (uint8)(r - 1);
        img_load_row(image, (uint16)n * CAR_IMG_SCAN_STEP + (CAR_IMG_SCAN_STEP - 1), info->threshold);
        img_find_segments();

        info->row_flag[n] = CAR_ROW_FLAG_LOST;
        info->left  [n]   = last_center;
        info->right [n]   = last_center;
        info->center[n]   = last_center;
        info->width [n]   = 0;
        /* 双线模式：最左一段 = 左边界，最右一段 = 右边界 */
        if(img_seg_count >= 2)
        {
            uint8 l  = img_seg_center[0];
            uint8 r2 = img_seg_center[img_seg_count - 1];
            if(((r2 - l) >= CAR_IMG_WIDTH_MIN) && ((r2 - l) <= CAR_IMG_WIDTH_MAX))
            {
                info->left  [n]   = l;
                info->right [n]   = r2;
                info->width [n]   = (uint8)(r2 - l);
                info->center[n]   = (uint8)((l + r2) / 2);
                info->row_flag[n] = CAR_ROW_FLAG_REAL;
                last_width        = info->width[n];
                last_center_d     = info->center[n];
            }
        }
        else if((1 == img_seg_count) && (last_width > 0))
        {
            if(img_seg_center[0] < CAR_IMG_CENTER)
            {
                info->left [n] = img_seg_center[0];
                info->right[n] = (uint8)((((uint16)img_seg_center[0] + last_width) < CAR_IMG_W)
                                       ? ((uint16)img_seg_center[0] + last_width) : (CAR_IMG_W - 1));
            }
            else
            {
                info->right[n] = img_seg_center[0];
                info->left [n] = ((uint16)img_seg_center[0] > last_width)
                               ? (uint8)((uint16)img_seg_center[0] - last_width) : 0;
            }
            info->width [n]   = last_width;
            info->center[n]   = (uint8)((info->left[n] + info->right[n]) / 2);
            info->row_flag[n] = CAR_ROW_FLAG_FIX;
            last_center_d     = info->center[n];
        }

        if(CAR_ROW_FLAG_LOST == info->row_flag[n]) info->lost_rows ++;
        else                                        info->valid_rows ++;
    }
#endif

    img_last_width = last_width;                                        // 存起来，下一帧接着用
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     算偏差：近 / 中 / 远 三段 + 归一化
// 参数说明     info         结果结构体
// 返回参数     void
// 逻辑说明
//     近端（贴着车头）：告诉单片机"车现在压在赛道的哪一边" —— 用来纠正位置
//     远端（看得最远）：告诉单片机"前面往哪边拐" —— 用来提前打方向
//     两个都重要，所以远端权重给最大；直道上画龙就反过来调。
//     归一化到 ±1000 是为了以后换分辨率、换摄像头不用重调 PID 参数。
//-------------------------------------------------------------------------------------------------------------------
static void img_calc_error (car_image_info_struct *info)
{
    info->err_far  = (int16)((int16)info->center[CAR_IMG_ROW_FAR]  - (int16)CAR_IMG_CENTER);
    info->err_mid  = (int16)((int16)info->center[CAR_IMG_ROW_MID]  - (int16)CAR_IMG_CENTER);
    info->err_near = (int16)((int16)info->center[CAR_IMG_ROW_NEAR] - (int16)CAR_IMG_CENTER);

#if CAR_IMG_ERR_NEAR_GUARD
    /* 近端这片都看不清（十字口压着白、出画、反光）：方向给 0，直行比按继承值猛打一把安全。
     * 实拍帧实测：出十字那组里出现过 15 行只有 2 行、6 行真测到线的情况，
     * 旧逻辑照样拿继承来的中心算出 err_norm = -191，车就"直接往一边甩"了。 */
    {
        uint8 n, nv = 0;
        for(n = (CAR_IMG_SCAN_ROWS - CAR_IMG_ERR_NEAR_ZONE); n < CAR_IMG_SCAN_ROWS; n ++)
        {
            if(CAR_ROW_FLAG_LOST != info->row_flag[n]) { nv ++; }
        }
        if(nv < CAR_IMG_ERR_MIN_NEAR)
        {
            info->err_near = 0;
            info->err_mid  = 0;
            info->err_far  = 0;
            info->err      = 0;
            info->err_norm = 0;
            return;
        }
    }
#endif

#if CAR_IMG_ERR_SKIP_LOST
    /* 采样行没测到线时，center 是从下面一行继承的 —— 拿它加权等于凭空造方向，
     * 这里把它的权重按 0 处理，剩下的按原比例归一（三行都有效时和旧行为完全一样）。 */
    {
        int32 sum = 0, acc = 0;
        if(CAR_ROW_FLAG_LOST != info->row_flag[CAR_IMG_ROW_NEAR])
        { acc += (int32)info->err_near * CAR_IMG_WEIGHT_NEAR; sum += CAR_IMG_WEIGHT_NEAR; }
        if(CAR_ROW_FLAG_LOST != info->row_flag[CAR_IMG_ROW_MID])
        { acc += (int32)info->err_mid  * CAR_IMG_WEIGHT_MID;  sum += CAR_IMG_WEIGHT_MID;  }
        if(CAR_ROW_FLAG_LOST != info->row_flag[CAR_IMG_ROW_FAR])
        { acc += (int32)info->err_far  * CAR_IMG_WEIGHT_FAR;  sum += CAR_IMG_WEIGHT_FAR;  }

        info->err = (int16)((sum > 0) ? (int16)(acc / sum) : 0);
    }
#else
    info->err = (int16)(((int32)info->err_near * CAR_IMG_WEIGHT_NEAR
                       + (int32)info->err_mid  * CAR_IMG_WEIGHT_MID
                       + (int32)info->err_far  * CAR_IMG_WEIGHT_FAR)
                       / (CAR_IMG_WEIGHT_NEAR + CAR_IMG_WEIGHT_MID + CAR_IMG_WEIGHT_FAR));
#endif

    info->err_norm = (int16)((int32)info->err * 1000 / CAR_IMG_CENTER);
    if(info->err_norm >  1000)
    {
        info->err_norm =  1000;
    }
    if(info->err_norm < -1000)
    {
        info->err_norm = -1000;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     判位置状态
// 参数说明     info         结果结构体
// 返回参数     void
//-------------------------------------------------------------------------------------------------------------------
static void img_judge_state (car_image_info_struct *info)
{
    if(0 == info->valid)
    {
        info->state = CAR_STATE_LOST;
    }
    else if(info->err_norm >= CAR_IMG_ERR_NORM_BIG)
    {
        info->state = CAR_STATE_RIGHT_BIG;
    }
    else if(info->err_norm >= CAR_IMG_ERR_NORM_STRAIGHT)
    {
        info->state = CAR_STATE_RIGHT;
    }
    else if(info->err_norm <= -CAR_IMG_ERR_NORM_BIG)
    {
        info->state = CAR_STATE_LEFT_BIG;
    }
    else if(info->err_norm <= -CAR_IMG_ERR_NORM_STRAIGHT)
    {
        info->state = CAR_STATE_LEFT;
    }
    else
    {
        info->state = CAR_STATE_CENTER;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     初始化（上电调用一次）
// 使用示例     car_image_init();
//-------------------------------------------------------------------------------------------------------------------
void car_image_init(void)
{
    img_threshold = 0; img_manual_th = 0; img_last_width = 0; img_seg_count = 0;
    img_ref_center = CAR_IMG_CENTER; img_entry_count = 0; img_entry_gate = 1; img_route = 0;
#if CAR_ISLAND_DETECT
    img_island_n = 0;
#if CAR_RING_AIM_ENABLE || CAR_RING_AIM_TELEMETRY
    img_aim_zone = 0;
#endif
#endif
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     处理一帧图像（每来一帧新图调用一次）
// 参数说明     info         结果结构体，函数返回后里面的数据就是这一帧的识别结果
// 返回参数     void
// 使用示例
//     // Copy a completed DMA frame before releasing finish_flag.
//     // Use the same stable snapshot for processing and display.
//     car_image_process_gray(snapshot, &cam_info);
//     // Direct car_image_process() callers must keep DMA paused.
//
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     收尾：报告环道侧/出口直道请求，并记住本帧中线给下一帧当参考点
// 参数说明     info         本帧结果（route_dir / fork_state 由这里最终确定）
// 返回参数     void
//-------------------------------------------------------------------------------------------------------------------
static void img_fork_update(car_image_info_struct *info)
{
    info->fork_state = (uint8)(img_route != 0);
    info->route_dir = img_route;
    img_ref_center = info->near_center;
}

/* Derive controller diagnostics from the selected road boundaries. */
static void img_control_metrics(const uint8 *image, car_image_info_struct *info)
{
    uint16 n,y,x,real=0,fixed=0,dark_count=0,light_count=0;
    uint32 dark_sum=0,light_sum=0;
    int bend,a,b;
    for(n=0;n<CAR_IMG_SCAN_ROWS;n++) {
        if(info->row_flag[n]==CAR_ROW_FLAG_LOST) continue;
        if(info->row_flag[n]==CAR_ROW_FLAG_REAL) real++;
        else fixed++;
        y=n*CAR_IMG_SCAN_STEP+(CAR_IMG_SCAN_STEP-1);
        if(y>=CAR_BAND_NEAR_Y) info->near_rows++;
        else if(y>=CAR_BAND_MID_Y) info->mid_rows++;
        else info->far_rows++;
    }
    info->confidence=(uint8)((real*100+fixed*50)/CAR_IMG_SCAN_ROWS);
    a=info->err_mid-info->err_near; if(a<0) a=-a;
    b=info->err_far-info->err_mid; if(b<0) b=-b;
    bend=(a+b)*1000/CAR_IMG_CENTER;
    info->bend_norm=(int16)(bend>1000 ? 1000 : bend);
    /* Contrast is telemetry only; it does not gate the reference scanner. */
    for(y=0;y<CAR_IMG_H;y+=2) for(x=0;x<CAR_IMG_W;x+=2) {
        uint8 value=image[(uint32)y*CAR_IMG_W+x];
        if(value<=info->threshold) { dark_sum+=value; dark_count++; }
        else { light_sum+=value; light_count++; }
    }
    if(dark_count && light_count)
        info->contrast=(uint8)(light_sum/light_count-dark_sum/dark_count);
    info->junction=0; info->route_used=0;
}

void car_image_binary_preview(uint8 *image, uint16 threshold)
{
    uint32 i;
    /* 与识别共用分类：TH < 灰度 <= 230 显示白色，其余显示黑色。 */
    for(i = 0; i < (uint32)CAR_IMG_W * CAR_IMG_H; i++)
        image[i] = CAR_IMG_PIXEL_WHITE(image[i], threshold) ? 255 : 0;
}

void car_image_set_ring_entry_gate(uint8 allow)
{
    img_entry_gate = (0 != allow) ? 1 : 0;
}

// 功能描述：诊断原因映射；无副作用，不改变 IN/EX 或车辆输出。






void car_image_set_route(int16 direction)
{
#if CAR_VISION_ONLY && (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK && CAR_IMG_ROAD_CONNECTED
    img_route = direction == CAR_ROUTE_STRAIGHT ? CAR_ROUTE_STRAIGHT : (direction < 0 ? -1 : (direction > 0 ? 1 : 0));
#else
    (void)direction; img_route = 0;
#endif
}

void car_image_process(car_image_info_struct *info)
{
    /* Callers must keep mt9v03x_image stable until this wrapper returns. */
    car_image_process_gray(&mt9v03x_image[0][0],info);
}

void car_image_process_gray(const uint8 *image, car_image_info_struct *info)
{
    memset(info,0,sizeof(*info));

    info->threshold = img_update_threshold(image);                      // 1. 定阈值（含合理性闸门）
    info->white_pct = info_white_pct;                                   // 白像素占比，阈值是否可信看它
#if CAR_ISLAND_DETECT
    img_island_n   = img_island_scan(image, info->threshold);            // 1.5 岛检测：画面里有没有闭合的环
    info->island   = img_island_n;
#endif

    img_scan(image, info);                                              // 2~4. 逐行二值化、找线、定中线

#if (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) && !CAR_IMG_LINE_DARK && CAR_IMG_ROAD_CONNECTED && CAR_ISLAND_DETECT && (CAR_RING_AIM_ENABLE || CAR_RING_AIM_TELEMETRY)
    info->ring_road_ready = img_road_near_ready(info);
#endif
    info->ring_entry_count = img_entry_count;
    info->valid       = (info->valid_rows >= CAR_IMG_VALID_MIN_ROWS) ? 1 : 0;
    info->near_center = info->center[CAR_IMG_ROW_NEAR];
    info->far_center  = info->center[CAR_IMG_ROW_FAR];

    img_calc_error(info);                                               // 5. 算偏差
    img_control_metrics(image,info);
    img_fork_update(info);                                              // 5.5 更新循迹参考和当前环道侧请求
    img_judge_state(info);                                              // 6. 判状态
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置阈值
// 参数说明     threshold    0 = 自动（大津法）；1~255 = 固定用这个值（调试时找好阈值再固定下来更快）
// 使用示例     car_image_set_threshold(0);        // 回到自动
//-------------------------------------------------------------------------------------------------------------------
void car_image_set_threshold (uint16 threshold)
{
    if(threshold > 255)
    {
        threshold = 255;
    }
    img_manual_th = threshold;
    if(0 != threshold)
    {
        img_threshold = threshold;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读当前阈值（屏幕上显示用）
//-------------------------------------------------------------------------------------------------------------------
uint16 car_image_get_threshold (void)
{
    return img_threshold;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     状态转成字符串（屏幕 / 串口打印用）
// 参数说明     state        car_image_state_enum
// 返回参数     const char*  只读字符串
//-------------------------------------------------------------------------------------------------------------------
const char *car_image_state_name (uint8 state)
{
    switch(state)
    {
        case CAR_STATE_CENTER:      return "CENTER";
        case CAR_STATE_LEFT:        return "LEFT";
        case CAR_STATE_RIGHT:       return "RIGHT";
        case CAR_STATE_LEFT_BIG:    return "LEFT!";
        case CAR_STATE_RIGHT_BIG:   return "RIGHT!";
        default:                    return "LOST";
    }
}

#pragma section all restore
