/*********************************************************************************************************************
* 文件名            car_skeleton.c
* 说明              骨架抽取：把白色路面压成一条 1 像素宽的中线（两种算法，见 CAR_SKEL_METHOD）
*                   CAR_SKEL_METHOD=0（默认）距离变换/最大圆盘：两遍扫描，与路面宽窄无关，约 3ms
*                   CAR_SKEL_METHOD=1 火烧法/Zhang-Suen：逐轮烧掉一圈，路越宽轮数越多，200ms 起
* 调用顺序          1) car_skeleton_process(gray, th)  2) 读 car_skel / car_skeleton_mask() 画图或上报
* 数据流向          灰度快照 -> 二值路面 -> 去孤立点 -> 跨暗缝 -> 反复烧 -> 每行中线 -> car_skel
* 本模块不读时钟、不碰硬件：计时在 CPU0（投递到出结果），启停判断也在 CPU0。
********************************************************************************************************************/
#include "car_skeleton.h"
#include <string.h>
/* CAR_SKELETON_ENABLE=0 时整段编译掉：全图缓冲区约 26KB，关掉就该一字节都不占。 */
#if CAR_SKELETON_ENABLE
/* 只把**数据**放进 cpu1_dsram（CPU1 的 120KB 空闲 RAM）：CPU1 本地读写最快，
 * CPU0 通过 SRI 读写这些数据也是硬件支持的。
 * 注意不要把 pragma 加在文件级 —— 那样连函数代码也会被塞进 DSPR，
 * 而让 CPU0 去 CPU1 的 DSPR 里取指令是不可靠的。代码留在 flash 里最稳。 */
#pragma section all "cpu1_dsram"

/* 内部缓冲区：ROI 上下各留 1 行、左右各留 1 列背景，细化时就不用在每个邻居上判越界。
 * 122 行 x 190 列 = 23180 字节；删除位图 120*188/8 = 2820 字节，再加 22.5KB 快照副本，合计约 48KB。 */
#define SKEL_STRIDE             (CAR_IMG_W + 2)
#define SKEL_BUF_SIZE           ((CAR_SKEL_ROWS + 2) * SKEL_STRIDE)
#define SKEL_PIXELS             ((uint32)CAR_SKEL_ROWS * CAR_IMG_W)
#define SKEL_DEL_BYTES          ((SKEL_PIXELS + 7) / 8)

/* CPU0 每投递一帧就往这里拷一份：CPU1 烧的时候 CPU0 的 cam_frame 早就被下一帧覆盖了，
 * 不能让 CPU1 直接读那个会变的缓冲区。22.5KB，和骨架缓冲区一起都在 cpu1_dsram。 */
static uint8 skel_src[MT9V03X_H][MT9V03X_W];

static uint8  skel_buf[SKEL_BUF_SIZE];
#if CAR_SKEL_TH_MODE
static uint32 skel_hist[256];                                // 骨架自己的灰度直方图（大津法用）
#endif
static uint16 skel_th;                                       // 骨架本帧用的阈值                               // 1 = 路面（会被逐轮烧掉）
#if CAR_SKEL_METHOD == 0
static uint8 skel_del[SKEL_DEL_BYTES];                              // 一轮里要删的点，按位存
#endif
/* 距离变换结果：每个路面像素到最近背景的距离（横竖 +2、对角 +3 的近似欧氏距离）。
 * 一个 188 像素宽的路面中心处约 188，用 1 字节够放。 */
#if CAR_SKEL_METHOD == 1
#define SKEL_DT_FAR     (210)                                       // 距离变换里的"无穷远"
static uint8 skel_dt[SKEL_PIXELS];
#endif
/* 火烧法的外接矩形（ROI 行/列，闭区间）：掩码只会越烧越小，取点火时的包围盒当扫描范围就够了。
 * 不这么做的话每轮都要扫全图 22560 点，60 轮就是 135 万次判断；有包围盒后越往后越快，
 * 所以把轮数上限提到 120（整幅宽的白块也能烧穿）几乎不额外花时间。 */
static uint16 skel_y0, skel_y1, skel_x0, skel_x1;

/* 跨核发布：写完数据/标志之后必须来一发，把 store buffer 真正刷到内存，
 * 否则对面那个核可能一直读旧值（实测症状：紫色骨架停在第一帧不动）。
 * 位置很关键 —— 要放在**写完**之后，放在前面等于没刷。 */
#if defined(__TASKING__)
#define CAR_IPC_PUBLISH()       __dsync()
#else
#define CAR_IPC_PUBLISH()       __sync_synchronize()
#endif
car_skeleton_info car_skel;                                         // 对外结果（CPU1 写，CPU0 读）
car_skeleton_ipc_struct car_skel_ipc;                               // 跨核握手

/* 发布副本：CPU1 烧完之后把**完整**的骨架和结果拷到这里，CPU0 只读这一份。
 * 不这么做的话，CPU0 会在 CPU1 正烧到一半时去画同一块缓冲区，屏上的紫线会跳、会缺、像卡住。 */
static uint8 skel_view[SKEL_BUF_SIZE];
car_skeleton_info car_skel_view;                                    // CPU0 用的结果（已发布）
#pragma section all restore                                    // 以上是数据，下面函数回到 flash

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     清空状态（上电调用一次）
// 参数说明     无
// 返回参数     无
// 逻辑说明     row_center 全部置 CAR_SKEL_NONE，任何一帧没算出骨架的行都不会被误当成第 0 列。
//-------------------------------------------------------------------------------------------------------------------
void car_skeleton_init (void)
{
    memset(skel_buf, 0, sizeof(skel_buf));
    memset(skel_view, 0, sizeof(skel_view));
    memset(&car_skel, 0, sizeof(car_skel));
    memset(&car_skel_view, 0, sizeof(car_skel_view));
    memset(car_skel.row_center, CAR_SKEL_NONE, sizeof(car_skel.row_center));
    memset(car_skel.alt_center, CAR_SKEL_NONE, sizeof(car_skel.alt_center));
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     取内部掩码首地址（只读），供屏幕叠加画骨架用
// 参数说明     无
// 返回参数     const uint8 *：每行 CAR_SKEL_STRIDE 字节；用 CAR_SKEL_AT(mask, y, x) 取值
//-------------------------------------------------------------------------------------------------------------------
const uint8 *car_skeleton_mask (void)
{
    return skel_view;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     状态短文本（串口/屏幕调试用）
// 参数说明     无
// 返回参数     "SK OK" 或 "SK --"
//-------------------------------------------------------------------------------------------------------------------
const char *car_skeleton_state (void)
{
    return car_skel.ok ? "SK OK" : "SK --";
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     灰度快照 -> ROI 二值掩码（含去孤立点、跨暗缝）
// 参数说明     gray：稳定快照首地址（cam_frame[0]）；th：本帧阈值（与 car_image 用的同一个）
// 返回参数     无
// 逻辑说明     判定规则 TH < gray <= 220，与 car_image.h 完全一致，所以两边看到的是同一片路面。
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     火烧法自己算阈值（大津法，隔点采样）
// 参数说明     gray：灰度快照首地址
// 返回参数     uint16：阈值，已限幅到 CAR_SKEL_TH_MIN..CAR_SKEL_TH_MAX
// 逻辑说明     骨架只看"路面在不在"，没必要跟着 car_image 的 TH 走 —— 那个 TH 是为循迹调的。
//              车头那段被灯打亮（或压在车影里）时，用别人调好的全局阈值切骨架，
//              近处路面会整段变成背景，骨架就缺一截（"车前那段没被二值化成道路"）。
//              这里按本帧自己的直方图找谷底，跟固定 TH 无关。隔 2 点采样，代价不到 1 ms。
#if CAR_SKEL_TH_MODE
//-------------------------------------------------------------------------------------------------------------------
static uint16 skel_otsu (const uint8 *gray)
{
    uint16 y, x, k;
    uint32 total = 0;
    uint32 sum_all = 0, sum_bg = 0, w_bg = 0;
    float  best = 0.0f;
    uint16 best_th = (uint16)CAR_SKEL_TH_MIN;

    memset(skel_hist, 0, sizeof(skel_hist));
    for(y = 0; y < CAR_SKEL_ROWS; y += 2)
    {
        const uint8 *src = gray + (uint32)(CAR_SKEL_ROW_TOP + y) * CAR_IMG_W;
        for(x = 0; x < CAR_IMG_W; x += 2)
        {
            skel_hist[src[x]] ++;
            total ++;
            sum_all += src[x];
        }
    }
    if(0 == total) { return (uint16)CAR_SKEL_TH_MIN; }

    for(k = 0; k < 256; k ++)
    {
        uint32 w_fg;
        int32  m_bg, m_fg, d;
        float  v;                                                   /* 类间方差要用浮点：w_bg*w_fg*d*d 会溢出 uint32 */

        w_bg += skel_hist[k];
        if(0 == w_bg) { continue; }
        sum_bg += (uint32)k * skel_hist[k];
        w_fg = total - w_bg;
        if(0 == w_fg) { break; }
        m_bg = (int32)(sum_bg / w_bg);
        m_fg = (int32)((sum_all - sum_bg) / w_fg);
        d    = m_bg - m_fg;
        v    = (float)w_bg * (float)w_fg * (float)d * (float)d;
        if(v > best)
        {
            best    = v;
            best_th = k;
        }
    }

    if(best_th < (uint16)CAR_SKEL_TH_MIN) { best_th = (uint16)CAR_SKEL_TH_MIN; }
    if(best_th > (uint16)CAR_SKEL_TH_MAX) { best_th = (uint16)CAR_SKEL_TH_MAX; }
    return best_th;
}
#endif


//-------------------------------------------------------------------------------------------------------------------
static void skel_input (const uint8 *gray, uint16 th)
{
    uint16 y, x;

#if CAR_SKEL_TH_MODE
    skel_th = skel_otsu(gray);                                      // 自己算，不跟着 car_image 的 TH
    (void)th;
#else
    skel_th = th;
#endif
    car_skel.th_used = skel_th;

    memset(skel_buf, 0, sizeof(skel_buf));                          // 边框保持 0，等于四周是背景

    for(y = 0; y < CAR_SKEL_ROWS; y ++)
    {
        const uint8 *src = gray + (uint32)(CAR_SKEL_ROW_TOP + y) * CAR_IMG_W;
        uint8 *md = &skel_buf[(y + 1) * SKEL_STRIDE];

        for(x = 0; x < CAR_IMG_W; x ++)
        {
            uint8 g = src[x];
            md[x + 1] = (uint8)((g > skel_th) && (g <= CAR_SKEL_WHITE_MAX));
        }
    }

#if CAR_SKEL_DENOISE
    /* 去孤立点：8 邻域里路面不足 2 个的点当噪点删掉。
     * 必须先做这一步 —— Zhang-Suen 会保护端点（B < 2 不删），不先清，噪点会原样留在骨架里。 */
    for(y = 0; y < CAR_SKEL_ROWS; y ++)
    {
        const uint8 *up = &skel_buf[(y + 0) * SKEL_STRIDE];
        uint8       *md = &skel_buf[(y + 1) * SKEL_STRIDE];
        const uint8 *dn = &skel_buf[(y + 2) * SKEL_STRIDE];

        for(x = 1; x <= CAR_IMG_W; x ++)
        {
            uint16 n;
            if(0 == md[x])
            {
                continue;
            }
            n  = (uint16)(up[x - 1] + up[x] + up[x + 1]);
            n += (uint16)(md[x - 1] + md[x + 1]);
            n += (uint16)(dn[x - 1] + dn[x] + dn[x + 1]);
            if(n < CAR_SKEL_DENOISE_MIN)
            {
                md[x] = 0;
            }
        }
    }
#endif

#if CAR_SKEL_GAP_MAX > 0
    /* 跨暗缝：同一行里宽度 <= CAR_SKEL_GAP_MAX 的背景段，两侧都是路面就补上。
     * 不补的话，暗缝在二值图里就是"路面内部的黑洞"，骨架会绕着洞走成一圈圈方框，
     * 完全不是中线 —— 离线实验里这条最坑，务必保留。 */
    for(y = 0; y < CAR_SKEL_ROWS; y ++)
    {
        uint8 *md = &skel_buf[(y + 1) * SKEL_STRIDE];
        uint16 s;

        x = 1;
        while(x <= CAR_IMG_W)
        {
            uint16 gap;
            if(md[x])
            {
                x ++;
                continue;
            }
            s = x;
            while((x <= CAR_IMG_W) && (0 == md[x]))
            {
                x ++;
            }
            gap = (uint16)(x - s);
            if((s > 1) && (x <= CAR_IMG_W) && (gap <= CAR_SKEL_GAP_MAX) && md[s - 1] && md[x])
            {
                while(s < x)
                {
                    md[s] = 1;
                    s ++;
                }
            }
        }
    }

    /* 竖向补缝：横向的阴影/黑胶带会把路面切成上下两截，按列再补一次。
     * 环道最容易被这个切断（一道横影正好压在环上），补完才是完整的一圈。 */
    for(x = 1; x <= CAR_IMG_W; x ++)
    {
        uint16 s;

        y = 1;
        while(y <= CAR_SKEL_ROWS)
        {
            uint16 gap;

            if(skel_buf[y * SKEL_STRIDE + x])
            {
                y ++;
                continue;
            }
            s = y;
            while((y <= CAR_SKEL_ROWS) && (0 == skel_buf[y * SKEL_STRIDE + x]))
            {
                y ++;
            }
            gap = (uint16)(y - s);
            if((s > 1) && (y <= CAR_SKEL_ROWS) && (gap <= CAR_SKEL_GAP_MAX)
               && skel_buf[(s - 1) * SKEL_STRIDE + x] && skel_buf[y * SKEL_STRIDE + x])
            {
                while(s < y)
                {
                    skel_buf[s * SKEL_STRIDE + x] = 1;
                    s ++;
                }
            }
        }
    }
#endif

    /* 点火时算一次外接矩形，后面每轮只在框里扫 */
    skel_y0 = CAR_SKEL_ROWS;
    skel_x0 = CAR_IMG_W;
    skel_y1 = 0;
    skel_x1 = 0;
    for(y = 0; y < CAR_SKEL_ROWS; y ++)
    {
        const uint8 *md = &skel_buf[(y + 1) * SKEL_STRIDE];
        for(x = 0; x < CAR_IMG_W; x ++)
        {
            if(md[x + 1])
            {
                if(y < skel_y0) { skel_y0 = (uint16)y; }
                if(y > skel_y1) { skel_y1 = (uint16)y; }
                if(x < skel_x0) { skel_x0 = (uint16)x; }
                if(x > skel_x1) { skel_x1 = (uint16)x; }
            }
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Zhang-Suen 的一个子迭代：标出这一遍能删的点，然后统一删掉
// 参数说明     step：0 = 子迭代 1，1 = 子迭代 2（两者约束方向相反，缺一个就会把 2 像素宽的线削断）
// 返回参数     这一遍删掉了几个点
// 逻辑说明     p2..p9 是 8 邻域（p2 上、顺时针）；B = 邻居里路面个数，A = 绕一圈 0->1 的跳变次数。
//              B 必须在 2~6（保护端点和内部点），A 必须正好 1（删了不能断、不能分叉）。
//              然后再加方向约束：子迭代 1 禁止"上下右同时是路面"，子迭代 2 换成"上下左"。
//              两个子迭代必须"同时更新"，所以这里先记位图再统一删，不能边扫边删。
#if CAR_SKEL_METHOD == 0
//-------------------------------------------------------------------------------------------------------------------
static uint16 skel_zsub (uint8 step)
{
    uint16 y, x, n = 0;
    uint16 y_lo, y_hi, x_lo, x_hi;
    uint32 i;

    memset(skel_del, 0, sizeof(skel_del));

    /* 最外一圈像素不参与细化（图像边界既不是路面边界也不是背景边界）。
     * 这条必须保留：路面贴着图像最下沿出画，如果让边框也一起烧，底边就成了"开口"，
     * 火会从缺口灌进来把整块路面吃掉 —— 实测会烧成一团散点（177 px、41 轮就停）。
     * 代价：图像最下面那一行会留成一条横线，屏上能看到，属正常现象。 */
    /* 只在包围盒里扫（框外的点早就是背景了）：整幅宽的白块也是越烧越小、越烧越快 */
    y_lo = (skel_y0 > 1) ? skel_y0 : 1;
    y_hi = (skel_y1 < (CAR_SKEL_ROWS - 2)) ? skel_y1 : (uint16)(CAR_SKEL_ROWS - 2);
    x_lo = ((skel_x0 + 1) > 2) ? (uint16)(skel_x0 + 1) : 2;
    /* 注意 +1：skel_x1 是 ROI 列号，缓冲区里要 +1 才是同一列（左右两侧都必须覆盖到，
     * 少算一列的话那一列永远不会被烧掉，整片路面永远收敛不了 —— 实测 px 从 292 涨到 458）。 */
    x_hi = ((skel_x1 + 1) < (CAR_IMG_W - 1)) ? (uint16)(skel_x1 + 1) : (uint16)(CAR_IMG_W - 1);
    if((CAR_SKEL_ROWS < 3) || (CAR_IMG_W < 3) || (y_lo > y_hi) || (x_lo > x_hi))
    {
        return 0;
    }

    for(y = y_lo; y <= y_hi; y ++)
    {
        const uint8 *up = &skel_buf[(y + 0) * SKEL_STRIDE];
        const uint8 *md = &skel_buf[(y + 1) * SKEL_STRIDE];
        const uint8 *dn = &skel_buf[(y + 2) * SKEL_STRIDE];

        for(x = x_lo; x <= x_hi; x ++)
        {
            uint8 p2, p3, p4, p5, p6, p7, p8, p9, b, a;

            if(0 == md[x])
            {
                continue;
            }

            p2 = up[x];                                             // 上
            p3 = up[x + 1];                                         // 右上
            p4 = md[x + 1];                                         // 右
            p5 = dn[x + 1];                                         // 右下
            p6 = dn[x];                                             // 下
            p7 = dn[x - 1];                                         // 左下
            p8 = md[x - 1];                                         // 左
            p9 = up[x - 1];                                         // 左上

            b = (uint8)(p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9);
            if((b < 2) || (b > 6))
            {
                continue;                                           // 端点 / 孤点 / 内部点：不动
            }

            a  = (uint8)((0 == p2) && p3);
            a += (uint8)((0 == p3) && p4);
            a += (uint8)((0 == p4) && p5);
            a += (uint8)((0 == p5) && p6);
            a += (uint8)((0 == p6) && p7);
            a += (uint8)((0 == p7) && p8);
            a += (uint8)((0 == p8) && p9);
            a += (uint8)((0 == p9) && p2);
            if(1 != a)
            {
                continue;                                           // 删了会断或分叉
            }

            if(0 == step)
            {
                if(p2 && p4 && p6) { continue; }
                if(p4 && p6 && p8) { continue; }
            }
            else
            {
                if(p2 && p4 && p8) { continue; }
                if(p2 && p6 && p8) { continue; }
            }

            i = (uint32)y * CAR_IMG_W + (uint16)(x - 1);
            skel_del[i >> 3] |= (uint8)(1u << (i & 7));
            n ++;
        }
    }

    for(y = y_lo; y <= y_hi; y ++)
    {
        uint8 *md = &skel_buf[(y + 1) * SKEL_STRIDE];

        for(x = x_lo; x <= x_hi; x ++)
        {
            /* 索引里存的是 x-1（ROI 列），删的也必须是同一列：
             * 缓冲区第 x 列 == ROI 第 x-1 列。原来写的是 md[x+1]，等于永远删右邻居，
             * 于是路面被"斜着"侵蚀，一条直线最后会留下两列、中间还空一格。 */
            i = (uint32)y * CAR_IMG_W + (uint16)(x - 1);
            if(skel_del[i >> 3] & (uint8)(1u << (i & 7)))
            {
                md[x] = 0;
            }
        }
    }

    return n;
}
#endif


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把保护用的最外一圈从骨架里去掉
// 参数说明     无
// 返回参数     无
// 逻辑说明     【重要】细化时必须保护最外一圈（见 skel_zsub），否则路面贴着图像边缘就成了「开口」，
//              火焰会从缺口灌进去把整块路面吃掉。但那一圈保护下来的像素**不该算骨架**：
//              路一贴着图像边缘，它就会变成一条横贯画面的粗线，加上中间那根竖线，屏上就是「十字」，
//              再绕一圈就是「回环」。所以烧完之后把最外一圈直接丢掉。
#if CAR_SKEL_METHOD == 0
//-------------------------------------------------------------------------------------------------------------------
static void skel_drop_border (void)
{
    uint16 y, x;

    for(x = 1; x <= CAR_IMG_W; x ++)
    {
        skel_buf[1 * SKEL_STRIDE + x] = 0;                       // ROI 最上一行
        skel_buf[CAR_SKEL_ROWS * SKEL_STRIDE + x] = 0;           // ROI 最下一行（贴车头）
    }
    for(y = 1; y <= CAR_SKEL_ROWS; y ++)
    {
        skel_buf[y * SKEL_STRIDE + 1] = 0;                        // 最左列
        skel_buf[y * SKEL_STRIDE + CAR_IMG_W] = 0;                // 最右列
    }
}
#endif


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     统计骨架像素个数，并自下而上把每行的骨架串成一条中线
// 参数说明     无（读 skel_buf）
// 返回参数     骨架像素总数
// 逻辑说明     从车头往上扫：每行可能有多段骨架（岔口就是两股），取中心离"上一行选中"最近的那一段，
//              这样岔口处只会跟住一股，而不是把两股的平均位置当成中线。
//-------------------------------------------------------------------------------------------------------------------
static uint16 skel_track (void)
{
    int16  y, x;
    int16  ref = CAR_IMG_CENTER;                                    // 上一行选中的中线列
    uint16 px = 0;
    uint8  forks = 0;

    for(y = CAR_SKEL_ROWS - 1;y >= 0;y --)
    {
        const uint8 *md = &skel_buf[((y + 1) * SKEL_STRIDE) + 1];    // 指向 ROI 第 y 行的第 0 列
        int16 best = -1;
        int16 best_dist = 0x7FFF;
        int16 alt  = -1;                                            // 次近的那一股（十字横向臂 / 环岛另一侧）
        int16 alt_dist = 0x7FFF;

        x = 0;
        while(x < CAR_IMG_W)
        {
            int16 s, c, dist;

            while((x < CAR_IMG_W) && (0 == md[x]))                  // 跳过背景
            {
                x ++;
            }
            if(x >= CAR_IMG_W)
            {
                break;
            }
            s = x;
            while((x < CAR_IMG_W) && md[x])                         // 这一整段骨架
            {
                px ++;
                x ++;
            }
            c = (int16)((s + x - 1) / 2);                           // 这一段的中点
            dist = (int16)((c > ref) ? (c - ref) : (ref - c));
            if(dist < best_dist)
            {
                alt      = best;                                    // 原来的最近股降级成次近股
                alt_dist = best_dist;
                best_dist = dist;
                best = c;
            }
            else if(dist < alt_dist)
            {
                alt_dist = dist;
                alt = c;
            }
        }

        if(best < 0)
        {
            car_skel.row_center[y] = CAR_SKEL_NONE;                 // 这一行没骨架，位置沿用上一行的
            car_skel.alt_center[y]  = CAR_SKEL_NONE;
        }
        else
        {
            car_skel.row_center[y] = (uint8)best;
            ref = best;
            if(alt >= 0)
            {
                car_skel.alt_center[y] = (uint8)alt;                // 另一股：十字的横向臂 / 环的另一侧
                if(forks < 0xFF) { forks ++; }
            }
            else
            {
                car_skel.alt_center[y] = CAR_SKEL_NONE;
            }
        }
    }

    car_skel.fork_rows = forks;
    return px;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     只留中线经过的那一股骨架，把岔枝 / 绕圈的枝干扔掉
// 参数说明     无（读 car_skel.row_center，改 skel_buf）
// 返回参数     无
// 逻辑说明     这是屏幕上「十字 + 回环」的根因：骨架是"中轴"，它天生会朝路的四个角长岔枝，
//              路中间有个洞（反光、暗缝、贴纸）时还会绕着洞转一圈 —— 那都是数学上正确的中轴，
//              但不是我们要的中线。逐行跟踪已经选好了"离上一行最近的那一股"，
//              所以把不在这一股附近（±2 像素）的骨架点全部删掉，屏幕上就只剩一条连续的中线。
//              只影响显示和统计，不影响 car_skel.row_center / err_norm。
#if CAR_SKEL_KEEP_PATH
//-------------------------------------------------------------------------------------------------------------------
static void skel_keep_path (void)
{
    int16 y, x, c;

    for(y = 0; y < CAR_SKEL_ROWS; y ++)
    {
        c = (int16)car_skel.row_center[y];
        for(x = 1; x <= CAR_IMG_W; x ++)
        {
            if((CAR_SKEL_NONE == c) || (x < (c - 2)) || (x > (c + 2)))
            {
                skel_buf[(uint32)(y + 1) * SKEL_STRIDE + x] = 0;
            }
        }
    }
}
#endif


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     由三条采样行算归一化偏差，口径和 car_image 的 err_norm 一致
// 参数说明     无
// 返回参数     无；写 car_skel.near/mid/far_center 和 err_norm
// 逻辑说明     缺行用相邻行顶替；三行都没有就报 0（此时 ok 已经是 0，上层不会拿去用）。
//-------------------------------------------------------------------------------------------------------------------
static void skel_metrics (void)
{
    int16 c_near = (int16)car_skel.row_center[CAR_SKEL_ROW_NEAR];
    int16 c_mid  = (int16)car_skel.row_center[CAR_SKEL_ROW_MID];
    int16 c_far  = (int16)car_skel.row_center[CAR_SKEL_ROW_FAR];
    int32 err;

    if(CAR_SKEL_NONE == c_near) { c_near = (CAR_SKEL_NONE != c_mid) ? c_mid : c_far; }
    if(CAR_SKEL_NONE == c_mid)  { c_mid  = c_near; }
    if(CAR_SKEL_NONE == c_far)  { c_far  = c_mid; }

    car_skel.near_center = (uint8)c_near;
    car_skel.mid_center  = (uint8)c_mid;
    car_skel.far_center  = (uint8)c_far;

    if(CAR_SKEL_NONE == c_near)
    {
        car_skel.err_norm = 0;
        return;
    }

    err  = (int32)(c_near - CAR_IMG_CENTER) * CAR_SKEL_WEIGHT_NEAR;
    err += (int32)(c_mid  - CAR_IMG_CENTER) * CAR_SKEL_WEIGHT_MID;
    err += (int32)(c_far  - CAR_IMG_CENTER) * CAR_SKEL_WEIGHT_FAR;
    err  = err / (CAR_SKEL_WEIGHT_NEAR + CAR_SKEL_WEIGHT_MID + CAR_SKEL_WEIGHT_FAR);
    err  = err * 1000 / CAR_IMG_CENTER;
    if(err >  1000) { err =  1000; }
    if(err < -1000) { err = -1000; }
    car_skel.err_norm = (int16)err;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     距离变换：算每个路面像素离最近的背景有多远
// 参数说明     无（读 skel_buf，写 skel_dt）
// 返回参数     无
// 逻辑说明     两遍扫描（左上->右下、右下->左上），横竖方向代价 2、对角代价 3，
//              近似真实欧氏距离（√2≈1.41，2:3 是标准 chamfer）。
//              ROI 边界外面就是背景，所以先把最外一圈压成 2，否则贴着画面边缘的路面会以为自己是中心。
//              复杂度 O(像素数)，和路面有多宽**无关** —— 这正是它能替代逐轮火烧的原因。
#if CAR_SKEL_METHOD == 1
//-------------------------------------------------------------------------------------------------------------------
static void skel_dt_build (void)
{
    int16  y, x;
    uint16 v;
    uint32 i;

    for(y = 0; y < CAR_SKEL_ROWS; y ++)
    {
        const uint8 *row = &skel_buf[(uint32)(y + 1) * SKEL_STRIDE + 1];
        uint8 *dt = &skel_dt[(uint32)y * CAR_IMG_W];
        for(x = 0; x < CAR_IMG_W; x ++)
        {
            dt[x] = row[x] ? (uint8)SKEL_DT_FAR : 0;
        }
    }

    for(x = 0; x < CAR_IMG_W; x ++)                                     // 最上一行 / 最下一行外面是背景
    {
        if(skel_dt[x]) { skel_dt[x] = 2; }
        i = (uint32)(CAR_SKEL_ROWS - 1) * CAR_IMG_W + x;
        if(skel_dt[i]) { skel_dt[i] = 2; }
    }
    for(y = 0; y < CAR_SKEL_ROWS; y ++)                                 // 最左列 / 最右列同理
    {
        i = (uint32)y * CAR_IMG_W;
        if(skel_dt[i]) { skel_dt[i] = 2; }
        i = (uint32)y * CAR_IMG_W + CAR_IMG_W - 1;
        if(skel_dt[i]) { skel_dt[i] = 2; }
    }

    for(y = 0; y < CAR_SKEL_ROWS; y ++)                                 // 前向：上 / 左 / 左上 / 右上
    {
        uint8 *dt = &skel_dt[(uint32)y * CAR_IMG_W];
        const uint8 *up = (y > 0) ? (dt - CAR_IMG_W) : 0;
        for(x = 0; x < CAR_IMG_W; x ++)
        {
            if(0 == dt[x]) { continue; }
            v = dt[x];
            if(up)
            {
                if(((uint16)up[x] + 2) < v) { v = (uint16)up[x] + 2; }
                if((x > 0) && (((uint16)up[x - 1] + 3) < v)) { v = (uint16)up[x - 1] + 3; }
                if(((x + 1) < CAR_IMG_W) && (((uint16)up[x + 1] + 3) < v)) { v = (uint16)up[x + 1] + 3; }
            }
            if((x > 0) && (((uint16)dt[x - 1] + 2) < v)) { v = (uint16)dt[x - 1] + 2; }
            dt[x] = (uint8)v;
        }
    }

    for(y = CAR_SKEL_ROWS - 1; y >= 0; y --)                            // 后向：下 / 右 / 左下 / 右下
    {
        uint8 *dt = &skel_dt[(uint32)y * CAR_IMG_W];
        const uint8 *dn = ((y + 1) < CAR_SKEL_ROWS) ? (dt + CAR_IMG_W) : 0;
        for(x = CAR_IMG_W - 1; x >= 0; x --)
        {
            if(0 == dt[x]) { continue; }
            v = dt[x];
            if(dn)
            {
                if(((uint16)dn[x] + 2) < v) { v = (uint16)dn[x] + 2; }
                if((x > 0) && (((uint16)dn[x - 1] + 3) < v)) { v = (uint16)dn[x - 1] + 3; }
                if(((x + 1) < CAR_IMG_W) && (((uint16)dn[x + 1] + 3) < v)) { v = (uint16)dn[x + 1] + 3; }
            }
            if(((x + 1) < CAR_IMG_W) && (((uint16)dt[x + 1] + 2) < v)) { v = (uint16)dt[x + 1] + 2; }
            dt[x] = (uint8)v;
        }
    }
}
#endif


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     取距离变换的脊线当骨架（就是最大圆盘的圆心轨迹）
// 参数说明     无（读 skel_dt，写 skel_buf）
// 返回参数     uint16：骨架像素个数
// 逻辑说明     一个点比周围 8 个邻居都不小、而且至少比一个邻居大，它就是"山脊"。
//              只认"不比任何邻居小"的点：刚好等于邻居的平台必须保留，否则水平/垂直路面会整条断掉。
//              代价是平台处可能有 2 像素宽（均匀宽的路面中间常有两行距离完全相同），
//              这在 1.5 倍缩小的屏幕上完全看不出，换来的是**连通不断线**——比强求 1 像素更重要。
//              贴着画面边缘的路面不会被算进来 —— 它的距离很小，成不了脊线，所以不会再出"边缘一条横杠"。
#if CAR_SKEL_METHOD == 1
//-------------------------------------------------------------------------------------------------------------------
static uint16 skel_ridge (void)
{
    int16  y, x, dy, dx;
    uint16 count = 0;

    for(y = 0; y < CAR_SKEL_ROWS; y ++)
    {
        for(x = 0; x < CAR_IMG_W; x ++)
        {
            uint8 v = skel_dt[(uint32)y * CAR_IMG_W + x];
            uint8 big = 1;
            uint8 small = 0;

            if(0 == v) { continue; }
            for(dy = -1; dy <= 1; dy ++)
            {
                int16 ny = (int16)(y + dy);
                if((ny < 0) || (ny >= CAR_SKEL_ROWS)) { continue; }
                for(dx = -1; dx <= 1; dx ++)
                {
                    int16 nx = (int16)(x + dx);
                    uint8 nv;
                    if((0 == dy) && (0 == dx)) { continue; }
                    nv = ((nx >= 0) && (nx < CAR_IMG_W)) ? skel_dt[(uint32)ny * CAR_IMG_W + nx] : 0;
                    if(nv > v) { big = 0; }
                    else if(nv < v) { small = 1; }
                }
            }
            (void)small;                                                // 平台允许保留（见下）
            if(big)
            {
                skel_buf[(uint32)(y + 1) * SKEL_STRIDE + x + 1] = 1;
                count ++;
            }
        }
    }

    return count;
}
#endif


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     处理一帧：点火 -> 反复烧 -> 收敛 -> 出每行中线
// 参数说明     gray：稳定灰度快照首地址（cam_frame[0]，必须还没被二值预览改过）
// 参数说明     threshold：本帧阈值，直接传 cam_info.threshold
// 返回参数     uint8：1 = 算出了骨架；0 = 这一帧没有可用路面
// 逻辑说明     一圈 = 子迭代 1 + 子迭代 2 = 从两边各烧掉一层；一圈下来一个点都没烧掉就是火焰全熄，
//              剩下的就是骨架。CAR_SKEL_MAX_ITER 是安全上限：真的烧到上限说明路面比预算更宽，
//              此时拿到的是"粗骨架"，把 CAR_SKEL_ROW_TOP 调大（少看好几行）或加 MAX_ITER。
//-------------------------------------------------------------------------------------------------------------------
uint8 car_skeleton_process (const uint8 *gray, uint16 threshold)
{
    uint16 px;

    car_skel.px = 0;
    car_skel.rounds = 0;
    car_skel.fork_rows = 0;
    car_skel.err_norm = 0;
    car_skel.ok = 0;
    car_skel.near_center = CAR_SKEL_NONE;
    car_skel.mid_center  = CAR_SKEL_NONE;
    car_skel.far_center  = CAR_SKEL_NONE;

    skel_input(gray, threshold);                                    // 二值 + 去孤立点 + 补暗缝

#if CAR_SKEL_METHOD == 0
    {
        uint8 rounds = 0;

        while(rounds < CAR_SKEL_MAX_ITER)
        {
            uint16 burned;

            rounds ++;
            burned  = skel_zsub(0);
            burned += skel_zsub(1);
            if(0 == burned)
            {
                break;                                              // 火焰全部熄灭
            }
        }
        car_skel.rounds = rounds;
        skel_drop_border();                                         // 保护用的一圈不能算骨架（否则是十字/回环）
    }
#else
    skel_dt_build();                                                // 两遍扫描出距离
    memset(skel_buf, 0, sizeof(skel_buf));                          // 清掉原图，腾出来放骨架
    (void)skel_ridge();                                             // 脊线就是骨架
    car_skel.rounds = 2;                                            // 两遍扫描（语义：跑了多少遍）
#endif

    px = skel_track();
#if CAR_SKEL_KEEP_PATH
    /* 只留跟踪选中的那一股：岔枝、绕洞的圈都会被删掉。注意它会把**环岛也切掉一半**，
     * 所以默认关掉 —— 想看完整环岛/十字就保持 0。 */
    skel_keep_path();
    px = skel_track();
#endif
    skel_metrics();

    car_skel.px = px;
    car_skel.ok = (uint8)(px > 0);

    return car_skel.ok;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CPU0 侧：投递一帧给 CPU1 去烧（不阻塞，不等待）
// 参数说明     gray：CPU0 的稳定灰度快照首地址（cam_frame[0]）；threshold：本帧阈值
// 返回参数     uint8：1 = 已投递；0 = CPU1 还在烧上一帧，这一帧直接跳过
// 逻辑说明     只有 (busy==0 && req==0) 才拷贝快照 —— 保证 CPU1 正在读的那份 skel_src 不会被改写。
//              拷贝 22.5KB 大约零点几毫秒，而且只在 CPU1 空闲时才有，CPU0 帧率不受影响。
//-------------------------------------------------------------------------------------------------------------------
uint8 car_skeleton_request (const uint8 *gray, uint16 threshold)
{
    if(car_skel_ipc.busy || car_skel_ipc.req)
    {
        return 0;                                                   // 上一帧还没烧完，跳过
    }

    memcpy(skel_src, gray, sizeof(skel_src));
    car_skel_ipc.th = threshold;
    CAR_IPC_PUBLISH();                                              // 快照先落到内存
    car_skel_ipc.req = 1;
    CAR_IPC_PUBLISH();                                              // 再让 req=1 真正可见
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CPU1 侧：在主循环里反复调用，有请求就烧一帧
// 参数说明     无
// 返回参数     无
// 逻辑说明     为空转设计：没有请求时只读一个字节就返回，几乎不占时间。烧一帧约 150~250ms，
//              这期间 busy=1，CPU0 那边 request() 会自动跳过新帧，互不干扰。
//-------------------------------------------------------------------------------------------------------------------
void car_skeleton_worker (void)
{
    if(0 == car_skel_ipc.req)
    {
        return;
    }

    car_skel_ipc.req = 0;
    car_skel_ipc.busy = 1;
    CAR_IPC_PUBLISH();

    car_skeleton_process(skel_src[0], car_skel_ipc.th);

    /* 烧完了：把完整结果拷到发布副本。CPU0 只读这份，所以它看到的永远是「烧完那一刻」的状态，
     * 不会画到一半被改。拷贝在 CPU1 本地内存里做，约 0.5ms。 */
    car_skeleton_publish();

    car_skel_ipc.runs ++;                                           // 结果先写好
    car_skel_ipc.busy = 0;
    CAR_IPC_PUBLISH();                                              // 再一次性刷出去：runs + busy
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把工作区的骨架和结果发布成 CPU0 可读的一份（双缓冲）
// 参数说明     无（读 skel_buf / car_skel，写 skel_view / car_skel_view）
// 返回参数     无
// 逻辑说明     CPU0 画图只读 view，所以它看到的永远是
//              某一次烧完之后的完整状态，不会画到烧了一半的骨架，也不会读到过期的中线数组。
//              正常由 CPU1 的 worker 在烧完后调用；副核没出结果时 CPU0 的兜底路径也会调用。
//-------------------------------------------------------------------------------------------------------------------
void car_skeleton_publish (void)
{
    memcpy(skel_view, skel_buf, sizeof(skel_view));
    car_skel_view = car_skel;
    CAR_IPC_PUBLISH();
}

#else
typedef int car_skeleton_disabled_t;                           // ENABLE=0：留个声明，避免空编译单元
#endif
