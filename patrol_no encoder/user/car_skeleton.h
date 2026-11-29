/*********************************************************************************************************************
* TC264 智能车 —— 火烧法骨架抽取（图像细化）  car_skeleton.h
*
* 只干一件事：把白色路面"烧"成一条 1 像素宽的中线。
*     灰度图 -> 二值路面 -> 去孤立点 -> 跨暗缝 -> Zhang-Suen 细化 -> 每行中线
*
* 原理（博客原文 http://www.cnblogs.com/zhazhiqiang/p/4487950.html ）：
*     "设想在同一时刻，将目标的边缘线都点燃，火的前沿以匀速向内部蔓延，
*      当前沿相交时火焰熄灭，火焰熄灭点的集合就是骨架。"
* Zhang-Suen 就是这个过程的离散实现：每一轮从两个方向各烧掉一层可删的点。
*
* 为什么要限制在"停车时"算（RAM 也要看一眼）：
*     火要"烧穿"路面才有中线。路面宽约 100 像素，每轮两边各烧 1 像素，所以要 ~50 轮。
*     一帧 188x120 全图 50 轮细化在 200MHz 上大概 150~250ms，塞不进 25ms 控制周期，
*     甚至会让主循环变慢、触发 150ms 图像超时停车。
*     所以默认只在停车状态算（CAR_SKELETON_WHILE_RUNNING=0），用它上板看骨架长什么样、
*     骨架中线和你现在的灰度中线差多少。
*     跑在哪个核：**CPU1**。骨架缓冲区、快照副本、结果结构体全部放在 cpu1_dsram（120KB，本来是空闲的），
* CPU0 只负责投递一帧 + 读结果，全程不阻塞 —— 所以再也不会有"5 帧"那种事了。
*
* 图像坐标与 car_image.h 一致：row 0 最远，row 119 贴车头，中心列 CAR_IMG_CENTER = 94。
* 本模块不碰电机、舵机、屏幕，也不做停车判断；计时由调用方负责（模块不依赖系统时钟）。
********************************************************************************************************************/
#ifndef _car_skeleton_h_
#define _car_skeleton_h_

#include "zf_common_headfile.h"
#include "car_config.h"
#include "car_image.h"

//=================================================== 一、只改这一段 ===================================================

#ifndef CAR_SKEL_TH_MODE
#define CAR_SKEL_TH_MODE        (1)                         // 二值化阈值从哪来：
                                                            // 0 = 直接用 car_image 的 TH（沿用旧行为）
                                                            // 1 = 火烧法自己按大津法算（默认）
                                                            //     车头那段被灯打亮/压在车影里时，拿别人调好的全局 TH
                                                            //     切骨架，近处路面会整段判成背景，骨架就缺一截
#endif
#ifndef CAR_SKEL_TH_MIN
#define CAR_SKEL_TH_MIN         (30)                        // 自己算的阈值下限
#endif
#ifndef CAR_SKEL_TH_MAX
#define CAR_SKEL_TH_MAX         (200)                       // 自己算的阈值上限
#endif
#ifndef CAR_SKEL_WHITE_MAX
#define CAR_SKEL_WHITE_MAX      (255)                       // 路面灰度上限。255 = 不排除过曝：
                                                            // 环道顶上被灯打爆（>220）也能连起来；
                                                            // 想和 car_image 完全一致就改回 220
#endif
/* 必须从 0（全图）开始算！这条踩过坑：只取下半段（比如从第 48 行开始 = 72 行高）时，
 * 高度比路宽（约 105 像素）还小，上下两条火前沿会先在中间相遇，骨架被烧成一条横线 + 两股斜边，
 * 跟中线毫无关系。骨架要的是**整个形状**的中轴，不能拿窗口去截。 */
#define CAR_SKEL_ROW_TOP        (0)                         // 0 = 全图；只在极缺时间时才往上抬，且必须保证 ROI 高度 > 路宽
#define CAR_SKEL_METHOD         (0)                         // 0 = 火烧法 / Zhang-Suen（默认，形状最正）
                                                            // 1 = 距离变换 / 最大圆盘（快，但会朝四个角长岔枝、绕洞转圈）
#define CAR_SKEL_MAX_ITER       (120)                       // 0 法：最多烧几轮。路面越宽轮数越多：
                                                            // 100 像素宽约 50 轮，整幅宽的白块要 100 轮以上
#define CAR_SKELETON_STUCK_MS   (2000)                      // CPU1 的 busy 挂超过这么久就认定对面卡住，CPU0 强制放开自愈
#define CAR_SKELETON_STALE_MS   (1500)                      // 超过这么久没拿到新结果就当
                                                            // 过期：屏上不画旧骨架，避免紫色残留
#define CAR_SKEL_KEEP_PATH      (0)                         // 1 = 只留跟踪选中的那一股骨架（会把环岛切断！）
                                                            // 0 = 显示完整骨架（环岛/十字都能看全）—— 默认
#define CAR_SKELETON_CPU0_FALLBACK (1)                      // 停车时副核 1.5s 没出结果就让 CPU0 兜底烧一次
#ifndef CAR_SKEL_GAP_MAX
#define CAR_SKEL_GAP_MAX        (3)                         // 补掉几个像素宽的暗缝（横竖都补）。
                                                            // 1 只能补最细的缝，实测脏路面要 3 才不会断
#endif
#ifndef CAR_SKEL_ALT_MARK_MAX
#define CAR_SKEL_ALT_MARK_MAX   (12)                        // 屏上把「另一股」标成黄色的门限：
                                                            // 两股相距 <= 这么多像素才画（这就是岔口/环的结合点）。
                                                            // 0 = 不画黄线；调大一点黄线更长，120 行里最多 6~20 行，
                                                            // 再大（40 以上）整屏都是黄的，别那么干
#endif
#define CAR_SKEL_DIST(a, b)     ((uint16)(((uint16)(a) > (uint16)(b)) ? ((uint16)(a) - (uint16)(b)) : ((uint16)(b) - (uint16)(a))))
#ifndef CAR_SKEL_DENOISE
#define CAR_SKEL_DENOISE        (1)                         // 1 = 细化前先删孤立点（反光噪点）
#endif
#ifndef CAR_SKEL_DENOISE_MIN
#define CAR_SKEL_DENOISE_MIN    (1)                         // 邻居少于几个就删。1 = 只删完全孤立的点；
                                                            // 2 = 连 1 像素宽的细路也删（远端会整段消失）
#endif

//=================================================== 二、下面不用改 ===================================================

#define CAR_SKEL_ROWS           (CAR_IMG_H - CAR_SKEL_ROW_TOP)      // ROI 行数：默认 120（全图）
#define CAR_SKEL_NONE           (0xFF)                              // row_center[] 里表示"这一行没有骨架"
// 三条采样行（ROI 行号；ROW_TOP=0 时就是图像行 y = 114 / 67 / 4，大致对应固件里的近/中/远）
#define CAR_SKEL_ROW_NEAR       (CAR_SKEL_ROWS - 6)
#define CAR_SKEL_ROW_MID        (CAR_SKEL_ROWS * 56 / 100)
#define CAR_SKEL_ROW_FAR        (4)
// 与 car_image.h 的 CAR_IMG_WEIGHT_NEAR/MID/FAR = 2/3/5 保持一致，方便和 err_norm 直接对比
#define CAR_SKEL_WEIGHT_NEAR    (2)
#define CAR_SKEL_WEIGHT_MID     (3)
#define CAR_SKEL_WEIGHT_FAR     (5)

/* 内部缓冲区每一行按 (CAR_IMG_W + 2) 字节存放，左右各留 1 列背景，用来省掉细化时的越界判断。
 * 取 ROI 内第 y 行第 x 列（y、x 都是 ROI 坐标）：CAR_SKEL_AT(mask, y, x) */
#define CAR_SKEL_STRIDE         (CAR_IMG_W + 2)
#define CAR_SKEL_AT(mask, y, x) ((mask)[(((y) + 1) * CAR_SKEL_STRIDE) + ((x) + 1)])

//=================================================== 三、跨核接口（CPU0 <-> CPU1） ===================================================

/* 分工：CPU0 在图像分支里 car_skeleton_request() 丢一帧过来就继续跑；CPU1 空转时看到请求就烧一帧，
 * 把结果写进 car_skel，然后回到空转。两边靠 req / busy / runs 三个字节握手，没有锁：
 *     CPU0:  request() 只在 (busy==0 && req==0) 时才拷快照并置 req=1，返回 0 表示 CPU1 还在忙、这一帧跳过
 *     CPU1:  worker()  看到 req 就先清 req、置 busy=1，烧完把 busy 清 0、runs++
 *     CPU0:  发现 runs 变了就是拿到了新结果（busy==1 期间 car_skel 可能是半新半旧，别拿去用）
 * 数据顺序用 CAR_IPC_BARRIER() 保证：先写数据再置标志。 */
typedef struct
{
    volatile uint8  req;                                        // CPU0 置 1：有一帧等着烧
    volatile uint8  busy;                                       // CPU1 置 1：正在烧
    volatile uint8  runs;                                       // CPU1 每烧完一帧 +1，CPU0 靠它判断结果新旧
    uint16          th;                                         // CPU0 写的本帧阈值
}car_skeleton_ipc_struct;

extern car_skeleton_ipc_struct car_skel_ipc;

//=================================================== 四、识别结果 ===================================================

typedef struct
{
    uint8  ok;                                                  // 1 = 本帧算出了骨架（px > 0）
    uint8  rounds;                                              // 实际烧了几轮（到 CAR_SKEL_MAX_ITER 还没烧完 = 路面比预算更宽）
    uint16 px;                                                  // 骨架像素数
    uint16 ms;                                                  // 本次耗时，ms；由调用方填（模块自己不读时钟）
    uint8  near_center, mid_center, far_center;                 // 三条采样行的骨架中线列坐标，CAR_SKEL_NONE = 该行没有
    int16  err_norm;                                            // 用骨架中线算的归一化偏差 -1000~1000，与 car_image 的 err_norm 同一口径
    uint8  row_center[CAR_SKEL_ROWS];                           // 每行骨架中线（自下而上跟踪，岔口只跟离上一行最近的那股）
    uint8  alt_center[CAR_SKEL_ROWS];                           // 每行「另一股」骨架的中心列，CAR_SKEL_NONE = 这一行只有一股。
                                                                // 十字的横向臂、环岛的另一侧都在这儿：屏上画成黄色，
                                                                // 一眼就能看出"这里还有一条路"，而不是所有骨架都一个颜色
    uint8  fork_rows;                                           // 本帧有几行骨架不止一股（十字/岔口/环岛的特征行数）
    uint16 th_used;                                             // 本帧骨架二值化实际用的阈值（TH_MODE=1 时是骨架自己算的）
}car_skeleton_info;

extern car_skeleton_info car_skel;                                  // CPU1 的工作结果（烧的过程中会变）
extern car_skeleton_info car_skel_view;                             // 已发布的完整结果，CPU0 用这个

//=================================================== 五、对外函数 ===================================================

void          car_skeleton_init     (void);                    // 上电调用（放在 CPU1 的 core1_main 里）
uint8         car_skeleton_process  (const uint8 *gray, uint16 threshold);   // 同步烧一帧（主机测试/调试用）
uint8         car_skeleton_request  (const uint8 *gray, uint16 threshold);   // CPU0 用：投递一帧，0 = CPU1 忙
void          car_skeleton_worker   (void);                    // CPU1 用：主循环里反复调用
void          car_skeleton_publish  (void);                    // 把工作区结果发布成 CPU0 可读的一份
const uint8  *car_skeleton_mask     (void);                    // CPU0 用：画骨架时的取像素入口
const char   *car_skeleton_state    (void);

#endif
