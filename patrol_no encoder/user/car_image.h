/*********************************************************************************************************************
* TC264 智能车 —— 摄像头图像识别（巡线）模块  car_image.h
*
* 这个模块只干一件事：看图。
*     灰度图 -> 二值化 -> 逐行找线 -> 算出每行中线 -> 算出车相对赛道的偏差 -> 给一个位置状态
*
* 它不碰电机、不碰舵机、不碰屏幕、不进中断，所以可以单独测、上层想怎么控制都行。
*
* 用法（三行）
*     car_image_init();                                                                    // 上电调用一次
*     // CPU0 copies the completed DMA frame before releasing finish_flag.
*     car_image_process_gray(snapshot, &info);
*
* 图像坐标约定（后面所有代码都按这个来，记住它）
*     mt9v03x_image[row][col]
*         row = 0     图像最上面  -> 看得最远
*         row = 119   图像最下面  -> 贴着车头
*         col = 0     最左边
*         col = 187   最右边
*
*     偏差 err = 本帧中线 - 图像中心(94)
*         err > 0  ->  赛道中心在图像右边  ->  车偏左了  ->  方向要往右打
*         err < 0  ->  赛道中心在图像左边  ->  车偏右了  ->  方向要往左打
********************************************************************************************************************/
/* 十字识别采用“十字环识别模块_v1”的连续白路扫描、边界修补及中线流程。
 * 出环继续由当前控制器确认 C 再现；不接入包内柔侧出口证据和 150 帧兜底。
 * 模块来源、逐帧一致性验证见 documents/cross-module-integration.md。 */
#ifndef _car_image_h_
#define _car_image_h_

#include "zf_common_headfile.h"
#include "car_config.h"

//=================================================== 一、只改这一段 ===================================================

#define CAR_IMG_MODE_SINGLE         (0)                         // 单区域跟踪：沿目标颜色的路面中心行驶
#define CAR_IMG_MODE_DOUBLE         (1)                         // 双线：赛道左右各一条黑边线，走两条线中间

#define CAR_IMG_MODE                (CAR_IMG_MODE_SINGLE)       // 你的赛道是哪种，就选哪个

#define CAR_IMG_LINE_DARK           (0)                         // 0 = 亮色路面（当前）；1 = 暗色线
// 像素分类：TH < 灰度 <= CAR_IMG_WHITE_MAX(220) 为亮部；灰度 <= TH 或 > WHITE_MAX 为暗部。
#define CAR_IMG_WHITE_MAX           (200)                       // 白路灰度上限，排除过亮区域；不改变大津法统计
#define CAR_IMG_PIXEL_WHITE(gray, th)     (((uint16)(gray) > (uint16)(th)) && ((uint16)(gray) <= CAR_IMG_WHITE_MAX))
#define CAR_IMG_PIXEL_IS_LINE(gray, th)   ((CAR_IMG_LINE_DARK) ? !CAR_IMG_PIXEL_WHITE((gray), (th)) : CAR_IMG_PIXEL_WHITE((gray), (th)))

#define CAR_IMG_SCAN_STEP           (2)                         // 每隔几行扫一行：2 = 120 行里扫 60 行
                                                                // 够用而且快一倍；想更细就改 1

#define CAR_IMG_SEG_MIN_LEN         (4)                         // 暗线最小宽度
#define CAR_IMG_ROAD_MIN_LEN        (12)                        // 白路最小宽度，过滤窄反光
#define CAR_IMG_ROAD_GAP_MAX        (0)                         // 白路必须连续，遇到暗像素即分段，不跨暗缝拼接

/* 单线白路从近端最宽白段向远端逐像素行连通；弯道也不能跨黑跳到隔壁路。
 * 检查全部 120 行（含扫描跳过的偶数行），8 邻接允许斜向白线连续。
 * 0 仅供回退对比，恢复原来只按中心距离连接候选的行为。 */
#ifndef CAR_IMG_ROAD_CONNECTED
#define CAR_IMG_ROAD_CONNECTED      (1)
#endif

/* 连通性是道路身份的硬门：后续选支、出入环目标、边界修补均不得把黑区当路。
 * 开启时必须严格横向连续，否则起点合并暗缝会伪造连通证据。 */
#if CAR_IMG_ROAD_CONNECTED && (CAR_IMG_ROAD_GAP_MAX != 0)
#error Connected white roads require CAR_IMG_ROAD_GAP_MAX == 0
#endif

#define CAR_IMG_SEG_FULL_LEN        (CAR_IMG_W)                // 允许宽白路；只有整行无边界时丢弃

#define CAR_IMG_JUMP_MAX            (40)                        // 单线模式：本行线中心离"上一行中心"最远允许多少像素
                                                                // 超过就认为找错了，判丢线

#ifndef CAR_IMG_EDGE_JUMP
#define CAR_IMG_EDGE_JUMP           (6)                        // 相邻两行路宽最多差多少像素。
                                                            // 超过就说明这一行把旁边的支路/挂着的圈并进来了
#endif
#ifndef CAR_IMG_CENTER_SLEW
#define CAR_IMG_CENTER_SLEW         (4)                         // 相邻两行中线最多挪几个像素。
                                                            // 真弯道每行只挪 1~2；被旁边的东西拽走会一下跳 5~15，
                                                            // 这个限制保证"中线不会一下子被拽到别的路上"
#endif
#define CAR_IMG_EDGE_SIDE_TOL       (4)                         // 判断"哪一侧跳了"时允许的误差
#define CAR_IMG_EDGE_KEEP           (2)                         // 砍边界时保留一点余量，别贴死在直道上
#define CAR_IMG_WIDTH_MIN           (20)                        // 双线模式：两条边线的最小距离（像素）
#define CAR_IMG_WIDTH_MAX           (170)                       // 双线模式：两条边线的最大距离（像素）

#define CAR_IMG_TH_MIN              (30)                        // 大津法阈值的下限（防止极端光照算出离谱的值）
/* 大津法在"灯光把地面照到和白路差不多亮"时会崩掉：实测环岛灯下 TH 掉到 30，整幅画面几乎全白，
 * 左右两条路糊成一块，屏幕上根本看不到左侧支路。下面几个是阈值的合理性闸门：
 * 白像素占比超过上限 = 这一刀切错了，往上抬阈值；低于下限 = 切空了，保持上一帧的值。 */
#ifndef CAR_IMG_WHITE_RATIO_MAX
/* 【2026-11-27 55 -> 78】55% 这条线在这条赛道上必然误判：
 * 环岛/岔口/十字处路面本来就占画面 59~64%（实测 大津 35~41、白占比 59~64%），
 * 闸门一抬 12 级，TH 从 35~41 被推到 47~55，正好压在路面灰度中位数（p50 = 49~57）上，
 * 近处路面被切成 13~28 px 碎段 -> 近/中带凑不够 3 行 REAL -> 退化取远处的行 -> 满舵乱跳。
 * 实测（44 帧离线回归，tools/vision_xcheck.py）：
 *   闸门 55 -> 圆环前 -617/-244/-585/-223（有效行 12/38/14/27，帧间摆动 700+）
 *   闸门 78 -> 圆环前 -246/-262/-246/-243（有效行 53~55，帧间摆动 <20）
 *             较远分岔口 -254/-252/-250/-249（原 -744/-74/-755/-606）
 *             圆环前一段 +4/+5/+4/+8（原 -106/-648/-31/-265）
 * 真正的"切错"（灯光把地面照得和白路一样亮）白占比是 85% 以上，78% 还留了余量。 */
#define CAR_IMG_WHITE_RATIO_MAX     (78)                        // 白像素占比上限（%），超过视为阈值失效
#endif
#ifndef CAR_IMG_WHITE_RATIO_MIN
#define CAR_IMG_WHITE_RATIO_MIN     (1)                         // 白像素占比下限（%），低于视为切空
#endif
#ifndef CAR_IMG_TH_HUNT_STEP
#define CAR_IMG_TH_HUNT_STEP        (12)                        // 阈值失效时每帧往上抬多少
#endif
#ifndef CAR_IMG_TH_HUNT_MAX
#define CAR_IMG_TH_HUNT_MAX         (16)                        // 一帧最多抬几次（16×12 = 最多抬 192 级）
#endif
#define CAR_IMG_TH_MAX              (190)                       // 大津法阈值的上限：要能抬到灯照地面(实测 165~180)之上

#define CAR_IMG_TH_LOWPASS_SHIFT    (2)                         // 阈值低通：新阈值 = (旧阈值*(2^N-1) + 新阈值) / 2^N
                                                                // 2 -> 新的只占 1/4。阈值一帧一跳边线就会抖

#define CAR_IMG_WEIGHT_NEAR         (2)                         // 近端偏差权重（车现在在哪儿）
#define CAR_IMG_WEIGHT_MID          (3)                         // 中端偏差权重
#define CAR_IMG_WEIGHT_FAR          (5)                         // 远端偏差权重（前面往哪儿拐，提前预判）
                                                                // 直道上左右画龙：把 NEAR 加大、FAR 减小

#define CAR_IMG_VALID_MIN_ROWS      (5)                         // 一帧里至少几行找到线才算有效，少于此数判丢线

#define CAR_IMG_ERR_NORM_STRAIGHT   (120)                       // 归一化偏差 |e| < 120 算"在中间"
#define CAR_IMG_ERR_NORM_BIG        (500)                       // 归一化偏差 |e| > 500 算"大弯"

/* 偏差的失效保护（十字口/出画/大面积反光时，别拿"瞎猜出来的中心"去猛打方向）
 * 1) 采样行本身没测到线（row_flag = LOST）时，它的 center 是从下面一行继承来的 —— 这种行
 *    参与加权等于凭空造一个方向，默认不算它（权重按 0 处理，剩下的按原比例归一）。
 * 2) 车头这片（最后 CAR_IMG_ERR_NEAR_ZONE 行）真测到线的行少于 CAR_IMG_ERR_MIN_NEAR 时，
 *    说明近处根本看不清（十字口压着白、出画、反光）—— 这一帧的方向直接给 0（直行），
 *    比按继承值猛打一把方向安全。
 *    实拍帧实测：出十字那组里有 2/15、6/15 行的帧，旧逻辑照样输出 err_norm = -191。 */
/* 阈值偏置：在"大津 + 闸门"算出来的阈值上直接加减几级。
 * 为什么需要：这段场地的路面本身很暗（近处中位 67、p90 70），而算出来的阈值在 60~67 ——
 * 只差 3~7 级。阈值一高，灰度 64~70 的路面就被切成碎块，近处边界全是碎片，中线跟着乱跳
 * （实拍帧实测：同一段 4 帧 err_norm 在 +31 / +10 / 0 / -106 之间跳）。
 * 往下调 4~6 级后，12 帧里有效行从 46 涨到 52、err 不再翻符号（详见 视觉_出十字诊断.md）。
 * 0 = 不动（默认）。正数 = 更"严"，负数 = 更"宽"。 */
#ifndef CAR_IMG_TH_BIAS
#define CAR_IMG_TH_BIAS             (0)
#endif
#ifndef CAR_IMG_ERR_SKIP_LOST
#define CAR_IMG_ERR_SKIP_LOST       (0)                         // 1 = 采样行没测到线时不给它权重。
                                                                // 【默认 0】实测会翻转 28/32 帧的 err（含调过的
                                                                // 「出圆环前一段」+202 → -148），上车对比后再开
#endif
#ifndef CAR_IMG_ERR_NEAR_GUARD
#define CAR_IMG_ERR_NEAR_GUARD      (0)                         // 1 = 车头 15 行里真测到线的行 < 8 时，这一帧方向给 0。
                                                                // 【默认 0】同一批帧里「圆环前」f0/f2 本来是 -617/-585
                                                                // （进环要左打），开了会变 0，所以也得上车对比
#endif
#ifndef CAR_IMG_ERR_NEAR_ZONE
#define CAR_IMG_ERR_NEAR_ZONE       (15)                        // 近端看最后这么多扫描行（60 行里 y=90~119）
#endif
#ifndef CAR_IMG_ERR_MIN_NEAR
#define CAR_IMG_ERR_MIN_NEAR        (8)                         // 这 15 行里至少要有这么多行真测到线
#endif

//=================================================== 边界轨迹与"走柔和那一路"（纯视觉，无 IMU） ===================================================
/* 思路：把每一条"路面/背景"边界都当成一条可以跟踪的曲线，逐行把同一个候选段串成一条轨迹，
 * 再用轨迹的曲率（相邻扫描行中线偏移量的平均值）挑最柔和的那条走。环岛出口那种岔口，
 * 继续绕环的分支每行都在横向移动、曲率大；出口支路几乎是直的、曲率小，于是会被选中。
 * 这些红色边界同时画在屏上（见 cpu0_main.c 的 cam_draw_overlay），跟眼睛看到的完全一致。
 * 全部逻辑只改"每行挑哪一段"，不动启停、速度、故障停车。 */
#define CAR_FORK_ENABLE             (1)                         // 1 = 开启轨迹选支；0 = 只做"就近跟随"（回退开关）
#define CAR_FORK_CAND_MAX           (3)                         // 每行最多保存几个合格候选段（也是屏上红点来源）
#define CAR_FORK_TRACK_MAX          (4)                         // 一帧内最多同时跟踪几条边界轨迹
#define CAR_FORK_TRACK_JUMP         (40)                        // 同一条轨迹相邻扫描行中心允许的跳变（像素）
#define CAR_FORK_TRACK_MIN_ROWS     (8)                         // 一条轨迹至少覆盖多少扫描行才算可信
#define CAR_FORK_TRACK_MIN_BOTTOM   (10)                        // 轨迹必须从底部这么多行以内开始，才算"车所在的路"
#define CAR_FORK_TRACK_BRANCH_ROWS  (5)                         // 比"车所在的路"晚这么多行出现的轨迹，才当岔口支路
#define CAR_FORK_MIN_SEP            (25)                        // 同一行两个候选中心的最小间距，用于判"分叉"
#define CAR_FORK_MIN_ROWS           (3)                         // 一帧内至少几行分叉，才算本帧遇到岔口
#if CAR_FORK_ENABLE && (CAR_IMG_MODE != CAR_IMG_MODE_SINGLE)
#error Fork tracking requires the single-line bright-road mode
#endif

//=================================================== 环岛：岛检测 + 口部保持车道宽 ===================================================
/* 为什么要它：环岛的"并流口"在图像里就是"左侧多出一片白路、和直道连成一块"。
 * 单帧里"近侧并流口"和"真正该拐进去的那个岔口"长得几乎一模一样
 * （实测：圆环前 近带 76、较远分岔口 近带 74，行宽都 135~155，左边界都贴 0），
 * 只有"画面里有没有一个闭合的环"能把它们分开：
 *   岛格数（4x4 降采样，和图像边界连通的暗格不算岛）
 *     圆环前（环岛在眼前）        67 / 78 / 72 / 75
 *     十字环（正）                54 / 52 / 51 / 51
 *     十字环（车头偏左）           64 / 63
 *     圆环前一段（直道）           10 / 13 / 13 / 12
 *     较远分岔口（真该拐的口）      0 / 0 / 0 / 0      <- 三组 12 帧全是 0
 *     出圆环前一段（出环后）        0 / 0 / 0 / 0
 *     出十字 snap_01/snap_03      0 / 0 / 0 / 0
 * 所以：岛在画面里 = 环就在眼前，这时"左边并进来的那一片"是环道不是车道，
 * 按锚定的一侧（本赛道环岛恒在左侧，锚右边界）+ 透视行宽把中线拉回车道中间，
 * 车就直着走过去，不会在近侧那个口提前拐进环。 */
#ifndef CAR_ISLAND_DETECT
#define CAR_ISLAND_DETECT           (1)     /* 1 = 每帧做岛检测（47x30 格，约 0.2 ms，诊断 + 下面那条都要用） */
#endif
#define CAR_ISLAND_CELL             (4)     /* 降采样格子边长（像素） */
#define CAR_ISLAND_GW               (CAR_IMG_W / CAR_ISLAND_CELL)   /* 47 */
#define CAR_ISLAND_GH               (CAR_IMG_H / CAR_ISLAND_CELL)   /* 30 */
#define CAR_ISLAND_DARK_MIN         (12)    /* 一格 16 个像素里 >=12 个暗就算暗格 */
#define CAR_ISLAND_SWEEPS           (8)     /* 可达标记最多扫几轮 */
#ifndef CAR_ISLAND_MIN
#define CAR_ISLAND_MIN              (40)    /* 岛格数 >= 此值 = 画面里有一个闭合的环 */
#endif
/* 【2026-11-27 晚 回溯】实车反馈"S 弯原本能走，现在走不了" + "入环更早了"。
 * 三个改几何行为的开关（下面这个、CAR_RING_AIM_ENABLE、cpu0_main.c 的 CAM_SKIP_LATE_MS）先全部关掉，
 * 回到"原始算法 + 只修阈值"的基线，再一个一个开回来试（开一个上一次车）。 */
#ifndef CAR_IMG_MOUTH_HOLD
#define CAR_IMG_MOUTH_HOLD          (1)     /* 1 = 岛在画面里时保持车道宽；0 = 关掉（回到 2026-11-27 之前的纯跟随） */
#endif
#define CAR_IMG_MOUTH_MAX_W         (125)   /* 近端允许的最大行宽（实测直道近端 118~121） */
#define CAR_IMG_MOUTH_SLOPE         (2)     /* 透视：每往远一个扫描行，允许的宽度少 2 px */
#define CAR_IMG_MOUTH_MIN_W         (120)   /* 行宽 >= 此值才认为可能"被并流撑开" */
#define CAR_IMG_MOUTH_MIN_HALF      (40)    /* 允许宽度的下限 */
#define CAR_IMG_MOUTH_EDGE          (185)   /* 锚定侧边界必须小于此值，否则那一侧也出画了，不能当锚 */
#define CAR_IMG_MOUTH_ANCHOR        (1)     /* +1 = 以右边界为锚（环岛在左）；-1 = 以左边界为锚 */
/* 反过来的一面：**该拐进去的那个岔口**（口2）。
 * 那一片是"环道 + 直道在车头前连成一大片"（行宽 135~174、左边界贴 0），
 * 单看中线只会偏左 10 像素 —— 实测只给出 -100，车根本拐不进去。
 * 但靠车头那几行（扫描行 >= 26，约 1 m 以内）能看见一条**独立的左支路**（宽 46~86 px、和右边那段隔开 25+ px），
 * 那条就是环道的入口。把转向目标直接定到它的中心（实测 aim = 40~42 → err -553~-574），车才会朝左猛打。
 * 判据里的"岛 < CAR_ISLAND_MIN"正好把两种情况分开：
 *   口1（环整个在画面里，该直行过去） 岛 67~78 → 不 aim，按上面的"保持车道宽"走；
 *   口2（暗三角通到画面顶、没有闭合环） 岛 0       → aim 左支路。 */
#ifndef CAR_RING_AIM_ENABLE
#define CAR_RING_AIM_ENABLE         (1)     /* 1 = 进环岔口直接瞄准左支路中心；0 = 关掉（回到只用近/中带平均） */
#endif
/* 【2026-11-27 晚 再改的第一刀：只量不动】
 * 把 aim 拆成"算"和"用"：TELEMETRY=1 时照常算、照常打印 aim:xxx，但**不进转向**。
 * 上车跑一圈，看 aim 在哪些位置变成非 0 —— 如果 S 弯/口1 路上也出现 aim，说明判据本身在误触发，
 * 拿到那些位置的画面再回来改，比现在盲猜强。ENABLE=1 时才是真的打方向。 */
#ifndef CAR_RING_AIM_TELEMETRY
#define CAR_RING_AIM_TELEMETRY      (1)
#endif
/* 【2026-11-27 晚（九）按实车反馈重写：等"第二道左边界"看不见了就拐】
 *
 * 波波的原话："到这个位置（recordings/实拍视觉参考/圆环-第二个弯（岔口上））向左转就可以了 ——
 *              等到看不见第二个左道边界的时候拐进去。"
 *
 * 图像里"第二道左边界"= 主路的左边界（左边那条环道和右边主路之间那条竖线）。
 * 岔口上那 4 帧实测：
 *   row28 y=57  左(5..28)w=24    主路左边=98     ← 第二道左边界看得见（8~9 行）
 *   ...
 *   row36 y=73  左(0..85)w=86    主路左边=91
 *   row37 y=75  单段(0..169)                    ← 两道并成一段，第二道左边界**看不见了** → 拐
 *
 * 56 帧实测：只有 `岔口上` 那 4 帧能看到它（8~9 行）；十字环（车头偏左）只在 row20~21 露了 2 行
 * （离车 1 m 外），被 ROW_MIN=26 挡掉；口1(圆环前)、岔口前、出环、直道全 0。
 * 这条判据完全不依赖"岛"（岛在实车口1 附近根本测不到，是上一版的病根）。 */
#ifndef CAR_RING_AIM_ROW_MIN
#define CAR_RING_AIM_ROW_MIN        (26)    /* 从这一扫描行（y≈53）往车头方向找"第二道左边界" */
#endif
#ifndef CAR_RING_AIM_LANE_X
#define CAR_RING_AIM_LANE_X         (10)    /* 左支路起点 <= 10（贴着画面左边缘，实测 0~5） */
#endif
#ifndef CAR_RING_AIM_MAIN_X
#define CAR_RING_AIM_MAIN_X         (80)    /* 主路起点 >= 80（= 第二道左边界还看得见，实测 88~98） */
#endif
#ifndef CAR_RING_AIM_MIN_W
#define CAR_RING_AIM_MIN_W          (18)    /* 左支路最小宽度（px） */
#endif
#define CAR_RING_AIM_MIN_GAP        (25)    /* 【本版不用】旧的"两段中心距"判据，留作记录 */
#define CAR_RING_AIM_MAX_W          (40)    /* 【本版不用】旧判据"最宽行下限"，留作记录 */
/* 【2026-11-27 晚：实车反馈"入圆环太早、低速时左转走不到赛道"】
 * 原来只要左支路出现在扫描行 26（y≈53，约 1 m 外）就开始瞄，车提前一把左打死。
 * 现在再加一条"近端门槛"：这条左支路必须**一直延伸到扫描行 34（y≈69，约 0.5 m 以内）**才算口到了 ——
 * 实测 `圆环-第二个弯（岔口上）` 那 4 帧：左支路 28~36 行、最靠车的一行是 36 → 过关；
 * `（岔口前）` 那组只在 23~25 行 → 挡掉（那还差 1.5 m，不该拐）。
 * 太早 → 把 NEAR_ROW 调大（34→37）；拐不进去 → 调小（34→32）。 */
#ifndef CAR_RING_AIM_MIN_ROWS
#define CAR_RING_AIM_MIN_ROWS       (2)     /* 至少这么多行同时看得见"第二道左边界"，才算真的看见了岔口 */
#endif

/* 【2026-11-27 晚（七）：口1/口2 时好时坏 → 判据换成几何形状】
 * 实测 56 帧：圆环-第二个弯（岔口上）那一瞬间，车头前几行的形状是这样的
 *   row34 y=69  左(0..77)  右(93..174)      ← 左边一条整车道，右边主路被一段黑隔开
 *   row35 y=71  左(0..81)  右(92..175)
 *   row36 y=73  左(0..85)  右(91..174)
 *   row37 y=75  单段(0..169)                ← 再近一点两段就并起来了
 * 而口1（圆环前）、十字环、直道、S 弯：这几行要么是单段（整条路一个白块），要么左段起点在 x>6。
 * 所以判据改成：**左段起点贴着画面左边缘 + 左段够宽 + 右段起点够远（中间隔着黑）**，
 * 不再依赖"岛"这一个会抖的量（岛只做辅助：见过岛 = 在口1 附近，静默期内一律不 aim）。 */
/* 【2026-11-27 晚（十四）】入弯否决条件（波波要求）：
 * "不能遇到被赛道（白色）圈起来的黑色（背景）" —— 也就是 `island`（被白路围住的暗格数）不能超标。
 * 画面里出现这种闭合暗块 = 环是完整闭环（口1 的视角），不是该拐进去的那个岔口 → 一律不 aim。
 * 实测 `圆环-第二个弯（岔口上）`：island = 0（所以它照旧能触发）；
 *      `圆环前`（口1）67~78、`十字环` 51~64 —— 都超标。
 * 依赖 CAR_ISLAND_DETECT=1（岛检测本身），关掉岛检测时这条自动失效。 */
#ifndef CAR_RING_AIM_BLACK_VETO
#define CAR_RING_AIM_BLACK_VETO    (1)
#endif
/* 见过岛（= 环整个在画面里 = 口1 附近）之后的静默帧数：这段时间内一律不 aim。
 * 15 帧 ≈ 0.4 s@36 fps，1 m/s 下约 0.4 m —— 刚好把"擦着口1 过去"那段盖住。
 * 口1 就在前面还是太早进 → 调大（20/25）；口2 反而不拐了 → 调小（8/10）。 */
#ifndef CAR_RING_AIM_ISLAND_QUIET
#define CAR_RING_AIM_ISLAND_QUIET  (0)     /* 0 = 关闭。岛在实车口1 附近测不到，本版不用它 */
#endif
/* ABC 三点启动左侧圆环入口处理：A=近端开口，B=岛边凸点，C=远端闭合。
 * 坐标来自原始候选段，单位为原图像素/扫描行；不使用修补后的中线，不依赖 IMU 朝向。
 * 识别后开启入口判定窗口；控制层使用固定环内脉宽，C 再现时改选出口直道并持续沿中线修正。0 = 旧环岛区判据。 */
#ifndef CAR_RING_ABC_ENABLE
#define CAR_RING_ABC_ENABLE          (1)
#endif
#define CAR_RING_ABC_A_MIN_ROW       (26)  /* A 必须在图像中下部 */
#define CAR_RING_ABC_A_MIN_X         (20)  /* A 左侧能看到背景 */
#define CAR_RING_ABC_OPEN_STEP       (18)  /* A 处左边界向左扩展量，像素 */
#define CAR_RING_ABC_EDGE_X          (10)  /* 开口贴左侧画面边缘的容差 */
#define CAR_RING_ABC_B_RISE          (10)  /* B 比 A 至少向右凸出多少像素 */
#define CAR_RING_ABC_B_ROWS          (3)   /* 岛边凸起至少占几个扫描行 */
/* 出口直道请求：保留 -1/0/+1 的原选路含义，2 按近端道路方向选择连续直支路。 */
#define CAR_ROUTE_STRAIGHT           (2)
#define CAR_RING_EXIT_LOOK_ROWS       (12)  /* 选支评分向前观察的扫描行数 */
#define CAR_RING_EXIT_STABLE_FRAMES   (5)   /* 无出口分支/C 且直道稳定后恢复普通选路 */
#define CAR_RING_EXIT_SLOPE_PX        (8)   /* 近/中真实中线均值最大横向差，原图像素 */
/* C 再现：先在可靠白路上连续 3 帧不见 C，再连续 2 帧见 C；不是环内超时。 */
#define CAR_RING_C_CLEAR_FRAMES     (3)
#define CAR_RING_C_CONFIRM_FRAMES   (2)
#define CAR_RING_BC_STEP            (18)  /* C 拐点两侧左边界横移，原图像素 */
#define CAR_RING_BC_SUPPORT         (3)   /* 拐点前后各需连续三个扫描行 */
#define CAR_RING_ABC_RIGHT_STEP      (5)   /* 对侧右边界逐行最大跳变，排除双侧开口 */
/* 旧角度门仅供回退实验：默认关闭，不再要求与上电朝向相反。
 * ABC 三点识别本身始终不读角度；默认入环 aim 也不受角度限制。 */
#ifndef CAR_RING_ENTRY_ANGLE_ENABLE
#define CAR_RING_ENTRY_ANGLE_ENABLE   (0)
#endif
#ifndef CAR_RING_ENTRY_ANGLE_MIN_DEG
#define CAR_RING_ENTRY_ANGLE_MIN_DEG  (160.0f) /* |累计转角| >= 这个值才放行（180 - 20 度容差） */
#endif
#ifndef CAR_RING_ENTRY_ANGLE_FALLBACK
#define CAR_RING_ENTRY_ANGLE_FALLBACK (0)     /* IMU 没标定成功时是否放行：0 = 不放行（宁可直着跑过岔口） */
#endif





//=================================================== 二、下面不用改 ===================================================

#define CAR_IMG_W                   (MT9V03X_W)                             // 图像宽 188
#define CAR_IMG_H                   (MT9V03X_H)                             // 图像高 120
#define CAR_IMG_CENTER              (CAR_IMG_W / 2)                         // 图像中心列 94
#define CAR_IMG_SCAN_ROWS           (CAR_IMG_H / CAR_IMG_SCAN_STEP)         // 要扫的行数 60
#define CAR_IMG_SEG_MAX             (8)                                     // 一行最多认 8 段线，再多就是噪点

// 三段偏差分别取哪一行（0 = 最远，CAR_IMG_SCAN_ROWS-1 = 最近）
#define CAR_IMG_ROW_FAR             (CAR_IMG_SCAN_ROWS *  8 / 100)          // 远端
#define CAR_IMG_ROW_MID             (CAR_IMG_SCAN_ROWS * 45 / 100)          // 中端
#define CAR_IMG_ROW_NEAR            (CAR_IMG_SCAN_ROWS - 8)                 // 近端

// 每一行的可信程度
#define CAR_ROW_FLAG_LOST           (0)                                     // 没找到线，值是"撑"出来的
#define CAR_ROW_FLAG_REAL           (1)                                     // 真找到的
#define CAR_ROW_FLAG_FIX            (2)                                     // 只看到一条边线，另一边是补出来的

//=================================================== 位置状态 ===================================================

typedef enum
{
    CAR_STATE_LOST      = 0,                                            // 整帧没找到线（冲出赛道 / 全黑全白）
    CAR_STATE_CENTER    = 1,                                            // 赛道在正前方，直道
    CAR_STATE_LEFT      = 2,                                            // 赛道中心偏左 -> 车偏右了，要往左打
    CAR_STATE_RIGHT     = 3,                                            // 赛道中心偏右 -> 车偏左了，要往右打
    CAR_STATE_LEFT_BIG  = 4,                                            // 大幅偏左
    CAR_STATE_RIGHT_BIG = 5,                                            // 大幅偏右
}car_image_state_enum;

//=================================================== 环岛区（aim 的启动闸门）===================================================
/* 【2026-11-27 晚（十）】实车反馈：aim 会在别的地方触发。
 * 波波的方案：先把"进环岛"这件事认出来，认出来之后才允许 aim 拐口2。
 *
 * 认的口子就是 `recordings/实拍视觉参考/圆环前一段` 那个场面 —— 路面**突然往左延伸一大块、接近直角**。
 * 在图像里它是一个"左突出"：往车头方向左边界先猛地左移一次，几行之后又移回来：
 *   圆环前一段 f0:  row14 L=28 -> row15 L=0 (跳 -28) ... row23 L=26 -> row24 L=59 (跳 +33)
 *                   中间那 9 行宽 124~129，而上下各 4 行只有 71~73
 * 判据（56 帧实测：只有 `圆环前一段` 4 帧命中，零误检）：
 *   1) 相邻两行左边界跳变 >= STEP(18px)，而且 5~14 行之内反方向跳回来一次；
 *   2) 突出块内最宽 >= 112（实测 129）；
 *   3) 突出块内最大宽度 >= 上下各 4 行平均宽的 1.5 倍（实测 1.73~1.80）；
 *   4) 突出块内右边界 <= 165 —— 没顶到画面右边。十字环那种是 187（顶满），靠这条排除。 */
#ifndef CAR_RING_ZONE_DETECT
#define CAR_RING_ZONE_DETECT        (1)     /* 1 = 检测环岛区（口1 的左突出），检出后 ZONE_FRAMES 帧内允许 aim */
#endif
#ifndef CAR_RING_ZONE_STEP
#define CAR_RING_ZONE_STEP          (18)    /* 左边界跳变阈值（px） */
#endif
#ifndef CAR_RING_ZONE_MIN_H
#define CAR_RING_ZONE_MIN_H         (5)     /* 突出块最少几行（实测 9~12） */
#endif
#ifndef CAR_RING_ZONE_MAX_H
#define CAR_RING_ZONE_MAX_H         (14)    /* 突出块最多几行 */
#endif
#ifndef CAR_RING_ZONE_MIN_W
#define CAR_RING_ZONE_MIN_W         (112)   /* 突出块最宽下限（实测 129） */
#endif
#ifndef CAR_RING_ZONE_RATIO_X10
#define CAR_RING_ZONE_RATIO_X10     (15)    /* 对比度 ×10：突出块宽 >= 上下平均宽 × 1.5（实测 1.73~1.80） */
#endif
#ifndef CAR_RING_ZONE_MAX_R
#define CAR_RING_ZONE_MAX_R         (165)   /* 突出块内右边界上限（实测 154；十字环顶满 187 被挡掉） */
#endif
#ifndef CAR_RING_ZONE_ROW_MIN
#define CAR_RING_ZONE_ROW_MIN       (6)     /* 从这一扫描行开始找 */
#endif
#ifndef CAR_RING_ZONE_FRAMES
#define CAR_RING_ZONE_FRAMES        (200)   /* 认出环岛区之后多少帧内允许 aim（≈5.5 s@36fps，够跑到口2） */
#endif
/* 【附加条件 A】直道要一直往前延伸：远带（row 0~10，画面最上面）必须连续有线，
 * 而且这些行的中线基本不摆（= 一条往远处直直延伸的路）。
 * 实测：圆环前一段 6~11 行、摆幅 12~16.5；圆环前 9 行但摆幅 46（路在拐）→ 被挡掉。 */
#ifndef CAR_RING_ZONE_FAR_ROW
#define CAR_RING_ZONE_FAR_ROW      (10)     /* 远带到第几行 */
#endif
#ifndef CAR_RING_ZONE_FAR_ROWS
#define CAR_RING_ZONE_FAR_ROWS     (6)      /* 远带至少这么多行有线 */
#endif
#ifndef CAR_RING_ZONE_FAR_SPAN
#define CAR_RING_ZONE_FAR_SPAN     (30)     /* 远带中线最大摆幅（px） */
#endif
/* 【附加条件 B】不许是十字：道路不能同时向左右两端垂直延伸。
 * 横臂一铺开，就会有一批"整幅宽"的行（宽 >= 150）。实测：
 *   圆环前一段 0 行；十字环（正）12~31 行、十字前视野 31 行、snap_01 29 行 → 全被挡掉。 */
#ifndef CAR_RING_ZONE_WIDE_W
#define CAR_RING_ZONE_WIDE_W       (150)    /* 一行宽到这个值 = 路面横向铺开 */
#endif
#ifndef CAR_RING_ZONE_WIDE_MAX
#define CAR_RING_ZONE_WIDE_MAX     (1)      /* 这种行最多几行 */
#endif

/* 【2026-11-27 晚（十六）】入弯的第二条触发路径（波波：'有时候触发不了'）：
 * "下边界的一行像素到左/右边界连续全是白色也可以，不能的条件还和之前一样（如两边同时延伸）。"
 * 也就是看**最底下那一行**（离车最近，row 59）：如果是一整条连续白段，而且
 *    - 一直顶到左边界（起点 <= EDGE_TOL）或者一直顶到右边界（终点 >= W-1-EDGE_TOL）；
 *    - 但**不能两边同时顶到**（两边同时延伸 = 十字，不算）；
 *    - 而且这条白段够宽（>= EDGE_W），排除“贴着边的一小条白”。
 * 就认定"口就在脚下"，记录入口位置，不接管转向。
 * 实测底行原始候选段：岔口上 [8..154]w147（到左边）OK；岔口前 [9..139]w131（不够宽）NG；
 *   圆环前 [0..155]w121（不够宽 + 岛否决）NG；十字环 [47..164] 两边都不到 NG。 */
/* 【入弯规则开关（2026-11-27 晚 二十二）】
 * 波波："我进去的情况还不如之前单个的，你把入的这些都改成可以在代码里面选择开启。"
 *   CAR_RING_AIM_RULE_A = 1 → 第二道左边界（原始那条：左支路起点<=LANE_X、主路起点>=MAIN_X、宽>=18、>=2 行）
 *   CAR_RING_AIM_RULE_B = 1 → 最底行连续白到某一边（放宽那条）
 * 只开 A = 回到"单个判据"的老行为（**当前默认**，因为实车反馈并联反而更差）。
 * 两条都开 = 并联（任一满足）；只开 B = 纯靠底行（不推荐，普通宽路也会中）。
 * 注意：B 依赖底行判定，A 依赖逐行候选段；两条都关 = 永远不入弯。 */
#ifndef CAR_RING_AIM_RULE_A
#define CAR_RING_AIM_RULE_A        (1)
#endif
#ifndef CAR_RING_AIM_RULE_B
#define CAR_RING_AIM_RULE_B        (0)
#endif
/* 兼容旧名字：EDGE_ON 就是 RULE_B */
#ifndef CAR_RING_AIM_EDGE_ON
#define CAR_RING_AIM_EDGE_ON       (CAR_RING_AIM_RULE_B)
#endif
/* 【并联口径（2026-11-27 晚 二十）】入弯的两条判据也并联：任一条满足就触发。
 *   0 = 底行判据**独立**触发（默认，波波："入环岛那个也并上去吧"）；
 *   1 = 要求先见到 1 行"第二道左边界"打底（更保守：能挡掉出十字 snap_01 那种普通宽路）。 */
#ifndef CAR_RING_AIM_EDGE_MIN_ROWS
#define CAR_RING_AIM_EDGE_MIN_ROWS (0)
#endif
#ifndef CAR_RING_AIM_EDGE_TOL
#define CAR_RING_AIM_EDGE_TOL      (5)     /* 离画面边界多少 px 以内算"顶到边界"（2026-11-27 晚 10 -> 5；
                                            * 实测底行白段离左边 8~10 px 时，5 会让底行判据不成立，
                                            * 但岔口上靠 A（第二道左边界）照样触发 —— 见 AGENTS 记录） */
#endif
#ifndef CAR_RING_AIM_EDGE_W
#define CAR_RING_AIM_EDGE_W        (145)   /* 底行白段至少这么宽才算数（实测岔口上 147） */
#endif
#ifndef CAR_RING_AIM_EDGE_OTHER
#define CAR_RING_AIM_EDGE_OTHER    (22)    /* 另一边必须离画面边界至少这么远：一远一近才是"单向延伸"
                                            * （十字环'前视野'底行 12..177，两边都贴着边界 → 被这条挡掉） */
#endif
//=================================================== 识别结果 ===================================================

typedef struct
{
    uint8  valid;                                                       // 1 = 这一帧找到线
    uint8  state;                                                       // car_image_state_enum 位置状态
    uint16 threshold;                                                   // 本帧用的二值化阈值
    uint8  valid_rows;                                                  // 找到线的扫描行数
    uint8  lost_rows;                                                   // 丢线的扫描行数

    uint8  left  [CAR_IMG_SCAN_ROWS];                                   // 每行左边线列坐标
    uint8  right [CAR_IMG_SCAN_ROWS];                                   // 每行右边线列坐标
    uint8  center[CAR_IMG_SCAN_ROWS];                                   // 每行中线列坐标
    uint8  width [CAR_IMG_SCAN_ROWS];                                   // 每行赛道宽度（单线模式下是线宽）
    uint8  row_flag[CAR_IMG_SCAN_ROWS];                                 // 每行可信程度 CAR_ROW_FLAG_xxx

    uint8  near_center;                                                 // 近端中线
    uint8  far_center;                                                  // 远端中线

    int16  err_near;                                                    // 近端偏差（像素）
    int16  err_mid;                                                     // 中端偏差（像素）
    int16  err_far;                                                     // 远端偏差（像素）
    int16  err;                                                         // 三段加权后的偏差（像素）
    int16  err_norm;                                                    // 归一化偏差 -1000 ~ +1000
    /* Adapter data used by the existing controller and telemetry. */
    uint8 confidence, contrast, near_rows, mid_rows, far_rows;
    uint8 junction, route_used; /* Legacy fields: this scanner never sets them, so the start gate and fault paths keep working. */
    /* 边界轨迹与选支（只做选线诊断，不参与启停判定）。 */
    uint8 fork;                                                         // 1 = 本帧有两条以上可信边界轨迹
    uint8 fork_rows;                                                    // 本帧分叉的行数
    uint8 fork_state;                                                   // 1 = 控制器请求沿入口侧环道中线
    uint8 fork_track;                                                   // 本帧选中的轨迹编号（调试）
    uint8 fork_score;                                                   // 选中轨迹的曲率：每扫描行平均横向偏移（像素）
    int8  route_dir;                                                    // 本帧选路请求：-1 左 / 0 普通 / +1 右 / 2 出口直道
    /* 每条边界候选：屏上画红点用的原始数据，和"选哪条"完全一致。 */
    uint8 white_pct;                                                    // 本帧判成白路的像素占比（%），阈值是否可信看它
    uint8 cand_cnt[CAR_IMG_SCAN_ROWS];                                  // 本行合格候选段数 0..CAR_FORK_CAND_MAX
    uint8 cand_left [CAR_IMG_SCAN_ROWS][CAR_FORK_CAND_MAX];             // 候选段左边界列
    uint8 cand_right[CAR_IMG_SCAN_ROWS][CAR_FORK_CAND_MAX];             // 候选段右边界列
    int16  bend_norm;
    /* 环岛诊断（2026-11-27）：岛格数 / 本帧是否按"保持车道宽"改过中线 */
    uint8  island;                                                      // 4x4 格子里"被白路围住的暗块"格数，>=CAR_ISLAND_MIN 就是环在眼前
    uint8  mouth_hold;                                                  // 1 = 本帧因为岛在画面前保持了车道宽（没被并流的环道拽走）
    uint8  ring_aim;                                                    // 本帧入口位置列，用于标记入环侧；控制器使用固定环内脉宽
    uint8  ring_road_ready;                                             // 连续近端白路可靠，允许推进 C 再现状态
    uint8  ring_abc;                                                    // 位掩码 A=1/B=2/C=4；7=齐全，补充 BC 可独立输出
    uint8  ring_abc_x[3], ring_abc_row[3];                               // A/B/C 原图列与扫描行，对应 ring_abc 位为 1 时有效
    uint8  ring_zone;                                                   // 环岛区剩余帧数（0 = 还没认出环岛 / 已用完）
    uint8  ring_in;                                                     // 本帧识别到入口（单帧事件），不表示环内锁存
    uint16 ring_entry_count;                                            // 上电以来入口识别次数，供屏幕保留事件
    uint8  ring_exit;                                                   // 旧接口兼容字段，固定为 0
}car_image_info_struct;

//=================================================== 对外函数 ===================================================

void        car_image_init            (void);
void        car_image_process         (car_image_info_struct *info);
void        car_image_process_gray    (const uint8 *image, car_image_info_struct *info);
/* 纯视觉选路：-1 左环道，+1 右环道，0 普通循迹，CAR_ROUTE_STRAIGHT 出口直道；只选连续白路。 */
void car_image_set_route(int16 direction);
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置旧入环角度门的放行标志；仅 CAR_RING_ENTRY_ANGLE_ENABLE=1 时限制入口
// 参数说明     allow  1 = 允许入口识别；0 = 本帧不允许
// 返回参数     无
// 说明         视觉层不直接读 IMU；当前角度门默认关闭，allow=0 也不会阻止入环
//-------------------------------------------------------------------------------------------------------------------
void        car_image_set_ring_entry_gate(uint8 allow);

/* Converts the consumed snapshot for display; never call this on the live DMA buffer. */
void        car_image_binary_preview  (uint8 *image, uint16 threshold);
void        car_image_set_threshold   (uint16 threshold);
uint16      car_image_get_threshold   (void);
const char *car_image_state_name      (uint8 state);

#endif
