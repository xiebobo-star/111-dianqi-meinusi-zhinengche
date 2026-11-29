/* TC264D 白色宽路面循迹 + BDS300 转向 PD + 双编码器速度 PI。
 * 默认纯视觉驱动，上电停车，键3启停、键4停车；配置见 car_config.h。
 * 调试模式：键1/2曝光，键3阈值，键4显示模式。
 * 行驶模式：键3启动/停止，键4停车（中断读取），键1/2仅停车时调曝光。
 * 详见 patrol/ADAPTATION.md。源码保持 GBK。 */
/*********************************************************************************************************************
* TC264 智能车 —— CPU0 主程序与图像预览  cpu0_main.c
*
* 上电：时钟/串口 -> 屏幕/按键/控制器 -> 摄像头 -> 10 ms PIT -> 主循环。
* 每帧：复制 DMA 完整帧 -> 放开下一帧采集 -> 图像识别 -> 黑带停车优先判定 -> 更新控制目标。
* 每秒：统计处理帧数、翻转心跳灯、按需显示图像与遥测；无帧时显示 B2 采集诊断。
* 真正的电机/舵机周期输出在 PIT 中断中进行，主循环负责图像、按键和显示。
* 当前 CAR_IMG_LINE_DARK=0，跟踪白色路面；屏幕默认显示与识别阈值一致的二值图。
********************************************************************************************************************/
#include "zf_common_headfile.h"
#include "car_board.h"
#include "car_finish.h"
#include "isr.h"
#include <string.h>
#include "car_image.h"                                          // 巡线识别模块
#include "car_skeleton.h"                                       // 火烧法骨架（细化）模块
#pragma section all "cpu0_dsram"
// 将本语句与#pragma section all restore语句之间的全局变量都放在CPU0的RAM中

//================================================== 可调参数（只改这一段） ==================================================
#define CAM_USE_IPS200              (CAR_USE_IPS200)                         // 1 = 2 寸 IPS200（240x320）
                                                                // 0 = 1.8 寸 TFT180（128x160）
#define CAM_EXP_DEFAULT             (176)                       // 上电时的曝光时间。176 = 64 + 7*16，正好在按键步进网格上。
                                                                // 2026-11-25 实拍帧量出来：曝光 128 时路面灰度只有 60~73（背景 5~15），
                                                                // 二值化线正压在路面亮度分布里，骨架/中线帧间乱跳，所以抬到 176
/* 曝光细调范围：实测 176 起步比较合适，所以只在 64~256 之间以 16 为步进微调（13 档）。
 * 原来是 20~1500、步进 64 —— 一按就跨一大截，看不出临界点。范围收窄后
 * Flash 里存着的旧值如果落在这个区间外会被判为无效，自动回落到 CAM_EXP_DEFAULT。 */
#define CAM_EXP_STEP                (16)                        // 每按一次曝光改变多少
#define CAM_EXP_MIN                 (64)                        // 曝光下限
#define CAM_EXP_MAX                 (256)                       // 曝光上限
/* 曝光默认值必须落在细调范围里、并且在步进网格上，否则按键从默认值开始加减会更别扭。
 * 放在编译期查，改错一次就编不过，不用等上车才发现。 */
#if (CAM_EXP_DEFAULT < CAM_EXP_MIN) || (CAM_EXP_DEFAULT > CAM_EXP_MAX)
#error "CAM_EXP_DEFAULT 必须落在 CAM_EXP_MIN..CAM_EXP_MAX 之间"
#endif
#if ((CAM_EXP_DEFAULT - CAM_EXP_MIN) % CAM_EXP_STEP) != 0
#error "CAM_EXP_DEFAULT 必须等于 CAM_EXP_MIN + n*CAM_EXP_STEP（按键步进才对得上）"
#endif
#define CAM_TH_STEP                 (10)                        // 按键3 每次加多少阈值
#define CAM_TH_MANUAL_MAX           (240)                       // 手动阈值上限，超过就回到自动
/* 曝光掉电保存：按键1/2 改完松手 500 ms 自动写进 DFlash，下次上电直接加载。
 * 屏上 EXP 行尾 "OK" = 已保存，".." = 刚改完还没写，"ERR" = 写入失败（随下一次改值重试）。
 * 置 0 关闭保存。CAM_SAVE_PAGE 用 DFlash 12 页里的最后一页，本工程没有别的模块用 Flash。 */
#define CAM_SAVE_ENABLE             (1)
#define CAM_SAVE_PAGE               (11)
#define CAM_SAVE_MAGIC              (0xC0DEF00DUL)
#define CAM_SAVE_VERSION            (2)                         // 2 = 抬曝光之后的版本。版本号一变，Flash 里的旧记录
                                                                // （比如你之前按到 128 存下的那份）就被判为无效，
                                                                // 保证换成这版固件后第一次上电真的落在 176；
                                                                // 之后用键1/2 调的值照常保存/加载
#define CAM_SAVE_DELAY_MS           (500)                       // 松手后多久写 Flash，连按不会反复擦写

/* ---------------- 跳帧 / 防延迟堆积（2026-11-27） ----------------
 * 摄像头 40 fps = 25 ms 一帧。主循环一拍里要干：memcpy 22 KB + 识别 + 控制 + 刷屏(SPI) + 遥测(串口)。
 * 只要某一拍超过 25 ms，这一帧就在缓冲里白等着（VSYNC 中断发现 finish_flag 还没清就跳过采集），
 * 帧龄一路累积 —— AMAX 涨到 150 ms 时，车拿的是"150 ms 以前看到的路"。
 * 三件事把积压掐掉：
 *   1) 过期帧直接丢：躺太久的帧不算、不控制、不刷屏，回循环顶部等新帧；
 *   2) 已经有新帧在等 → 这一拍不刷屏、不发遥测，把时间还给识别；
 *   3) 需要时按 N 帧取 1，给 CPU 留余量。
 * 两个门槛同时满足才丢（绝对 + 相对），这样"摄像头本来就慢"（长曝光/10 fps）时不会把帧全丢光。
 * 统计在遥测 VISION 行尾 skip:丢弃帧数/让位次数。 */
#ifndef CAM_SKIP_LATE_MS
#define CAM_SKIP_LATE_MS            (0)                         // 帧龄超过它算"过期"（40 fps 下 ≈3 帧）；0 = 不丢帧【11-27 晚回溯暂时关掉】
#endif
#ifndef CAM_SKIP_INTERVAL_MUL
#define CAM_SKIP_INTERVAL_MUL       (3)                         // 还要超过"最近平均帧间隔"这么多倍；摄像头本身慢就不丢
#endif
#ifndef CAM_DECIMATE_N
#define CAM_DECIMATE_N              (1)                         // 每 N 帧处理 1 帧。识别一帧 >25 ms 时改 2（帧龄立刻降一半压力）
#endif
#ifndef CAM_DISPLAY_YIELD
#define CAM_DISPLAY_YIELD           (1)                         // 1 = 已经又有新帧在等时，这一拍不刷屏/不遥测
#endif

#define CAM_KEY1_PIN                (P20_6)                     // 按键1：曝光 +（只在停车时有效）
#define CAM_KEY2_PIN                (P20_7)                     // 按键2：曝光 -（只在停车时有效）
#define CAM_KEY3_PIN                (P11_2)                     // 按键3：启动 / 停车（CAR_DRIVE_ENABLE=0 时才是手动阈值 +10）
#define CAM_KEY4_PIN                (P11_3)                     // 按键4：急停（10ms 中断里也直接读这颗键；长按 = 进入/退出串口灰度图模式，CAR_DRIVE_ENABLE=0 时短按还能切灰度/二值）
#define CAM_KEY_DEBOUNCE_CNT        (3)                         // 连续几次读到同一新状态才算数（按主循环次数消抖，不是固定毫秒数）
#define CAM_STOP_LONG_MS            (600)                       // 旧：长按停止键只把预览切灰度（已并入下面的 IMG 模式，宏名留着不动）
/* ---------------- 串口灰度图传输（长按停车键进入，调试用） ----------------
 * 与 AURIX 工作区那份 patrol_no_encoder 完全同一套操作和帧格式：
 * 长按键4 CAM_UART_IMG_LONG_MS（默认 800 ms）= 进入/退出“串口灰度图”模式（电锁存，松手不退出）：
 *   进入时先 car_board_stop() 停车，并禁止键3 启动（模式内不允许跑车，避免串口阻塞主循环）；
 *   之后每处理完一帧，就把 188x120 灰度快照从调试串口（P14_0 TX）整帧发出去，
 *   屏幕预览同时强制成灰度原图，EXP 行尾显示 IMG。再长按一次退出，波特率恢复 115200。
 * 帧格式（多字节小端；像素行优先、从上到下、每像素 1 字节灰度）：
 *   A5 5A | ver | w | h | seq_lo seq_hi | len_lo len_hi | th | payload[len] | sum_lo sum_hi
 *   len = w*h；sum = hdr[2..9] 与 payload 全部字节的 16 位累加；th = 本帧大津阈值
 * 电脑端接收/显示/拍照/分析脚本：tools/serial_gray_viewer.py（同目录 .bat 双击即可）。
 * 波特率参考：115200 一帧约 2.0 s；460800 约 0.49 s；921600 约 0.25 s。不识别就退一档。
 * 注意：发一帧是阻塞的（460800 约 0.49 s），模式内主循环就跟着这个节奏走（约 2 帧/秒）；
 *       这是波特率的硬上限，不是卡死；退出后立刻恢复原帧率。
 * 不想要这个功能：把 CAM_UART_IMG_LONG_MS 改成 600000（等于长按关掉），或 CAM_UART_IMG_ENABLE 置 0。 */
#define CAM_UART_IMG_ENABLE         (1)
#define CAM_UART_IMG_PIN            (CAM_KEY4_PIN)               // 长按哪颗键（默认键4 = 停车键，最安全）
#define CAM_UART_IMG_LONG_MS        (800)                        // 按住多久算长按
#define CAM_UART_IMG_BAUD           (460800)                     // 模式内调试串口波特率（115200 = 不加速）
#define CAM_UART_IMG_EVERY_N        (1)                          // 每 N 帧发一帧
#define CAM_UART_IMG_HDR0           (0xA5)
#define CAM_UART_IMG_HDR1           (0x5A)
#define CAM_UART_IMG_VER            (1)
#define CAM_LED1_PIN                (P20_9)                     // 核心板 LED1：1 秒翻转一次，表示程序活着

//============================================ 屏幕宏（IPS200 / TFT180 一套代码） ============================================
#if (CAM_USE_IPS200)
    #define CAM_IMG_DIS_W           (MT9V03X_W)                 // 240 宽的屏放得下原图，不缩放
    #define CAM_IMG_DIS_H           (MT9V03X_H)
    #define CAM_TXT_Y0              (124)                       // 文字第一行的 y
    #define CAM_TXT_STEP            (18)                        // 文字行间距
    #define CAM_SCR_W               (240)                       // 屏幕宽（像素）
    #define CAM_SCR_H               (320)                       // 屏幕高（像素）
    #if CAR_SCREEN_ROT180
        #define CAM_SCREEN_DIR()        ips200_set_dir(IPS200_PORTAIT_180)
    #else
        #define CAM_SCREEN_DIR()        ips200_set_dir(IPS200_PORTAIT)
    #endif
    #define CAM_SCREEN_INIT()           ips200_init(IPS200_TYPE_SPI)
    #define CAM_SCREEN_CLEAR()          ips200_clear()
    #define CAM_SCREEN_FONT()           ips200_set_font(IPS200_8X16_FONT)
    #define CAM_SCREEN_FONT_SMALL()     ips200_set_font(IPS200_8X16_FONT)     // IPS200 没有 6x8，小字行仍用 8x16
    #define CAM_SCREEN_COLOR(p, b)      ips200_set_color((p), (b))
    #define CAM_SCREEN_STRING(x, y, s)  ips200_show_string((x), (y), (s))
    #define CAM_SCREEN_IMAGE(p, th)     ips200_show_gray_image(0, 0, (p), MT9V03X_W, MT9V03X_H, CAM_IMG_DIS_W, CAM_IMG_DIS_H, (th))
    #define CAM_SCREEN_POINT(x, y, c)   ips200_draw_point((x), (y), (c))
    #define CAM_SMALL_CHAR_W            (8)                     // IPS200 没有 6x8 字库，小字行也是 8 宽
#else
    #define CAM_IMG_DIS_W           (126)                       // 128 宽的屏放不下 188，等比缩小
    #define CAM_IMG_DIS_H           (80)
    #define CAM_TXT_Y0              (84)
    #define CAM_TXT_STEP            (16)
    #define CAM_SCR_W               (128)                       // 屏幕宽：8x16 字体一行最多 16 个字符
    #define CAM_SCR_H               (160)                       // 屏幕高
    #if CAR_SCREEN_ROT180
        #define CAM_SCREEN_DIR()        tft180_set_dir(TFT180_PORTAIT_180)
    #else
        #define CAM_SCREEN_DIR()        tft180_set_dir(TFT180_PORTAIT)
    #endif
    #define CAM_SCREEN_INIT()           tft180_init()
    #define CAM_SCREEN_CLEAR()          tft180_clear()
    #define CAM_SCREEN_FONT()           tft180_set_font(TFT180_8X16_FONT)
    #define CAM_SCREEN_FONT_SMALL()     tft180_set_font(TFT180_6X8_FONT)      // 最下面那行按键/急停诊断用 6x8
    #define CAM_SCREEN_COLOR(p, b)      tft180_set_color((p), (b))
    #define CAM_SCREEN_STRING(x, y, s)  tft180_show_string((x), (y), (s))
    #define CAM_SCREEN_IMAGE(p, th)     tft180_show_gray_image(0, 0, (p), MT9V03X_W, MT9V03X_H, CAM_IMG_DIS_W, CAM_IMG_DIS_H, (th))
    #define CAM_SCREEN_POINT(x, y, c)   tft180_draw_point((x), (y), (c))
    #define CAM_SMALL_CHAR_W            (6)                     // TFT180 的小字行真的用 6x8，一行能放 21 个字符
#endif

// 文字行的纵向步进：TFT180 统一用 6x8（行高 8 像素）；IPS200 没有 6x8 字库，那边仍是 8x16
#if (CAM_USE_IPS200)
    #define CAM_TXT_ADV                 (CAM_TXT_STEP)
#else
    #define CAM_TXT_ADV                 (8)
#endif

// 图像坐标 -> 屏幕坐标（IPS200 是 1:1，TFT180 要等比缩小）
#define CAM_PT_X(x)                 ((uint16)((uint32)(x) * CAM_IMG_DIS_W / MT9V03X_W))
#define CAM_PT_Y(y)                 ((uint16)((uint32)(y) * CAM_IMG_DIS_H / MT9V03X_H))

//====================================================== 全局变量 ======================================================
static uint16 cam_exp         = CAM_EXP_DEFAULT;                // 当前曝光
#if !CAR_DRIVE_ENABLE
static uint16 cam_manual_th   = 0;                              // 0 = 自动阈值（大津法）
#endif
static uint8  cam_show_bin    = 1;                               // 0 = 显示灰度图   1 = 显示二值化图
static uint8  cam_entry_gate  = 1;                               // 旧角度门诊断（1 = 放行）；默认关闭角度限制
static uint8  cam_gray_view   = 0;                               // 1 = 串口灰度图模式中，预览改灰度原图（只动显示）
#if CAR_SKELETON_ENABLE
static uint8  cam_skel_ran    = 0;                               // 1 = 至少拿到过一次骨架结果
static uint8  cam_skel_runs   = 0;                               // 上次看到的 CPU1 完成计数，用来判断有没有新结果
static uint32 cam_skel_req_ms = 0;                               // 投递时刻，ms；用来算 CPU1 烧一帧花了多久
static uint32 cam_skel_busy_ms = 0;                              // busy 从什么时候挂起的，ms；0 = 现在不忙
static uint16 cam_skel_stuck  = 0;                               // busy 超时被强制放开的次数（>0 = CPU1 没在干活）
static uint32 cam_skel_ok_ms  = 0;                               // 最近一次拿到新结果的时刻，ms
static uint32 cam_skel_runs_ms= 0;                               // 最近一次 runs 变化（或兜底）的时刻，ms
static uint8  cam_skel_draw   = 0;                               // 1 = 这一帧可以画骨架（结果新鲜且不在烧）
static uint16 cam_skel_fb     = 0;                               // CPU0 兜底烧过几次（副核正常时应该一直是 0）
#endif
static uint32 cam_stop_hold_ms;                                  // 停止键按下的起始时刻，ms；0 = 当前没按
static uint8  cam_uart_img_mode;                                 // 1 = 串口灰度图模式（长按进入，再长按退出，电锁存）
static uint8  cam_uart_img_latch;                                // 本次按住已经触发过长按，松手后才能再触发
static uint8  cam_key_seen_release;                              // 上电后这个键松开过：键卡住/短路时不自己进模式
#if CAM_UART_IMG_ENABLE
static uint16 cam_uart_img_seq;                                  // 帧号（PC 端据此判断有没有丢帧）
static uint8  cam_uart_img_div;                                  // 帧分频计数（CAM_UART_IMG_EVERY_N）
static uint32 cam_uart_img_frames;                               // 本次模式里已经发出的帧数
#endif
static uint16 cam_fps         = 0;                              // 最近一秒的帧数
static uint8  cam_mean        = 0;                              // 图像灰度均值（判断曝光够不够用）
// 当前统计窗口里已完成识别与控制更新的帧数；不是摄像头 VSYNC 数。
static uint32 cam_frame_cnt   = 0;
// 帧率统计窗口起始时刻，单位 ms。
static uint32 cam_fps_t0      = 0;
static uint8  cam_led_level   = 0;

// CPU0 独享的稳定快照；复制完成后 DMA 可采下一帧，识别和显示始终只读这份快照。
static uint8 cam_frame[MT9V03X_H][MT9V03X_W];
// 最近一次图像预览刷新时间，ms；显示慢刷新不妨碍每帧识别。
static uint32 cam_display_ms;
// 最近一次串口遥测时间，ms；与刷屏周期分开，避免 printf 阻塞拖低预览帧率。
static uint32 cam_telemetry_ms;
/* 曝光保存状态：0 = 已写进 Flash（屏上 OK），1 = 刚改完等待写入（屏上 ..），2 = 写入失败（屏上 ERR）。 */
static uint8  cam_exp_save_state;
// 最后一次改曝光的时刻，ms；松手 CAM_SAVE_DELAY_MS 之后才写一次 Flash。
static uint32 cam_exp_save_ms;
// 最近处理完成时间 / 最近等待页刷新时间，单位 ms。
static uint32 cam_last_processed_ms, cam_wait_ms;
// 是否已处理过首帧 / 是否已经显示过预览；等待页会清除 display_ready 以便立即恢复显示。
static uint8 cam_seen_frame, cam_display_ready;
/* 调试阶段号：1 相机初始化、2 曝光、3 PIT（非纯视觉时也用于等 CPU1）、4 等帧，
 * 5 复制、6 图像识别、7 控制更新、8 显示、9 串口输出、10 主循环。 */
volatile uint8 car_boot_stage;
// 显示/按键使用的控制器快照；真正控制器在 car_board.c，不能通过修改本变量控制车辆。
static car_control cam_control;
/* 停车黑匣子：状态从 RUN 掉到任何非 RUN 时记下是谁、当时帧多旧。
 * 遥测里 stp/why/sage/amax 四个数就能回答"为什么突然停了"。 */
static uint8  cam_stop_why    = 0;                               // 最近一次停车的原因（CAR_STOPPED / CAR_FAULT_*）
static uint16 cam_stop_age    = 0;                               // 停车那一刻的帧龄，ms
static uint16 cam_stop_cnt    = 0;                               // 上电以来停过几次
static uint16 cam_age_max     = 0;                               // 本遥测周期内见到的最大帧龄，ms
/* ---- 跳帧 / 防延迟堆积（2026-11-27）---- */
static uint16 cam_skip_cnt    = 0;                               // 累计丢弃的过期帧（遥测 skip: 前半）
static uint16 cam_yield_cnt   = 0;                               // 累计"为算新帧而跳过刷屏/遥测"的次数（skip: 后半）
static int32  cam_interval_ms = 25;                              // 帧间隔 EMA，ms；用来判断"比平常更旧"
static uint32 cam_last_capture_ms = 0;                           // 上一帧采集时刻，算帧间隔
#if (CAM_DECIMATE_N > 1) && !CAR_FINISH_ENABLE
static uint8  cam_dec_div     = 0;                               // CAM_DECIMATE_N 的分频计数
#endif
static uint8  cam_yield_now   = 0;                               // 本拍是否让位（不刷屏/不发遥测）
static uint8  cam_state_pre   = 0;                               // 上一拍的运行状态，用来抓状态切换
static uint32 cam_finish_age_ms;                              // finish 检查时的帧龄，ms，不是平均帧间隔
static car_finish_state cam_finish;                            // 黑带连续帧确认，成功启动时复位
static car_finish_observation cam_finish_obs;                   // 本帧黑带判据与停车距离
static car_image_info_struct  cam_info;                         // <<< 识别结果全在这里

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     灰度黑带停车优先于普通循迹、入环及出环控制
// 参数说明     frame_ms：本帧 DMA 完成时刻，ms；使用稳定 cam_frame，禁止在二值化后调用
// 返回参数     无
// 逻辑说明     判据不依赖 cam_info.valid；确认后走原停车路径立即输出零，本帧不再更新行驶目标。
//              采用新模块首次色带连续 3 帧确认；不设启动屏蔽或第 100 行距离门，过期帧不累计。
//-------------------------------------------------------------------------------------------------------------------
static void cam_vision_control(uint32 frame_ms)
{
    uint8 stop_now=0;
    car_finish_detect(cam_frame[0],&cam_finish_obs);
    car_board_status(&cam_control);
    cam_finish_age_ms=(uint32)(system_getval_ms()-frame_ms);
    if(cam_control.state==CAR_RUNNING) {
        if(cam_finish_age_ms>CAR_FINISH_FRAME_MS) {
            cam_finish.on_frames=cam_finish.off_frames=0;
            cam_finish.gate=CAR_FINISH_GATE_STALE;
        } else if(car_finish_update(&cam_finish,cam_finish_obs.ready,frame_ms)) {
#if CAR_FINISH_DRY_RUN
            printf("FINISH(dry): path:%u row:%u\r\n",(unsigned)cam_finish_obs.path,(unsigned)cam_finish_obs.y);
            car_finish_reset(&cam_finish,system_getval_ms());
            cam_finish.gate=CAR_FINISH_GATE_DRY;
#else
            stop_now=1;
            car_board_stop_reason(CAR_FAULT_FINISH);
            cam_display_ready=0; /* 停车原因立即安排显示，不被显示让位延后。 */
            printf("BLACK STOP path:%u row:%u\r\n",(unsigned)cam_finish_obs.path,(unsigned)cam_finish_obs.y);
#endif
        }
    } else {
        cam_finish.gate=(cam_control.state==CAR_FAULT_FINISH) ? CAR_FINISH_GATE_STOP : CAR_FINISH_GATE_IDLE;
    }
#if !CAR_FINISH_ENABLE
    cam_finish.gate=CAR_FINISH_GATE_OFF;
#endif
    if(!stop_now) car_board_vision(&cam_info,frame_ms);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     4 个按键初始化（内部上拉，按下读到低电平）
// 参数说明     无
// 返回参数     无
// 使用示例     cam_key_init();
//-------------------------------------------------------------------------------------------------------------------
static void cam_key_init (void)
{
    gpio_init(CAM_KEY1_PIN, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_init(CAM_KEY2_PIN, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_init(CAM_KEY3_PIN, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_init(CAM_KEY4_PIN, GPI, GPIO_HIGH, GPI_PULL_UP);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按键消抖 + 边沿检测
// 参数说明     index        第几个键（0~3）
// 参数说明     raw_pressed  本次原始读数：1 = 按下  0 = 松开
// 返回参数     uint8        1 = 刚被按下这一下   0 = 其他
//-------------------------------------------------------------------------------------------------------------------
static uint8 cam_key_edge (uint8 index, uint8 raw_pressed)
{
    static uint8 stable[4] = {0, 0, 0, 0};
    static uint8 count[4]  = {0, 0, 0, 0};
    uint8 ret = 0;

    if(raw_pressed == stable[index])
    {
        count[index] = 0;                                       // 状态没变，重新计数
    }
    else
    {
        count[index] ++;
        if(count[index] >= CAM_KEY_DEBOUNCE_CNT)                // 连续 N 次都是新状态 -> 认定状态改变
        {
            count[index]  = 0;
            stable[index] = raw_pressed;
            if(raw_pressed)
            {
                ret = 1;                                        // 只在"刚按下"这一下返回 1，按住不会一直触发
            }
        }
    }
    return ret;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     图像灰度均值（隔行隔列抽样，算得快）—— 用来判断曝光够不够
// 参数说明     image：稳定灰度图首地址，必须在二值预览转换前调用
// 返回参数     uint8：每隔 4 行和 4 列取样后的平均灰度，0~255
//-------------------------------------------------------------------------------------------------------------------
static uint8 cam_image_mean (const uint8 *image)
{
    uint32 sum = 0;
    uint32 num = 0;
    uint16 row;
    uint16 col;

    for(row = 0; row < MT9V03X_H; row += 4)
    {
        for(col = 0; col < MT9V03X_W; col += 4)
        {
            sum += image[(uint32)row * MT9V03X_W + col];
            num ++;
        }
    }
    return (uint8)(sum / num);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     往屏上写一行文字（按屏幕宽度自动截断）
// 参数说明     x / y        左上角坐标
// 参数说明     s            字符串
// 返回参数     无；超出行宽的尾部文字会被截掉
// 说明         库函数 show_string 内部有 zf_assert(x < 屏宽)，字符串一超出屏幕就直接断言卡死
//              （TFT180 一行只放得下 16 个字符），所以所有文字都走这个函数，超长部分自动截掉。
//-------------------------------------------------------------------------------------------------------------------
static void cam_screen_text (uint16 x, uint16 y, const char *s)
{
    char   buf[CAM_SCR_W / 8 + 1];
    uint16 max;                                                 // 这一行从 x 开始还能放几个字符
    uint16 i;

    if(x >= CAM_SCR_W || y >= CAM_SCR_H)                        // 起点已经在屏幕外，直接不画
    {
        return;
    }
    max = (uint16)((CAM_SCR_W - x) / 8);
    for(i = 0; i < max && '\0' != s[i]; i ++)
    {
        buf[i] = s[i];
    }
    buf[i] = '\0';
    CAM_SCREEN_STRING(x, y, buf);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     往屏上写一行小字（6x8 或 IPS200 的 8x16），按屏幕宽度自动截断
// 参数说明     x / y        左上角坐标
// 参数说明     s            字符串
// 返回参数     无
// 说明         小字行能用满整行宽度（TFT180 一行 21 个字符），不能用 cam_screen_text（它按 8 像素算，只给 16 个）
//-------------------------------------------------------------------------------------------------------------------
static void cam_screen_text_small (uint16 x, uint16 y, const char *s)
{
    char   buf[CAM_SCR_W / CAM_SMALL_CHAR_W + 1];
    uint16 max;
    uint16 i;

    if(x >= CAM_SCR_W || y >= CAM_SCR_H)
    {
        return;
    }
    max = (uint16)((CAM_SCR_W - x) / CAM_SMALL_CHAR_W);
    for(i = 0; i < max && '\0' != s[i]; i ++)
    {
        buf[i] = s[i];
    }
    buf[i] = '\0';
    CAM_SCREEN_STRING(x, y, buf);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     上电读取 Flash 里保存的曝光值
// 参数说明     无；magic 和版本号都对得上才采用，结果直接写 cam_exp
// 返回参数     无
// 逻辑说明     Flash 里没有值或校验不对时保持 CAM_EXP_DEFAULT，不会因为读失败而变暗。
//-------------------------------------------------------------------------------------------------------------------
static void cam_exp_load (void)
{
#if CAM_SAVE_ENABLE
    uint32 buf[2] = {0, 0};
    uint16 value;

    flash_read_page(0, CAM_SAVE_PAGE, buf, 2);
    if((CAM_SAVE_MAGIC == buf[0]) && (CAM_SAVE_VERSION == (uint16)(buf[1] >> 16)))
    {
        value = (uint16)(buf[1] & 0xFFFFu);
        if((value >= CAM_EXP_MIN) && (value <= CAM_EXP_MAX))
        {
            cam_exp = value;
            cam_exp_save_state = 0;
            printf("exp: flash %d\r\n", (int)cam_exp);
            return;
        }
    }
    printf("exp: default %d (no saved value)\r\n", (int)cam_exp);
#endif
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把当前曝光写进 DFlash，并回读校验
// 参数说明     无
// 返回参数     无；结果写 cam_exp_save_state
// 逻辑说明     整页会被自动擦除再编程，一次几毫秒，所以只在松手 CAM_SAVE_DELAY_MS 之后做一次。
//-------------------------------------------------------------------------------------------------------------------
static void cam_exp_save (void)
{
#if CAM_SAVE_ENABLE
    uint32 buf[2];
    uint32 chk[2] = {0, 0};

    buf[0] = CAM_SAVE_MAGIC;
    buf[1] = ((uint32)CAM_SAVE_VERSION << 16) | (uint32)cam_exp;
    flash_write_page(0, CAM_SAVE_PAGE, buf, 2);
    flash_read_page(0, CAM_SAVE_PAGE, chk, 2);
    if((chk[0] == buf[0]) && (chk[1] == buf[1]))
    {
        cam_exp_save_state = 0;
        printf("exp %d saved\r\n", (int)cam_exp);
    }
    else
    {
        cam_exp_save_state = 2;
        printf("exp %d SAVE FAIL\r\n", (int)cam_exp);
    }
#else
    cam_exp_save_state = 0;
#endif
}

#if CAM_UART_IMG_ENABLE
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     切换调试串口（UART_0）的波特率
// 参数说明     baud        目标波特率
// 返回参数     无
// 说明         printf 走的就是 UART_0，切换后所有 printf 跟着变；退出模式时必须切回 DEBUG_UART_BAUDRATE。
//-------------------------------------------------------------------------------------------------------------------
static void cam_uart_img_baud_set (uint32 baud)
{
    uart_init(UART_0, baud, UART0_TX_P14_0, UART0_RX_P14_1);
#if DEBUG_UART_USE_INTERRUPT
    uart_rx_interrupt(DEBUG_UART_INDEX, 1);                     // 与 debug_init() 保持一致的接收中断状态
#endif
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     整帧发送一张灰度图（阻塞发送，共 12 + w*h 字节）
// 参数说明     image       灰度快照首地址，必须是还没被二值化过的 cam_frame
// 参数说明     w / h       图像宽高，像素
// 参数说明     th          本帧大津阈值，只给 PC 端参考
// 返回参数     无
// 说明         115200 下一帧约 2 s、460800 约 0.5 s；阻塞期间 10 ms PIT 照常运行，电机输出不受影响。
//-------------------------------------------------------------------------------------------------------------------
static void cam_uart_img_send (const uint8 *image, uint16 w, uint16 h, uint8 th)
{
    uint8  hdr[10];
    uint8  chk[2];
    uint16 sum;
    uint32 len;
    uint32 i;

    len = (uint32)w * (uint32)h;
    hdr[0] = CAM_UART_IMG_HDR0;
    hdr[1] = CAM_UART_IMG_HDR1;
    hdr[2] = CAM_UART_IMG_VER;
    hdr[3] = (uint8)w;
    hdr[4] = (uint8)h;
    hdr[5] = (uint8)(cam_uart_img_seq & 0xFF);
    hdr[6] = (uint8)(cam_uart_img_seq >> 8);
    hdr[7] = (uint8)(len & 0xFF);
    hdr[8] = (uint8)(len >> 8);
    hdr[9] = th;

    sum = 0;
    for(i = 2; i < 10; i ++)
    {
        sum += hdr[i];
    }
    for(i = 0; i < len; i ++)
    {
        sum += image[i];
    }
    chk[0] = (uint8)(sum & 0xFF);
    chk[1] = (uint8)(sum >> 8);

    uart_write_buffer(UART_0, hdr, 10);
    uart_write_buffer(UART_0, image, len);
    uart_write_buffer(UART_0, chk, 2);

    cam_uart_img_seq ++;
    cam_uart_img_frames ++;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     进入串口灰度图模式：先停车，再把调试串口提速
// 参数说明     无
// 返回参数     无
// 说明         进去之后键3 的启动会被拒绝（见主循环按键3 分支），避免“一边发图一边跑车”。
//-------------------------------------------------------------------------------------------------------------------
static void cam_uart_img_enter (void)
{
    car_board_stop();                                           // 先把车停稳，再接管串口
    cam_uart_img_mode   = 1;
    cam_uart_img_seq    = 0;
    cam_uart_img_div    = 0;
    cam_uart_img_frames = 0;
    cam_uart_img_baud_set(CAM_UART_IMG_BAUD);
    printf("\r\nIMG MODE ON %ux%u %u baud\r\n", (unsigned)MT9V03X_W, (unsigned)MT9V03X_H, (unsigned)CAM_UART_IMG_BAUD);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     退出串口灰度图模式：停发、恢复 115200
// 参数说明     无
// 返回参数     无
//-------------------------------------------------------------------------------------------------------------------
static void cam_uart_img_exit (void)
{
    cam_uart_img_mode = 0;
    cam_uart_img_baud_set(DEBUG_UART_BAUDRATE);
    printf("\r\nIMG MODE OFF: %u frames\r\n", (unsigned)cam_uart_img_frames);
}

#define CAM_UART_IMG_TOGGLE()       do { if(cam_uart_img_mode) cam_uart_img_exit(); else cam_uart_img_enter(); } while(0)
#else
#define CAM_UART_IMG_TOGGLE()       do { } while(0)
#endif

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     更新启动阶段号，并刷新屏幕上的单行进度
// 参数说明     stage：调试阶段编号；text：要显示的提示字符串
// 返回参数     无
// 逻辑说明     先擦除原文字再显示，字符串仍经过 cam_screen_text 的宽度保护。
//-------------------------------------------------------------------------------------------------------------------
static void cam_boot_note(uint8 stage, const char *text)
{
    car_boot_stage=stage;
    cam_screen_text(0,16,"                ");
    cam_screen_text(0,16,text);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     没有新图像可显示时，显示采图中断和定时器计数
// 参数说明     无；读取 isr.c 中的四个计数器
// 返回参数     无
// 逻辑说明     V 为场同步，D 为 DMA 中断，F 为完整帧，P 为 PIT；显示末五位。
// 逻辑说明     读取计数时短暂关中断，刷屏时已恢复中断；这不是停车超时的计时函数。
//-------------------------------------------------------------------------------------------------------------------
static void cam_wait_screen(void)
{
    char text[24]; /* ENT 行有21个字符，须再留结束符，不能用原17字节缓冲。 */
    uint32 v,d,f,p,irq;
    irq=interrupt_global_disable();
    v=car_vsync_count; d=car_dma_irq_count;
    f=car_dma_frame_count; p=car_pit_count;
    interrupt_global_enable(irq);
    CAM_SCREEN_CLEAR();
    cam_screen_text(0,0,"B2 WAIT FRAME");
    cam_screen_text(0,16,CAR_IMG_LINE_DARK ? "LINE:DARK" : "LINE:WHITE");
    sprintf(text,"V:%05u D:%05u",(unsigned)(v%100000),(unsigned)(d%100000));
    cam_screen_text(0,40,text);
    sprintf(text,"F:%05u P:%05u",(unsigned)(f%100000),(unsigned)(p%100000));
    cam_screen_text(0,56,text);
    cam_screen_text(0,80,"CPU0 LOOP OK");
    cam_screen_text(0,100,"NO FRESH IMAGE");
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    /* 这一页会整屏重画（CAM_SCREEN_CLEAR），所以 IMU 状态也写在这里，
     * 没图像的时候照样能看到失败原因码。 */
    if(car_board_imu_ok())
    {
        cam_screen_text(0,120,"IMU OK");
    }
    else
    {
        sprintf(text,"IMU FAIL r%u",(unsigned)car_board_imu_fail_reason());
        cam_screen_text(0,120,text);
    }
#endif
    cam_display_ready=0;
    sprintf(text, "ENT:%-17u", (unsigned)cam_info.ring_entry_count);
    CAM_SCREEN_FONT_SMALL();
    cam_screen_text_small(0, CAM_SCR_H - 24, text);
    CAM_SCREEN_FONT();

}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把识别结果（每行中线）画到屏上
// 参数说明     info         识别结果
// 返回参数     无
// 说明         红点 = 每一段测到的"路面/背景"边界（所有支路都画，按行给出）；
//              绿点 = 选中那条路的实测中线，黄点 = 补出来的，红中线 = 丢线；蓝色虚线 = 图像正中心。
//              岔口处能看到两条红色边界同时往远处分开，选支逻辑挑的就是"更直（更柔和）"的那条。
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     记录运行状态切换（停车原因黑匣子）
// 参数说明     now：当前时刻，ms
// 返回参数     无
// 逻辑说明     只在"上一拍还在跑、这一拍不跑了"那一下记一次。帧龄用采图完成时刻算，
//              和 car_control_tick 判 CAR_FAULT_IMAGE 的口径一致，
//              所以 sage 大于 CAR_FRAME_TIMEOUT_MS 就说明确实是图像超时停的。
//-------------------------------------------------------------------------------------------------------------------
static void cam_watch_run_state (uint32 now)
{
    uint32 age;

    age = cam_control.seen_frame ? (uint32)(now - cam_control.frame_ms) : 0xFFFFu;
    if(age > 0xFFFFu)
    {
        age = 0xFFFFu;
    }
    if((uint16)age > cam_age_max)
    {
        cam_age_max = (uint16)age;                               // 本周期最大帧龄：超过 150 就是主循环被堵过
    }

    if((CAR_RUNNING == cam_state_pre) && (CAR_RUNNING != cam_control.state))
    {
        if(cam_stop_cnt < 0xFFFF) { cam_stop_cnt ++; }
        cam_stop_why = cam_control.state;
        cam_stop_age = (uint16)age;
    }
    cam_state_pre = cam_control.state;
}

static void cam_draw_overlay (const car_image_info_struct *info)
{
    uint16 n;
    uint16 c;
    uint16 y;
    uint16 color;                                               // 颜色是 16 位 RGB565，别用 uint8

    for(n = 0; n < CAR_IMG_SCAN_ROWS; n ++)
    {
        y = (uint16)n * CAR_IMG_SCAN_STEP + (CAR_IMG_SCAN_STEP - 1);

        if(CAR_ROW_FLAG_REAL == info->row_flag[n])
        {
            color = RGB565_GREEN;
        }
        else if(CAR_ROW_FLAG_FIX == info->row_flag[n])
        {
            color = RGB565_YELLOW;
        }
        else
        {
            color = RGB565_RED;
        }

        /* 所有测到的边界都画红点：一行里有几条支路就画几对，肉眼直接看哪条更柔和。 */
        for(c = 0; c < info->cand_cnt[n]; c ++)
        {
            CAM_SCREEN_POINT(CAM_PT_X(info->cand_left [n][c]), CAM_PT_Y(y), RGB565_RED);
            CAM_SCREEN_POINT(CAM_PT_X(info->cand_right[n][c]), CAM_PT_Y(y), RGB565_RED);
        }
        CAM_SCREEN_POINT(CAM_PT_X(info->center[n]), CAM_PT_Y(y), color);
    }

#if CAR_SKELETON_ENABLE
    /* 火烧法骨架：品红 = 烧出来的骨架像素，青色 = 自下而上跟踪出的骨架中线。
     * 青线和你现在那根绿线（灰度中线）放一起看最直观：岔口处骨架会分成两股，
     * 青线只跟离上一行最近的那股。停车时才算，跑车时这里是上一帧的残留。 */
    if(cam_skel_draw)
    {
        const uint8 *skel_mask = car_skeleton_mask();
        uint16 sx, sy;

        /* 【关键】必须按屏幕像素的"覆盖范围"取或，不能反过来把每个源像素映射到屏幕。
         * 屏幕 126x80 显示 188x120，缩小比例 0.67：一根 1 像素宽的骨架线如果正向映射，
         * 大约三分之一的点会被挤到同一个屏幕像素、剩下的位置空出来 —— 直线变虚线、圆弧断成碎点，
         * 看上去就是"环看不清"。这里反过来：每块屏幕像素把落在它里面的源像素"或"一遍。 */
        for(sy = 0; sy < CAM_IMG_DIS_H; sy ++)
        {
            uint16 y0 = (uint16)((uint32)sy * MT9V03X_H / CAM_IMG_DIS_H);
            uint16 y1 = (uint16)(((uint32)sy + 1) * MT9V03X_H / CAM_IMG_DIS_H);

            if(y1 <= y0) { y1 = (uint16)(y0 + 1); }
            if(y0 < CAR_SKEL_ROW_TOP) { y0 = CAR_SKEL_ROW_TOP; }
            if(y1 > (uint16)(CAR_SKEL_ROW_TOP + CAR_SKEL_ROWS)) { y1 = (uint16)(CAR_SKEL_ROW_TOP + CAR_SKEL_ROWS); }

            for(sx = 0; sx < CAM_IMG_DIS_W; sx ++)
            {
                uint16 x0 = (uint16)((uint32)sx * MT9V03X_W / CAM_IMG_DIS_W);
                uint16 x1 = (uint16)(((uint32)sx + 1) * MT9V03X_W / CAM_IMG_DIS_W);
                uint16 ry, rx;
                uint8 hit = 0;

                if(x1 <= x0) { x1 = (uint16)(x0 + 1); }
                for(ry = y0; (ry < y1) && (0 == hit); ry ++)
                {
                    for(rx = x0; rx < x1; rx ++)
                    {
                        if(CAR_SKEL_AT(skel_mask, (uint16)(ry - CAR_SKEL_ROW_TOP), rx))
                        {
                            hit = 1;
                            break;
                        }
                    }
                }
                if(hit)
                {
                    CAM_SCREEN_POINT(sx, sy, RGB565_MAGENTA);
                }
            }
        }

        /* 骨架中线（青）：一行一个点，同样补成两点高，缩小后不至于漏掉 */
        for(sy = 0; sy < CAM_IMG_DIS_H; sy ++)
        {
            uint16 ry = (uint16)((uint32)sy * MT9V03X_H / CAM_IMG_DIS_H) - CAR_SKEL_ROW_TOP;
            if((ry < CAR_SKEL_ROWS) && (car_skel_view.row_center[ry] != CAR_SKEL_NONE))
            {
                CAM_SCREEN_POINT(CAM_PT_X(car_skel_view.row_center[ry]), sy, RGB565_CYAN);
            }
        }

        /* 另一股（黄）：十字的横向臂、环岛的另一侧。
         * 紫色骨架把所有分支画成一个颜色，十字/环在 126x80 的小屏上就跟主干糊在一起 ——
         * 这一根黄线就是"这里还有一条路"的提示：走十字时它是横向那条，进环岛时它是环的另一边。
         * 只在两股靠得近（<= CAR_SKEL_ALT_MARK_MAX）的那些行画，也就是岔口的结合点：
         * 全画的话 120 行里有七十多行都有第二股，屏上会糊成一片。 */
        for(sy = 0; sy < CAM_IMG_DIS_H; sy ++)
        {
            uint16 ry = (uint16)((uint32)sy * MT9V03X_H / CAM_IMG_DIS_H) - CAR_SKEL_ROW_TOP;
            if((ry < CAR_SKEL_ROWS) && (car_skel_view.alt_center[ry] != CAR_SKEL_NONE)
               && (car_skel_view.row_center[ry] != CAR_SKEL_NONE)
               && (CAR_SKEL_DIST(car_skel_view.alt_center[ry], car_skel_view.row_center[ry]) <= CAR_SKEL_ALT_MARK_MAX))
            {
                CAM_SCREEN_POINT(CAM_PT_X(car_skel_view.alt_center[ry]), sy, RGB565_YELLOW);
            }
        }
    }
#endif
    // 图像正中心参考线（蓝色虚线）：中线跑到它右边，说明车偏左了
    for(y = 0; y < MT9V03X_H; y += 4)
    {
        CAM_SCREEN_POINT(CAM_PT_X(CAR_IMG_CENTER), CAM_PT_Y(y), RGB565_BLUE);
    }
    if(info->ring_abc)
    {
        const char *labels[3] = {"A", "B", "C"};
        for(n = 0; n < 3; n ++)
        {
            if(!(info->ring_abc & (1u << n))) continue;
            y = (uint16)info->ring_abc_row[n] * CAR_IMG_SCAN_STEP + CAR_IMG_SCAN_STEP - 1;
            cam_screen_text_small(CAM_PT_X(info->ring_abc_x[n]), CAM_PT_Y(y), labels[n]);
        }
    }

}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     刷新屏幕下方的四行文字及底部按键状态
// 参数说明     info：当前识别结果；控制状态使用 cam_control 快照
// 返回参数     无
// 说明         第 1 行是曝光 + 保存状态（键1/2 调的就是它，长按停止键时行尾加 GRY）；TH 为阈值，FPS 为已处理帧数，
//              E/N 为偏差，ROW 为有效/丢失行，Q 为置信度；底部一行是控制状态 + 急停自检 + 按键。

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     旧入环角度门（默认关闭）：当前由 ABC 图像特征启动圆环
// 参数说明     无
// 返回参数     1 = 允许进环 aim；0 = 本帧不允许
// 逻辑说明     默认直接放行；仅显式启用旧角度门时使用下列判断。角度是 -180~+180 环绕的，"接近 ±180" = |angle| >= CAR_RING_ENTRY_ANGLE_MIN_DEG(160)。
//              仅启用旧角度门时，IMU 未标定按 CAR_RING_ENTRY_ANGLE_FALLBACK 处理；当前默认直接放行。
//              没编 IMU 的固件里这道门不生效（返回 1），行为和以前一样。
//-------------------------------------------------------------------------------------------------------------------
static uint8 cam_ring_entry_gate (void)
{
#if !CAR_RING_ENTRY_ANGLE_ENABLE
    return 1;
#elif CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    float a;
    if(!car_board_imu_ok()) { return (uint8)CAR_RING_ENTRY_ANGLE_FALLBACK; }
    a = car_board_imu_yaw_deg();
    if(a < 0.0f) { a = -a; }
    return (a >= CAR_RING_ENTRY_ANGLE_MIN_DEG) ? 1 : 0;
#else
    return 1;
#endif
}



//-------------------------------------------------------------------------------------------------------------------
static void cam_screen_refresh (const car_image_info_struct *info)
{
    char   txt[32]; /* ABC/IN/ENT 的最大数字展开可达24字符，截断显示前先保证缓冲足够。 */
    uint16 y = CAM_TXT_Y0;
    const char *state_txt;

    CAM_SCREEN_COLOR(RGB565_RED, RGB565_WHITE);                 // 画完图区颜色可能被改过，这里重新定死红字白底

    /* 图像下面这几行统一用 6x8 小字（TFT180：一行 21 个字符、行高 8 像素）。
     * 原来的 8x16 一行只放 16 个字符、4 行就吃掉 64 像素，IMU 失败原因码没地方写；
     * 换小字以后 84~147 之间有 8 行可用，骨架统计和角度都能显示。 */
    CAM_SCREEN_FONT_SMALL();

    /* 第 1 行：当前曝光。按键1/2 改的就是这个数，行尾是保存状态：
     *   OK  = 已经写进 Flash，掉电再上电还是这个值
     *   ..  = 刚改完还没写，松手 CAM_SAVE_DELAY_MS 之后自动写
     *   ERR = 写入失败（随下一次改值重试）；GRY/IMG = 灰度预览 / 串口灰度图模式 */
    sprintf(txt, "EXP:%4d %s%s", (int)cam_exp,
            (0 == cam_exp_save_state) ? "OK " : ((1 == cam_exp_save_state) ? ".. " : "ERR"),
            cam_uart_img_mode ? "IMG" : (cam_gray_view ? "GRY" : ""));
    cam_screen_text_small(0, y, txt);
    y += CAM_TXT_ADV;

    sprintf(txt, "TH:%3d FPS:%2d", (int)info->threshold, (int)cam_fps);
    cam_screen_text_small(0, y, txt);
    y += CAM_TXT_ADV;

    sprintf(txt, "N:%5d S:%5d", (int)info->err_norm, (int)(cam_control.steering.error*1000.0f));
    cam_screen_text_small(0, y, txt);
    y += CAM_TXT_ADV;

#if CAR_SKELETON_ENABLE
    /* 第 4 行：火烧法骨架数据（轮数 / 骨架像素数 / 本次耗时 ms），ROW/Q 在串口遥测里。 */
    if(car_skel_ipc.busy)
    {
        sprintf(txt, "SK: burning");                            // CPU1 正在烧
    }
    else if(!cam_skel_ran)
    {
        sprintf(txt, "SK: idle");                               // 还没有结果（刚上电 / 跑车时不算）
    }
    else if(!cam_skel_draw)
    {
        sprintf(txt, "SK: stale");                              // 结果过期，不画（防紫色残留）
    }
    else if(car_skel_view.ok)
    {
        sprintf(txt, "SK %3dp %3dms", (int)car_skel_view.px, (int)car_skel_view.ms);
    }
    else
    {
        sprintf(txt, "SK: no road");                            // 烧了但没找到路面
    }
    cam_screen_text_small(0, y, txt);
#else
    sprintf(txt, "ROW:%2d/%2d Q:%3d", (int)info->valid_rows,
            (int)info->lost_rows, (int)info->confidence);
    cam_screen_text_small(0, y, txt);
#endif
    y += CAM_TXT_ADV;

    /* 第 5 行：关闭 IMU 时显示黑带 F（可见）/R（到停车行）/Y（近侧行号）。
     * 启用 IMU 时显示陀螺仪角度（上电累计转角，度，右转为正，-180 ~ +180）；
     * 没标定成功就显示失败原因：r1 自检/通信 · r2 采样无效 · r3 零偏过大 · r4 标定时在动 · r5 地址(ID)不对。 */
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    if(car_board_imu_ok())
    {
        float a = car_board_imu_yaw_deg();
        /* S = 当前标度 x1000，紧跟角度显示：读角度的时候一定看得见。
         * 改完 car_config.h 烧进去，先确认这里变了 —— 没变就是 ADS 没重编（Project -> Clean 再 Build）。 */
        sprintf(txt, "ANG %4d G%d S%d", (int)((a < 0.0f) ? (a - 0.5f) : (a + 0.5f)),
                (int)cam_entry_gate, (int)(CAR_IMU_GYRO_SCALE * 1000.0f));
    }
    else
    {
        uint16 pr;
        sprintf(txt, "IMU FAIL r%u", (unsigned)car_board_imu_fail_reason());
        cam_screen_text_small(0, y, txt);
        /* 下一行放探针结果：68:xx 69:xx（0xFF = 那个地址没人应答）。
         * r1 且两个都是 FF = 总线/供电；r6 = 69:68（AD0 没接地）；r7 = 68:68 但写不通。 */
        pr = car_board_imu_probe_raw();
        y += CAM_TXT_ADV;
        sprintf(txt, "68:%02X 69:%02X", (unsigned)(pr >> 8), (unsigned)(pr & 0xFFu));
    }
#else
    sprintf(txt, "F:%u R:%u Y:%3u", (unsigned)cam_finish_obs.visible,
            (unsigned)cam_finish_obs.ready, (unsigned)cam_finish_obs.y);
#endif
    cam_screen_text_small(0, y, txt);
    y += CAM_TXT_ADV;

    /* IN 为当前入口识别脉冲，ENT 为累计次数，避免刷屏错过单帧事件。 */
    sprintf(txt, "ABC:%u IN:%u ENT:%u", (unsigned)info->ring_abc,
            (unsigned)info->ring_in, (unsigned)info->ring_entry_count);
    cam_screen_text_small(0, y, txt);
    y += CAM_TXT_ADV;

    /* 第 7 行：固定环内脉宽 / 等 C 再现 / 请求直道 / 出口循迹；阶段由控制器提供。 */
    sprintf(txt, "R:%s C:%u        ",
            cam_control.visual_ring_phase==CAR_RING_LEAVE_C ? "HOLD" :
            cam_control.visual_ring_phase==CAR_RING_WAIT_C ? "WAIT C" :
            cam_control.visual_ring_phase==CAR_RING_CENTER ? "CENTER" :
            cam_control.visual_ring_phase==CAR_RING_EXIT_LINE ? "EXIT" : "LINE",
            (unsigned)((info->ring_abc & 4u)!=0));
    cam_screen_text_small(0, y, txt);
#if !(CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE))
    /* 第 8 行：确认帧数/门槛、当前阻断原因和实际帧龄。显示截断到 99/999，内部计数与时间不变。 */
    y += CAM_TXT_ADV;
    sprintf(txt, "FC:%u/%u %-5s A:%03u",
            (unsigned)(cam_finish.on_frames > 99 ? 99 : cam_finish.on_frames),
            (unsigned)(CAR_FINISH_ON_FRAMES > 99 ? 99 : CAR_FINISH_ON_FRAMES),
            car_finish_gate_name(cam_finish.gate),
            (unsigned)(cam_finish_age_ms > 999 ? 999 : cam_finish_age_ms));
    cam_screen_text_small(0, y, txt);
#endif
#if CAR_DRIVE_ENABLE && CAR_IMU_ENABLE
    y += CAM_TXT_ADV;

    /* 第 8 行：TOT = 上电以来累计角度（**不绕 ±180**，转 10 整圈读 ~3600）；S = 当前标度 x1000。
     * 标定就靠这一行：转 10 整圈，新 SCALE = 当前 SCALE x 3600 / TOT。 */
    sprintf(txt, "TOT:%6d B%d", (int)car_board_imu_yaw_total_deg(), (int)car_board_imu_bias_dps());
    cam_screen_text_small(0, y, txt);
#endif

    /* 最下面一行（6x8 小字，一行 21 个字符）：控制状态 + 急停自检 + 4 个键的实时按下标志（1 = 按下）。
     * E4ON = 键4 硬急停可用；E4OFF = 该键被判为没接/接错/常闭，本次上电急停已跳过。 */
    state_txt = CAR_DRIVE_ENABLE ? car_control_state_name(cam_control.state) : car_image_state_name(info->state);
    CAM_SCREEN_FONT_SMALL();
    sprintf(txt, "%s E4%s K:%d%d%d%d", state_txt,
            car_board_estop_usable() ? "ON" : "OFF",
            (int)(gpio_get_level(CAM_KEY1_PIN) == 0), (int)(gpio_get_level(CAM_KEY2_PIN) == 0),
            (int)(gpio_get_level(CAM_KEY3_PIN) == 0), (int)(gpio_get_level(CAM_KEY4_PIN) == 0));
    cam_screen_text_small(0, CAM_SCR_H - 8, txt);
    CAM_SCREEN_FONT();
}

// **************************** 代码区域 ****************************
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CPU0 程序入口，完成初始化并持续处理图像、按键和显示
// 参数说明     无；由启动代码调用
// 返回参数     正常运行不返回
// 逻辑说明     相机配置成功不等于已经收到完整帧；B2 阶段提示用于定位初始化后的停留点。
// 逻辑说明     纯视觉模式不等待 CPU1 握手，避免空闲副核阻塞主核启动。
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     跳帧判据：这一帧是不是已经旧到该直接丢掉
// 参数说明     age_ms 帧龄（现在 - 采集完成时刻）；interval_ms 最近帧间隔的 EMA
// 返回参数     1 = 丢掉（不识别、不控制、不刷屏）；0 = 正常处理
// 逻辑说明     两个门槛要同时满足：绝对（CAM_SKIP_LATE_MS）和相对（最近帧间隔 × CAM_SKIP_INTERVAL_MUL）。
//              只卡绝对的话，摄像头本来就慢（长曝光、掉到 10 fps）时会把帧全丢光；
//              加上相对门槛后，"按它自己的节奏还算新鲜"的帧一定会被处理。
//              宿主机用 main_loop_suite 里的 assert 直接测这个函数（它 #include 了本文件）。
//-------------------------------------------------------------------------------------------------------------------
#if (CAM_SKIP_LATE_MS > 0)
static uint8 cam_frame_stale (uint32 age_ms, int32 interval_ms)
{
#if (CAM_SKIP_LATE_MS > 0)
    if(interval_ms < 1) { interval_ms = 1; }
    if((age_ms > (uint32)CAM_SKIP_LATE_MS) &&
       (age_ms > (uint32)(interval_ms * CAM_SKIP_INTERVAL_MUL)))
    {
        return 1;
    }
#else
    (void)age_ms; (void)interval_ms;
#endif
    return 0;
}
#endif                                                          /* CAM_SKIP_LATE_MS > 0 */

//-------------------------------------------------------------------------------------------------------------------
int core0_main(void)
{
    uint32 now;
    uint32 frame_ms;

    clock_init();                                               // 获取时钟频率<务必保留>
    debug_init();                                               // 初始化默认调试串口
    car_finish_reset(&cam_finish, 0);
    system_start();                                             // 启动计时（算帧率用）

    // ------------------------- 1. 先让"程序跑起来了"看得见 -------------------------
    gpio_init(CAM_LED1_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);      // 核心板 LED 低电平点亮
    gpio_set_level(CAM_LED1_PIN, 1);                            // 先灭

    CAM_SCREEN_DIR();                                           // 显示方向必须在 init 之前定（库只在初始化时读一次）
    CAM_SCREEN_INIT();
    CAM_SCREEN_CLEAR();
    CAM_SCREEN_FONT();
    CAM_SCREEN_COLOR(RGB565_RED, RGB565_WHITE);

    cam_key_init();
    car_board_init();
    car_image_init();                                           // 识别模块初始化

    // ------------------------- 2. 摄像头初始化 -------------------------
    cam_screen_text(0,0,"B2 WHITE ROAD");
    cam_boot_note(1,"CAMERA INIT");
    printf("\r\n===== patrol: camera + car_image =====\r\n");

    if(mt9v03x_init())                                          // 0 = 成功   1 = 失败
    {
        CAM_SCREEN_CLEAR();                                     // 每行不超过 16 个字符，128 宽的屏才放得下
        cam_screen_text(0, 32, "CAMERA FAIL");
        cam_screen_text(0, 56, "1 3V3 CAM LED");
        cam_screen_text(0, 76, "2 SWAP TXD/RXD");
        cam_screen_text(0, 96, "3 D0-D7 ORDER");
        printf("mt9v03x_init() FAIL: check 3.3V power and TXD/RXD wiring\r\n");

        while(TRUE)                                             // 初始化失败就停在这里闪灯
        {
            gpio_set_level(CAM_LED1_PIN, 0);
            system_delay_ms(80);
            gpio_set_level(CAM_LED1_PIN, 1);
            system_delay_ms(80);
        }
    }

    cam_boot_note(2,"CAMERA OK / EXP");
    cam_exp_load();                                             // 有 Flash 保存值（同版本）就用它，否则用 CAM_EXP_DEFAULT
    mt9v03x_set_exposure_time(cam_exp);
    cam_fps_t0 = system_getval_ms();

    CAM_SCREEN_CLEAR();
    printf("camera ok: %dx%d  exp=%d\r\n", MT9V03X_W, MT9V03X_H, cam_exp);
    printf("mode=%s  line=%s\r\n",
           (CAR_IMG_MODE == CAR_IMG_MODE_SINGLE) ? "single" : "double",
           (CAR_IMG_LINE_DARK) ? "dark" : "bright");
#if CAM_UART_IMG_ENABLE
    printf("img: hold key4 %u ms = UART gray @%u baud\r\n", (unsigned)CAM_UART_IMG_LONG_MS, (unsigned)CAM_UART_IMG_BAUD);
#endif

#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    /* 陀螺仪：约 1 秒静止标定零偏。纯视觉模式下 IMU 挂了只提示、不锁起步；
     * 圆环模式没有 yaw 就没法走，保持原来的 START LOCKED。 */
    cam_screen_text(0, 40, "IMU: HOLD STILL");
    if(!car_board_imu_init())
    {
        char why[16];
        /* 屏上直接带原因码，省得再去接串口：
         *   r1 = 自检/通信失败（接线、3V3、SCL/SDA）
         *   r5 = 地址对但 WHO_AM_I 不对（AD0 没接地 / 总线上还有别的 0x68）
         *   r2 = 采样读不到合理值   r3 = 零偏过大   r4 = 标定时车在动 */
        sprintf(why, "IMU FAIL r%u", (unsigned)car_board_imu_fail_reason());
        cam_screen_text(0, 60, why);
#if CAR_RING_ENABLE
        cam_screen_text(0, 76, "START LOCKED");
#endif
        printf("imu: init FAIL r%u bias:%d dps probe 68:%02X 69:%02X (ad0=gnd? 3v3?) 车照常跑\r\n",
               (unsigned)car_board_imu_fail_reason(), (int)car_board_imu_bias_dps(),
               (unsigned)(car_board_imu_probe_raw() >> 8),
               (unsigned)(car_board_imu_probe_raw() & 0xFFu));
    }
    else
    {
        cam_screen_text(0, 60, "IMU " CAR_IMU_DEV_NAME);
        printf("imu: %s ok bias:%d dps scale x1000:%d\r\n", CAR_IMU_DEV_NAME,
               (int)car_board_imu_bias_dps(), (int)(CAR_IMU_GYRO_SCALE * 1000.0f));
    }
#endif
#if CAR_VISION_ONLY
    cam_screen_text(0,0,"B2 WHITE ROAD");
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    cam_screen_text(0,100,"VISION OPEN PWM");                   /* 40/60 已经给 IMU 了，往下挪一行 */
#else
    cam_screen_text(0,40,"VISION OPEN PWM");
#endif
#endif

#if !CAR_VISION_ONLY
    cam_boot_note(3,"WAIT CPU1");
    cpu_wait_event_ready();
#endif
    /* 纯视觉外设全部由 CPU0 管理，不依赖空闲 CPU1 的启动握手。 */
    cam_boot_note(3,"PIT INIT");
    pit_ms_init(CCU60_CH0, CAR_CONTROL_MS);
    cam_boot_note(4,"WAIT FRAME");
    cam_wait_ms=system_getval_ms();

    while(TRUE)
    {
        now=system_getval_ms();
        // 帧率与心跳不依赖 finish_flag，即使一帧都没有，仍能看出主循环是否运行。
        if(now-cam_fps_t0>=1000)
        {
            cam_fps=(uint16)cam_frame_cnt;
            cam_frame_cnt=0;
            cam_fps_t0=now;
            cam_led_level=!cam_led_level;
            gpio_set_level(CAM_LED1_PIN,cam_led_level);
        }
        // 等待页每秒刷新；电机的 150 ms 图像超时保护由 PIT 独立执行。
        if((!cam_seen_frame || now-cam_last_processed_ms>=1000) &&
           now-cam_wait_ms>=1000)
        {
            cam_wait_ms=now;
            cam_wait_screen();
        }
        car_boot_stage=10;
        car_board_status(&cam_control);
        // ------------------------- 3. 按键 -------------------------
        if(cam_key_edge(0, (uint8)(gpio_get_level(CAM_KEY1_PIN) == 0)) && cam_control.state != CAR_RUNNING)       // 按键1：曝光 +
        {
            cam_exp = (cam_exp + CAM_EXP_STEP > CAM_EXP_MAX) ? CAM_EXP_MAX : (cam_exp + CAM_EXP_STEP);
            mt9v03x_set_exposure_time(cam_exp);
            cam_exp_save_state = 1;                             // 标记待保存，松手后才写 Flash
            cam_exp_save_ms = system_getval_ms();
            printf("exp = %d\r\n", cam_exp);
        }
        if(cam_key_edge(1, (uint8)(gpio_get_level(CAM_KEY2_PIN) == 0)) && cam_control.state != CAR_RUNNING)       // 按键2：曝光 -
        {
            cam_exp = (cam_exp < CAM_EXP_MIN + CAM_EXP_STEP) ? CAM_EXP_MIN : (cam_exp - CAM_EXP_STEP);
            mt9v03x_set_exposure_time(cam_exp);
            cam_exp_save_state = 1;                             // 标记待保存，松手后才写 Flash
            cam_exp_save_ms = system_getval_ms();
            printf("exp = %d\r\n", cam_exp);
        }
        if(cam_key_edge(2, (uint8)(gpio_get_level(CAM_KEY3_PIN) == 0)))
        {
#if CAR_DRIVE_ENABLE
            if(cam_control.state == CAR_RUNNING) car_board_stop();
            else if(cam_uart_img_mode) printf("start refused: IMG MODE on (long-press key4 to exit)\r\n");
            else {
                uint8 started=car_board_start();
                if(started) car_finish_reset(&cam_finish,system_getval_ms());
                printf("start:%d (need fresh good frames)\r\n",started);
            }
#else
            if(!cam_manual_th) cam_manual_th=car_image_get_threshold()+CAM_TH_STEP;
            else cam_manual_th+=CAM_TH_STEP;
            if(cam_manual_th>CAM_TH_MANUAL_MAX) cam_manual_th=0;
            car_image_set_threshold(cam_manual_th);
#endif
        }
        if(cam_key_edge(3, (uint8)(gpio_get_level(CAM_KEY4_PIN) == 0)))
        {
#if CAR_DRIVE_ENABLE
            car_board_stop();
#else
            cam_show_bin=!cam_show_bin;
#endif
        }
        /* 长按停车键（键4）CAM_UART_IMG_LONG_MS 毫秒：进入/退出“串口灰度图”模式（电锁存，松手不退出）。
         * 只在按住第一次到达这个时长时触发，必须松手才能触发下一次；进入时先停车，模式内禁止键3 启动。
         * 只动显示和串口：识别与控制在发图之前已经用同一份快照算完，红绿标注照常。
         * 上电后这颗键必须先松开过一次，键卡住/短路时不会自己进模式。 */
        {
            uint8 key_held = (uint8)(gpio_get_level(CAM_UART_IMG_PIN) == 0);
            if(!key_held)
            {
                cam_stop_hold_ms       = 0;                         // 松手：清计时，允许下一次长按
                cam_uart_img_latch     = 0;
                cam_key_seen_release   = 1;
            }
            else if(0 == cam_stop_hold_ms)
            {
                cam_stop_hold_ms = now ? now : 1;                   // 0 当"没在按"的哨兵，ms 回绕时避开 0
            }
            else if(cam_key_seen_release && (0 == cam_uart_img_latch) &&
                    ((uint32)(now - cam_stop_hold_ms) >= CAM_UART_IMG_LONG_MS))
            {
                cam_uart_img_latch = 1;
                CAM_UART_IMG_TOGGLE();
            }
            cam_gray_view = cam_uart_img_mode;                      // 模式内屏幕也看灰度原图
        }

        // ------------------------- 3.5 曝光保存 -------------------------
        // 改完松手 CAM_SAVE_DELAY_MS 之后写一次 Flash；擦+写要几毫秒，所以不在按键那一刻做。
#if CAM_SAVE_ENABLE
        if((1 == cam_exp_save_state) && ((uint32)(now - cam_exp_save_ms) >= CAM_SAVE_DELAY_MS))
        {
            cam_exp_save();
        }
#endif

        // ------------------------- 4. 有新图就识别 + 显示 -------------------------
        if(mt9v03x_finish_flag)
        {
            /* ---- 1) 跳帧：过期帧直接丢掉，别拿旧图算方向（见 CAM_SKIP_LATE_MS 上面那段说明） ---- */
            {
                uint32 cap_ms = car_capture_ms;
#if (CAM_SKIP_LATE_MS > 0)
                uint32 age_ms = system_getval_ms() - cap_ms;
#endif
                uint32 gap_ms = (0 != cam_last_capture_ms) ? (cap_ms - cam_last_capture_ms) : 0;
                cam_last_capture_ms = cap_ms;
                if((gap_ms > 2) && (gap_ms < 200))                  /* 帧间隔 EMA；首帧/超时那种异常值不参与 */
                {
                    cam_interval_ms += ((int32)gap_ms - cam_interval_ms) / 4;
                }
#if (CAM_SKIP_LATE_MS > 0)
                if(cam_frame_stale(age_ms, cam_interval_ms))
                {
                    mt9v03x_finish_flag = 0;                        /* 丢掉：不复制、不识别、不控制、不刷屏 */
                    if(cam_skip_cnt < 0xFFFF) { cam_skip_cnt ++; }
                    continue;                                       /* 回循环顶部等下一帧 —— 帧龄不会继续堆 */
                }
#endif
/* 黑带停车启用时，新鲜帧优先检测，不能被分频跳过。 */
#if (CAM_DECIMATE_N > 1) && !CAR_FINISH_ENABLE
                cam_dec_div ++;
                if(cam_dec_div < CAM_DECIMATE_N)                    /* 按 N 帧取 1：这一帧不处理 */
                {
                    mt9v03x_finish_flag = 0;
                    if(cam_skip_cnt < 0xFFFF) { cam_skip_cnt ++; }
                    continue;
                }
                cam_dec_div = 0;
#endif
            }
            /* 完整帧尚未被取走时，VSYNC 中断会跳过新的采集，保证 DMA 缓冲稳定。
             * 先复制数据再清完成标志，之后识别/显示与下一帧 DMA 采集可以并行。 */
            if(!cam_seen_frame) cam_boot_note(5,"COPY FRAME");
            car_boot_stage=5;
            // 保留该帧的采集时刻，不能改成识别结束或刷屏结束时刻。
            frame_ms = car_capture_ms;
            memcpy(cam_frame, mt9v03x_image, sizeof(cam_frame));
            mt9v03x_finish_flag = 0;
            car_board_status(&cam_control);
            car_image_set_route(car_control_route(&cam_control));
            if(!cam_seen_frame) cam_boot_note(6,"IMAGE PROCESS");
            car_boot_stage=6;
            cam_entry_gate = cam_ring_entry_gate();                 /* 默认放行：ABC 入环不要求与起点朝向相反 */
            car_image_set_ring_entry_gate(cam_entry_gate);
            car_image_process_gray(cam_frame[0], &cam_info);
            if(!cam_seen_frame) cam_boot_note(7,"VISION CONTROL");
            car_boot_stage=7;
            cam_vision_control(frame_ms);
            car_board_status(&cam_control);

            cam_frame_cnt ++;
            now = system_getval_ms();
            cam_last_processed_ms=now;
            cam_seen_frame=1;
#if CAM_UART_IMG_ENABLE
            /* 串口灰度图模式：识别/控制已经用这一帧算完，此时 cam_frame 还是原始灰度；
             * 下面的显示分支会把它原地二值化，所以整帧发送必须放在这之前。
             * 发一帧是阻塞的（460800 约 0.49 s），模式内主循环就按这个节奏走 —— 模式内本来就不许跑车。 */
            if(cam_uart_img_mode)
            {
                cam_uart_img_div ++;
                if(cam_uart_img_div >= CAM_UART_IMG_EVERY_N)
                {
                    cam_uart_img_div = 0;
                    cam_uart_img_send(cam_frame[0], MT9V03X_W, MT9V03X_H, (uint8)cam_info.threshold);
                }
            }
#endif

            /* ---- 2) 让位：识别+控制刚做完，如果这时又已经有一帧在等，说明这一拍 ≥25 ms，
             * 这一拍就别刷屏、别发遥测了 —— 先把新帧算掉，帧龄才不会越堆越大。
             * 首帧（还没显示过）例外：先让用户看到画面。 ---- */
            cam_yield_now = 0;
#if CAM_DISPLAY_YIELD
            if(cam_display_ready && (!cam_uart_img_mode) && mt9v03x_finish_flag)
            {
                cam_yield_now = 1;
                if(cam_yield_cnt < 0xFFFF) { cam_yield_cnt ++; }
            }
#endif
            // 首帧和等待页恢复后的首帧立即显示，其余帧按显示周期抽取。
            if((0 == cam_yield_now) && (!cam_display_ready || now-cam_display_ms >= CAR_DISPLAY_REFRESH_MS))
            {
                if(!cam_display_ready)
                {
                    CAM_SCREEN_CLEAR();
                    cam_boot_note(8,"DISPLAY FRAME");
                }
                car_boot_stage=8;
                cam_display_ms=now;
                cam_mean=cam_image_mean(cam_frame[0]);
#if CAR_SKELETON_ENABLE
                /* 火烧法（骨架抽取）跑在 CPU1 上 —— 双核的另一半本来就空转。
                 * CPU0 在这里只做两件事：收结果（runs 变了就是新的）、投递新帧（CPU1 忙就跳过）。
                 * 全程不阻塞，帧率不受影响，所以再也不会出现"5 帧 + 轮子不动"那种事。
                 * 注意 car_skel_ipc.busy==1 期间 car_skel 可能是半新半旧，屏上那一行就别当真。 */
                if(car_skel_ipc.runs != cam_skel_runs)                  // CPU1 出了新结果
                {
                    cam_skel_runs = car_skel_ipc.runs;
                    car_skel_view.ms   = (uint16)(now - cam_skel_req_ms);    // 投递到出结果的总耗时
                    cam_skel_ran  = 1;
                    cam_skel_busy_ms = 0;
                    cam_skel_ok_ms   = now;
                    cam_skel_runs_ms = now;
                }

                /* 卡死自愈：CPU1 正常一帧 150~250ms。busy 挂着超过 CAR_SKELETON_STUCK_MS，
                 * 说明那一边没在跑（没启动 / 卡住 / 标志刷不出去），这里强制放开，
                 * 至少能继续投递，不会像之前那样永远停在第一帧的骨架上。 */
                if(car_skel_ipc.busy)
                {
                    if(0 == cam_skel_busy_ms)
                    {
                        cam_skel_busy_ms = now ? now : 1;
                    }
                    else if((uint32)(now - cam_skel_busy_ms) > CAR_SKELETON_STUCK_MS)
                    {
                        car_skel_ipc.busy = 0;                      // 强制放开，下一拍重新投递
                        cam_skel_busy_ms  = 0;
                        if(cam_skel_stuck < 0xFFFF) { cam_skel_stuck ++; }
                    }
                }
                else
                {
                    cam_skel_busy_ms = 0;
                }
                if((CAR_SKELETON_WHILE_RUNNING || cam_control.state != CAR_RUNNING)
                   && (0 == car_skel_ipc.busy))
                {
                    if(car_skeleton_request(cam_frame[0], cam_info.threshold))
                    {
                        cam_skel_req_ms = now;
                    }
                }

#if CAR_SKELETON_CPU0_FALLBACK
                /* 兜底：停车时副核超过 CAR_SKELETON_STALE_MS 一直不出结果（runs 不涨、也不忙、也没有排队），
                 * 说明 CPU1 那边没在跑，就在 CPU0 上烧一次。只烧一次、只在停车时，
                 * 不会像最初那样每帧都烧把帧率拖垮；串口 f: 能看到触发次数。 */
                if((cam_control.state != CAR_RUNNING)
                   && (0 == car_skel_ipc.busy)
                   && ((uint32)(now - cam_skel_runs_ms) > CAR_SKELETON_STALE_MS))
                {
                    uint32 skel_t0 = system_getval_ms();
                    car_skel_ipc.req = 0;                           // 没人来取，清掉，别一直堵着
                    car_skeleton_process(cam_frame[0], cam_info.threshold);
                    car_skeleton_publish();
                    car_skel_view.ms = (uint16)(system_getval_ms() - skel_t0);
                    cam_skel_ok_ms   = now;
                    cam_skel_runs_ms = now;
                    cam_skel_ran     = 1;
                    if(cam_skel_fb < 0xFFFF) { cam_skel_fb ++; }
                }
#endif

                /* 只画「新鲜且不在烧」的结果：过期就干脆不画，屏幕上不会留下旧骨架（紫色残留就是这么来的）。 */
                cam_skel_draw = (uint8)(car_skel_view.ok
                                        && (0 == car_skel_ipc.busy)
                                        && ((uint32)(now - cam_skel_ok_ms) <= CAR_SKELETON_STALE_MS));
#endif
                /* 识别、控制与均值统计都已读完灰度快照，此时才能原地转换为二值预览。
                 * 下一帧 memcpy 会覆盖它；不要直接修改正在采集的 mt9v03x_image。
                 * 长按停止键时故意跳过转换：原始灰度快照直接送屏，红绿标注照原样画在上面。 */
                if(cam_show_bin && !cam_gray_view) car_image_binary_preview(cam_frame[0], cam_info.threshold);
                CAM_SCREEN_IMAGE(cam_frame[0], 0);
                cam_draw_overlay(&cam_info);
                cam_screen_refresh(&cam_info);
                cam_display_ready=1;
                car_boot_stage=9;
            }
            /* 串口遥测单独按 CAR_TELEMETRY_REFRESH_MS 限速：
             * 一条遥测约 110 字符，115200 波特下要 10 ms，挂在刷屏分支里会把预览帧率一起拖下去。 */
            cam_watch_run_state(now);                           // 停车原因黑匣子：每拍记一次状态切换
            if((0 == cam_yield_now) && (!cam_uart_img_mode) && ((uint32)(now-cam_telemetry_ms) >= CAR_TELEMETRY_REFRESH_MS))
            {
                cam_telemetry_ms=now;
#if CAR_VISION_ONLY
                printf("mode:VISION th:%u wp:%u ct:%u E:%d N:%d S:%d row:%d/%d bend:%d c:%d/%d/%d q:%u junction:%u fork:%u ring:%u rdir:%d isl:%u hold:%u aim:%u zone:%u abc:%u rin:%u rex:%u ctl:%s speed:NA duty_target:%d pwm:%u/%u us:%u starts:%u stp:%u why:%s sage:%u amax:%u skip:%u/%u\r\n",
                       cam_info.threshold, cam_info.white_pct, cam_info.contrast, cam_info.err, cam_info.err_norm,
                       (int)(cam_control.steering.error*1000.0f), cam_info.valid_rows, cam_info.lost_rows, cam_info.bend_norm,
                       (int)cam_info.near_center, (int)cam_info.center[CAR_IMG_ROW_MID], (int)cam_info.far_center,
                       cam_info.confidence, cam_info.junction,
                       cam_info.fork, cam_info.fork_state, (int)cam_info.route_dir,   /* 岔口：本帧/阶段/选支方向 */
                       cam_info.island, cam_info.mouth_hold,                          /* 环岛：岛格数 / 本帧是否保持车道宽 */
                       cam_info.ring_aim,                                             /* 进环岔口的目标列（0 = 不 aim） */
                       cam_info.ring_zone,                                            /* 环岛区剩余帧数（0 = 还没认出环岛 / 已用完） */
                       cam_info.ring_abc,                                             /* 7 = 三点完整，已确认圆环 */
                       cam_info.ring_in,                                              /* 1 = 已拐进环（等出口岔口） */
                       cam_info.ring_exit,                                            /* 1 = 本帧判定到出口（正前方不延伸了） */
                       car_control_state_name(cam_control.state),
                       (int)cam_control.speed_target, cam_control.pwm_l, cam_control.pwm_r, cam_control.servo_us,
                       (unsigned)cam_control.start_cnt,
                       (unsigned)cam_stop_cnt, car_control_state_name(cam_stop_why),
                       (unsigned)cam_stop_age, (unsigned)cam_age_max,
                       (unsigned)cam_skip_cnt, (unsigned)cam_yield_cnt);   /* 跳帧：丢弃过期帧 / 让位次数 */
                cam_age_max = 0;                                /* 每个遥测周期重新统计最大帧龄 */
#else
                printf("th:%u e:%d bend:%d q:%u junction:%u ctl:%s v:%d/%d target:%d pwm:%u/%u us:%u\r\n",
                       cam_info.threshold, cam_info.err_norm, cam_info.bend_norm,
                       cam_info.confidence, cam_info.junction, car_control_state_name(cam_control.state),
                       (int)cam_control.speed_l, (int)cam_control.speed_r, (int)cam_control.speed_target,
                       cam_control.pwm_l, cam_control.pwm_r, cam_control.servo_us);
                printf("ring:%s dir:%d yaw:%d lap:%u imu:%u\r\n",
                       car_ring_state_name(cam_control.ring.state), cam_control.ring.direction,
                       (int)cam_control.ring.yaw_deg, cam_control.ring.completed, cam_control.ring.imu_ready);
#endif
#if CAR_FINISH_ENABLE
                printf("finish:%s q:%u/%u f:%u r:%u y:%u p:%u age:%lu phase:%u\r\n",
                       car_finish_gate_name(cam_finish.gate), (unsigned)cam_finish.on_frames,
                       (unsigned)CAR_FINISH_ON_FRAMES, (unsigned)cam_finish_obs.visible,
                       (unsigned)cam_finish_obs.ready, (unsigned)cam_finish_obs.y,
                       (unsigned)cam_finish_obs.path, (unsigned long)cam_finish_age_ms,
                       (unsigned)cam_finish.phase);
                if(cam_finish.gate==CAR_FINISH_GATE_PRE || cam_finish.gate==CAR_FINISH_GATE_DUP ||
                   cam_finish.gate==CAR_FINISH_GATE_BACK) {
                    printf("finish_time cap:%lu last:%lu start:%lu\r\n", (unsigned long)frame_ms,
                           (unsigned long)cam_finish.frame_ms, (unsigned long)cam_finish.start_ms);
                }
#endif
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
                /* 陀螺仪：ok = 标定过没；yaw = 本拍 Z 轴角速度（度/秒，右转为正）。
                 * 车静止时 yaw 应在 ±1 附近；用手快速左右转车，yaw 要跟着正负跳。 */
                printf("imu:%s ok:%u yaw:%d dps\r\n", CAR_IMU_DEV_NAME,
                       (unsigned)car_board_imu_ok(), (int)car_board_imu_yaw_dps());
#endif
#if CAR_SKELETON_ENABLE
                /* 火烧法数据：ok / 轮数 / 骨架像素 / 耗时 / 骨架中线偏差 / 三条采样行的骨架列。
                 * err_norm 和上面 VISION 行的 N（灰度中线偏差）是同一口径，两个数相减就是两种算法的差。 */
                printf("skel: ok:%d r:%u px:%u ms:%u th:%u err_norm:%d c:%u/%u/%u fork:%u req:%u busy:%u runs:%u stuck:%u f:%u\r\n",
                       (int)car_skel_view.ok, (unsigned)car_skel_view.rounds, (unsigned)car_skel_view.px,
                       (unsigned)car_skel_view.ms, (unsigned)car_skel_view.th_used,
                       (int)car_skel_view.err_norm,
                       (unsigned)car_skel_view.near_center, (unsigned)car_skel_view.mid_center,
                       (unsigned)car_skel_view.far_center,
                       (unsigned)car_skel_view.fork_rows,
                       (unsigned)car_skel_ipc.req, (unsigned)car_skel_ipc.busy,
                       (unsigned)car_skel_ipc.runs, (unsigned)cam_skel_stuck,
                       (unsigned)cam_skel_fb);
#endif
            }
        }
    }
}
#pragma section all restore
// **************************** 代码区域 ****************************
