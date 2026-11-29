/*********************************************************************************************************************
* 色带终点模块：基于用户提供的 2026-race-team-13 起终点条纹模块改造。
* 每行局部分位阈值找白路参照 -> 原始灰度差找横向整块色带 -> 连续三帧 -> 首次确认即停车。
* 不再要求五段黑白交替，也不将第一次识别当作起点；不设置第100行或启动1.5s屏蔽。
* 模块不访问硬件；主循环调用既有 car_board_stop_reason，控制器/PIT 保持零输出及停车锁存。
********************************************************************************************************************/
#ifndef CAR_FINISH_H
#define CAR_FINISH_H
#include "zf_common_headfile.h"
#include "car_config.h"
#ifndef CAR_FINISH_ENABLE
#define CAR_FINISH_ENABLE          1
#endif
#ifndef CAR_FINISH_DRY_RUN
#define CAR_FINISH_DRY_RUN         0       /* 1=只报告，不触发停车 */
#endif
#define CAR_FINISH_Y_MIN           12      /* 图像行，0远端、119车头 */
#define CAR_FINISH_Y_MAX           (MT9V03X_H-1)
#define CAR_FINISH_ROW_STEP        1
#define CAR_FINISH_MIN_CONTRAST    40      /* 原代码10%/90%分位差下限；也是色带与白路的最小灰度差 */
#define CAR_FINISH_MIN_ROWS        4       /* 至少4个连续像素行，拒绝单行细缝 */
#define CAR_FINISH_ROAD_MIN_W      12      /* 含画面中心的参照白路最小宽度，像素 */
#define CAR_FINISH_BAND_COVER       70      /* 每行同向大亮度差至少覆盖预计路宽的70% */
#define CAR_FINISH_BAND_MAX_ROWS    70      /* 完整色带及底部色带的纵向搜索范围；顶部截断不按完整厚度限制 */
#define CAR_FINISH_BAND_EDGE_SEARCH 4       /* 斜带边缘允许少量过渡行 */
#define CAR_FINISH_ON_FRAMES        3       /* 沿用提供代码：连续3个新鲜帧确认 */
#define CAR_FINISH_OFF_FRAMES       5       /* 确认后连续5帧消失进入DONE，不自动恢复行驶 */
#define CAR_FINISH_FRAME_MS         150     /* 帧龄及相邻采集间隔上限，ms */
#if CAR_FINISH_Y_MIN < 1 || CAR_FINISH_Y_MAX >= MT9V03X_H || CAR_FINISH_ROW_STEP < 1
#error "Invalid finish scan range"
#endif
#if CAR_FINISH_MIN_CONTRAST < 1 || CAR_FINISH_MIN_CONTRAST > 255 || CAR_FINISH_MIN_ROWS < 2 || \
    CAR_FINISH_BAND_MAX_ROWS < CAR_FINISH_MIN_ROWS || CAR_FINISH_BAND_MAX_ROWS >= MT9V03X_H || \
    CAR_FINISH_BAND_COVER < 1 || CAR_FINISH_BAND_COVER > 100 || CAR_FINISH_ROAD_MIN_W < 3 || \
    CAR_FINISH_BAND_EDGE_SEARCH < 0 || CAR_FINISH_BAND_EDGE_SEARCH >= MT9V03X_H
#error "Invalid finish contrast band parameters"
#endif
/* 用户选择首次色带即终点；删除源模块的 START/ARMED 第二次触发流程和反向PWM。 */
typedef enum { CAR_FINISH_WAIT, CAR_FINISH_BRAKE, CAR_FINISH_DONE } car_finish_phase;
/* 诊断短名用于区分单帧F/R命中与实际多帧确认，最长5字符。 */
typedef enum {
    CAR_FINISH_GATE_WAIT, CAR_FINISH_GATE_COUNT, CAR_FINISH_GATE_PRE,
    CAR_FINISH_GATE_DUP, CAR_FINISH_GATE_BACK,
    CAR_FINISH_GATE_GAP, CAR_FINISH_GATE_STALE, CAR_FINISH_GATE_IDLE,
    CAR_FINISH_GATE_STOP, CAR_FINISH_GATE_HOLD, CAR_FINISH_GATE_OFF, CAR_FINISH_GATE_DRY
} car_finish_gate;
typedef struct {
    uint8 visible, rows, left, right, y;    /* 当前色带、连续像素行数及原图坐标 */
    uint8 cut_pct;                         /* 灰度差占255的百分比，诊断用 */
    uint8 path;                            /* 1=完整色带；2=近边出底部；3=远边出顶部 */
    uint8 ready;                           /* 与visible相同，兼容主循环；不再有第100行门 */
} car_finish_observation;
typedef struct {
    uint8 phase, on_frames, off_frames, seen, visible, gate;
    uint32 frame_ms, start_ms;             /* 原始采集时间/本次成功启动时间，ms */
} car_finish_state;
/* 只读188x120灰度快照；独立于巡线有效性、全局TH及WHITE_MAX。 */
void car_finish_detect(const uint8 *gray, car_finish_observation *out);
/* 成功启动时清空本次终点状态；now为启动时刻，允许0。 */
void car_finish_reset(car_finish_state *s, uint32 now);
/* 沿用源模块新时间戳/断帧/连续帧规则；首次进入BRAKE返回1，供现有主循环停车。 */
uint8 car_finish_update(car_finish_state *s, uint8 visible, uint32 capture_ms);
/* PRE=启动前旧帧，DUP=重复时间戳，BACK=采集时间倒退；返回诊断短名：WAIT/COUNT/PRE/DUP/BACK/GAP/STALE/IDLE/STOP/HOLD/OFF/DRY；未知值为ERR。 */
const char *car_finish_gate_name(uint8 gate);
#endif
