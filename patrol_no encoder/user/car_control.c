/*********************************************************************************************************************
* 文件名            car_control.c
* 说明              总调度：连接图像、弯道、圆环、PID 模块，并统一执行启停和故障保护
* 普通弯道见 car_turn.c；圆环流程见 car_ring.c；本文件保留定时输出和停车条件。
********************************************************************************************************************/
/*********************************************************************************************************************
* TC264 智能车 —— 控制总调度  car_control.c
*
* 图像线程只更新目标；10 ms 定时线程平滑输出，两者通过 car_board.c 的中断保护共享状态。
* 每帧：记录采集时间 -> 累计有效帧 -> 计算转向和速度计划。
* 每拍：检查状态/超时 -> 平滑目标 -> 按舵角分配左右轮 -> 开环 PWM 或编码器 PI。
* 新鲜图像丢线时保持上一输出；相机超时、按键和其他已启用故障仍执行停车。
********************************************************************************************************************/
#include "car_control.h"
#include "car_turn.h"
#include <string.h>
#pragma section all "cpu0_dsram"
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把数值夹在给定的上下限之间
// 参数说明     x：输入值；lo/hi：下限/上限
// 返回参数     限幅后的浮点值
//-------------------------------------------------------------------------------------------------------------------
static float clamp(float x,float lo,float hi) { return x<lo?lo:(x>hi?hi:x); }
#if !CAR_VISION_ONLY
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     取浮点数的绝对值
// 参数说明     x：带符号输入
// 返回参数     非负幅值
// 逻辑说明     仅传统编码器模式用于判断轮速是否接近零。
//-------------------------------------------------------------------------------------------------------------------
static float magnitude(float x) { return x<0 ? -x : x; }
#else
/* 差速与左右轮修正之后分别限幅，不能通过修正系数绕过电机输出上限。 */
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     每拍将单轮占空比向目标靠近，同时限制增减速度
// 参数说明     previous：上一拍 PWM
// 参数说明     target：本拍目标，标度为 0~10000 对应 0~100%
// 返回参数     本拍允许输出的 PWM 数值
// 逻辑说明     先限目标，再限变化量，最后再次限输出；本函数只做平滑，起步加力在 tick 的 kick 窗口里。
//-------------------------------------------------------------------------------------------------------------------
static uint16 open_pwm_step(uint16 previous,float target)
{
    float limit=(float)(CAR_OPEN_PWM_LIMIT<CAR_MOTOR_LIMIT ? CAR_OPEN_PWM_LIMIT : CAR_MOTOR_LIMIT);   /* 显式转换：清 ctc W560 */
    target=clamp(target,0,limit);
    return (uint16)clamp(previous+clamp(target-previous,
                         -CAR_OPEN_PWM_DECEL,CAR_OPEN_PWM_ACCEL),0,limit);
}
#endif
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计数器加一，到 255 后保持不变
// 参数说明     x：当前计数
// 返回参数     饱和后的计数
// 逻辑说明     避免连续有效/无效帧计数溢出后突然变成 0。
//-------------------------------------------------------------------------------------------------------------------
static uint8 increment(uint8 x) { return x<255 ? x+1 : x; }
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置停车原因，清零电机目标与输出，复位控制历史
// 参数说明     c：控制器状态
// 参数说明     reason：CAR_STOPPED 或 CAR_FAULT_xxx
// 返回参数     无
// 逻辑说明     清除连续好帧计数，重启必须重新收集；舵机保留当前位置。
// 逻辑说明     本层只改数值，硬件写出由 car_board.c 完成。
//-------------------------------------------------------------------------------------------------------------------
void car_control_stop(car_control *c, uint8 reason)
{
    /* 黑带停车原因保持到下一次人工成功启动；急停仍执行下面的零输出。 */
    if(c->state==CAR_FAULT_FINISH) reason=CAR_FAULT_FINISH;
    c->state=reason; c->pwm_l=c->pwm_r=0;
    c->speed_plan=0;
    c->visual_ring_phase=CAR_RING_LINE; c->ring_direction=0; c->ring_hold_us=0;
    c->ring_c_clear=c->ring_c_seen=c->ring_exit_clear=0;
    c->kick_until_ms=0; /* 停车同时结束起步加力窗口。 */
    c->good_frames=0;
    car_pid_pi_reset(&c->speed_pi_l); car_pid_pi_reset(&c->speed_pi_r);
    c->speed_target=0; c->target_l=c->target_r=0;
    c->stall_l_ms=c->stall_r_ms=0; car_pid_pd_reset(&c->steering);
    /* 故障时保持舵角；车辆还有惯性，突然回中可能使行驶方向突变。 */
    c->steer_target=c->servo_us;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     清空控制器状态，把舵机目标及当前值设到中位
// 参数说明     c：待初始化的控制器
// 返回参数     无
// 逻辑说明     零值状态是 CAR_STOPPED；圆环和 PID 历史也一起初始化。
//-------------------------------------------------------------------------------------------------------------------
void car_control_init(car_control *c)
{
    memset(c,0,sizeof(*c));
    car_ring_init(&c->ring);
    c->servo_us=CAR_SERVO_MID_US; c->steer_target=CAR_SERVO_MID_US;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     查询运行时的圆环选支方向
// 参数说明     c：控制器，只读
// 返回参数     -1 = 左；+1 = 右；0 = 不指定支路；CAR_ROUTE_STRAIGHT = 出口直道
// 逻辑说明     纯视觉环内请求入口侧，C 确认后请求出口直道；传统模式沿用 car_ring。
//-------------------------------------------------------------------------------------------------------------------
int16 car_control_route(const car_control *c)
{
#if CAR_VISION_ONLY && CAR_IMG_MODE == CAR_IMG_MODE_SINGLE
    if(c->state==CAR_RUNNING && (c->visual_ring_phase==CAR_RING_CENTER || c->visual_ring_phase==CAR_RING_EXIT_LINE))
        return CAR_ROUTE_STRAIGHT;
    if(c->state==CAR_RUNNING && (c->visual_ring_phase==CAR_RING_LEAVE_C || c->visual_ring_phase==CAR_RING_WAIT_C))
        return c->ring_direction;
#endif
    return c->state==CAR_RUNNING ? car_ring_route(&c->ring) : 0;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     向圆环模块传递已校正的角速度，必要时记录 IMU 故障
// 参数说明     c：控制器
// 参数说明     yaw_dps：右转为正的角速度，度/秒；valid：采样有效标志；now：当前 ms
// 返回参数     无
// 逻辑说明     纯视觉模式直接忽略输入；传统模式下运行中的有效性异常可触发 IMU 停车。
//-------------------------------------------------------------------------------------------------------------------
void car_control_motion(car_control *c,float yaw_dps,uint8 valid,uint32 now)
{
#if CAR_VISION_ONLY
    (void)c; (void)yaw_dps; (void)valid; (void)now;
#else
    uint8 ok=car_ring_motion(&c->ring,yaw_dps,valid,c->state==CAR_RUNNING,now);
    if(!ok && CAR_RING_ENABLE && c->state==CAR_RUNNING)
        car_control_stop(c,CAR_FAULT_IMU);
#endif
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     每个新时间戳的图像更新一次目标和启动计数
// 参数说明     c：控制器
// 参数说明     v：本帧识别结果；time：完整帧采集完成时刻，ms
// 返回参数     无
// 逻辑说明     重复时间戳跳过，避免同一帧重复计算微分；有效且非岔路才累计好帧。
// 逻辑说明     停车时只积累启动依据；运行时由弯道模块计算目标。
// 逻辑说明     无效/未解决的岔路将 speed_plan 置 0，定时层据此保持上一输出，并非停车命令。
//-------------------------------------------------------------------------------------------------------------------
#if CAR_VISION_ONLY && CAR_IMG_MODE == CAR_IMG_MODE_SINGLE
/* 出口中线必须是本帧直道选路得到的近/中 REAL 点；缺测不能用旧方向代替。
 * slope 返回两个五行窗口均值之差的绝对值，单位为原图像素。 */
static uint8 control_exit_centers(const car_image_info_struct *v,int *slope)
{
    int band,n,row,sum,count,centers[2];
    if(v->route_dir!=CAR_ROUTE_STRAIGHT || !v->ring_road_ready) return 0;
    for(band=0;band<2;band++) {
        row=band ? CAR_IMG_ROW_MID : CAR_IMG_ROW_NEAR; sum=0; count=0;
        for(n=row-2;n<=row+2;n++) {
            if(v->row_flag[n]==CAR_ROW_FLAG_REAL) { sum+=v->center[n]; count++; }
        }
        if(count<3) return 0;
        centers[band]=sum/count;
    }
    *slope=centers[0]-centers[1]; if(*slope<0) *slope=-*slope;
    return 1;
}
#endif

void car_control_vision(car_control *c,const car_image_info_struct *v,uint32 time)
{
    uint32 elapsed=time-c->frame_ms;
    car_turn_output turn;
    if(c->seen_frame && elapsed==0) return; /* 同一帧不重复计算微分。 */
    if(elapsed>CAR_FRAME_TIMEOUT_MS) c->good_frames=0;
    c->seen_frame=1; c->frame_ms=time;
    c->junction_frames=v->junction ? increment(c->junction_frames) : 0;
    c->bad_frames=v->valid ? 0 : increment(c->bad_frames);
    c->good_frames=(v->valid && !v->junction) ? increment(c->good_frames) : 0;
    if(c->state!=CAR_RUNNING) return;
    if(car_ring_vision(&c->ring,v,c->junction_frames,time))
        car_pid_pd_reset(&c->steering);
    /* 已完成选支时清除连续岔路计数，供传统圆环阶段继续推进。 */
    if(v->junction && v->route_used && car_control_route(c)) c->junction_frames=0;
    if(!v->valid || (v->junction && !(v->route_used && car_control_route(c)))) {
        /* 当前帧不提供可靠目标，交给定时层保持上一电机和舵机输出。 */
        c->ring_c_clear=c->ring_c_seen=c->ring_exit_clear=0;
        c->speed_plan=0; car_pid_pd_reset(&c->steering); return;
    }
    turn=car_turn_plan(&c->steering,v,elapsed);
#if CAR_VISION_ONLY && CAR_IMG_MODE == CAR_IMG_MODE_SINGLE
    /* 只有可靠近端白路才能推进识别；丢线不能被当作 C 已离开。 */
    if(!v->ring_road_ready || elapsed>CAR_FRAME_TIMEOUT_MS) {
        c->ring_c_clear=c->ring_c_seen=c->ring_exit_clear=0;
    } else if(turn.speed>0) {
        /* C 在画面约 1/8、7/8 均可出环，不附加 x 接近中心的门槛。 */
        uint8 has_c=(uint8)((v->ring_abc & 4u)!=0);
        int exit_slope=0;
        switch(c->visual_ring_phase) {
        case CAR_RING_LINE:
            if(v->ring_in && v->ring_aim && v->ring_aim!=CAR_IMG_CENTER) {
                c->ring_direction=v->ring_aim<CAR_IMG_CENTER ? -1 : 1;
                c->ring_hold_us=CAR_RING_HOLD_US; /* 环内固定配置脉宽，不沿用入环前舵角。 */
                c->visual_ring_phase=CAR_RING_LEAVE_C;
                c->ring_c_clear=c->ring_c_seen=c->ring_exit_clear=0;
            }
            break;
        case CAR_RING_LEAVE_C:
            c->ring_c_clear=has_c ? 0 : increment(c->ring_c_clear);
            if(c->ring_c_clear>=CAR_RING_C_CLEAR_FRAMES) c->visual_ring_phase=CAR_RING_WAIT_C;
            break;
        case CAR_RING_WAIT_C:
            c->ring_c_seen=has_c ? increment(c->ring_c_seen) : 0;
            if(c->ring_c_seen>=CAR_RING_C_CONFIRM_FRAMES) {
                c->visual_ring_phase=CAR_RING_CENTER; c->ring_direction=0; c->ring_exit_clear=0;
                car_pid_pd_reset(&c->steering);
            }
            break;
        case CAR_RING_CENTER:
            /* C 确认帧仍是环内选路；等待下一帧明确提供出口直道中线后接管。 */
            if(control_exit_centers(v,&exit_slope)) {
                c->visual_ring_phase=CAR_RING_EXIT_LINE; c->ring_exit_clear=0;
                car_pid_pd_reset(&c->steering);
                turn=car_turn_plan(&c->steering,v,elapsed);
            }
            break;
        case CAR_RING_EXIT_LINE:
        {
            int row;
            uint8 branched=v->fork;
            /* 出口分支尚在时持续锁定直支路；短分支也不能被 fork 行数门槛漏过。 */
            for(row=0;row<CAR_IMG_SCAN_ROWS;row++) if(v->cand_cnt[row]>1) branched=1;
            if(control_exit_centers(v,&exit_slope) && !branched && !has_c && !v->ring_in &&
               exit_slope<=CAR_RING_EXIT_SLOPE_PX) c->ring_exit_clear=increment(c->ring_exit_clear);
            else c->ring_exit_clear=0;
            if(c->ring_exit_clear>=CAR_RING_EXIT_STABLE_FRAMES) {
                c->visual_ring_phase=CAR_RING_REARM; c->ring_c_clear=0;
            }
            break;
        }
        case CAR_RING_REARM:
            c->ring_c_clear=v->ring_in ? 0 : increment(c->ring_c_clear);
            if(c->ring_c_clear>=CAR_RING_C_CLEAR_FRAMES) c->visual_ring_phase=CAR_RING_LINE;
            break;
        default: break;
        }
    } else { c->ring_c_clear=c->ring_c_seen=c->ring_exit_clear=0; }
    if(c->visual_ring_phase==CAR_RING_LEAVE_C || c->visual_ring_phase==CAR_RING_WAIT_C) {
        /* 持续保持环内固定脉宽，中线/入口目标变化均不改变此目标。 */
        turn.steer_us=c->ring_hold_us;
        /* 环内使用独立基础 PWM；无有效目标仍保持原策略，退出后恢复普通规划。 */
        if(turn.speed>0) turn.speed=(float)CAR_OPEN_PWM_RING;
        car_pid_pd_reset(&c->steering);
    } else if(c->visual_ring_phase==CAR_RING_EXIT_LINE) {
        int exit_slope=0;
        if(!control_exit_centers(v,&exit_slope) || elapsed>CAR_FRAME_TIMEOUT_MS) {
            turn.speed=0; c->ring_exit_clear=0; car_pid_pd_reset(&c->steering);
        }
    } else if(c->visual_ring_phase==CAR_RING_CENTER && turn.speed>0) {
        turn.steer_us=CAR_SERVO_MID_US;
        car_pid_pd_reset(&c->steering);
    }
#endif
    c->steer_target=turn.steer_us;
    c->speed_plan=car_ring_limit_speed(&c->ring,turn.speed);
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     检查图像时效、连续好帧数和已启用的圆环准备状态
// 参数说明     c：控制器；now：当前时刻，ms
// 返回参数     1 = 通过并进入 CAR_RUNNING；0 = 拒绝启动
// 逻辑说明     成功后先清历史，等待下一帧有效图像给出行驶目标。
//-------------------------------------------------------------------------------------------------------------------
uint8 car_control_start(car_control *c,uint32 now)
{
    if(!c->seen_frame || now-c->frame_ms>CAR_FRAME_TIMEOUT_MS ||
       c->good_frames<CAR_START_GOOD_FRAMES) return 0;
    if(!car_ring_ready(&c->ring,now)) return 0;
    car_control_stop(c,CAR_STOPPED);
    c->state=CAR_RUNNING; c->speed_plan=0; /* 等下一帧有效图像再产生目标。 */
    c->speed_l=c->speed_r=0;
    /* 起步加力窗口：静摩擦必须靠一瞬间的大占空比顶开，之后才按目标巡航。 */
#if CAR_OPEN_PWM_KICK_ENABLE
    c->kick_until_ms=now+CAR_OPEN_PWM_KICK_MS;
#else
    c->kick_until_ms=0;                                     /* 二段加速已关闭：不进入加力窗口 */
#endif
    if(c->start_cnt<0xFFFF) c->start_cnt ++;                     // 串口遥测里能看到；突然变快时先看这个数
    car_ring_restart(&c->ring);
    c->bad_frames=c->junction_frames=0;
    return 1;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     10 ms 控制计算：故障检查、舵机限速和电机输出规划
// 参数说明     c：控制器
// 参数说明     left/right：本周期编码器计数，纯视觉模式忽略；now：当前 ms
// 返回参数     无；更新 c 中的 servo_us 和 pwm_l/pwm_r
// 逻辑说明     图像超时检查早于丢线保持分支。CAR_FRAME_TIMEOUT_STOP=0（默认）时超时不停车，
//              保持上一拍的舵量和占空比继续跑；置 1 才恢复"持续没有新帧就锁停"。
// 逻辑说明     speed_plan<=0 只保持现有输出；正目标先限加减速，再按舵角差速。
// 逻辑说明     纯视觉输出开环 PWM；传统模式才执行速度 PI 与堵转检测。
//-------------------------------------------------------------------------------------------------------------------
void car_control_tick(car_control *c,int32 left,int32 right,uint32 now)
{
    float step;
    car_ring_check_result ring_check;
    uint8 kicking; /* 1 = 处于起步加力窗口（仅纯视觉模式会被置 1） */
    if(c->state!=CAR_RUNNING) { c->pwm_l=c->pwm_r=0; return; }
    ring_check=car_ring_check(&c->ring,now);
    if(ring_check!=CAR_RING_CHECK_OK) {
        car_control_stop(c,ring_check==CAR_RING_CHECK_IMU ? CAR_FAULT_IMU : CAR_FAULT_RING);
        return;
    }
    if(now-c->frame_ms>CAR_FRAME_TIMEOUT_MS) {
#if CAR_FRAME_TIMEOUT_STOP
        car_control_stop(c,CAR_FAULT_IMAGE); return;                    /* 老行为：超时即锁存停车、PWM 归零 */
#else
#if (CAR_FRAME_BLIND_STOP_MS > 0)
        if(now-c->frame_ms>(uint32)CAR_FRAME_BLIND_STOP_MS)             /* 可选保险：盲开这么久还没帧才停 */
        {
            car_control_stop(c,CAR_FAULT_IMAGE); return;
        }
#endif
        /* 帧超时不再停车：这一拍什么都不改，servo_us / pwm_l / pwm_r 保持上一拍的值继续输出。
         * 堵转计数清零，免得新帧回来的第一拍被当成堵转（传统模式才有用）。 */
        c->stall_l_ms=c->stall_r_ms=0;
        return;
#endif
    }
#if !CAR_VISION_ONLY
    if(left< -5 || right< -5 || left>CAR_ENC_MAX_PER_TICK || right>CAR_ENC_MAX_PER_TICK) {
        car_control_stop(c,CAR_FAULT_ENCODER); return;
    }
    c->speed_l+=CAR_SPEED_FILTER*(left-c->speed_l);
    c->speed_r+=CAR_SPEED_FILTER*(right-c->speed_r);
#else
    (void)left; (void)right; /* 当前模式不使用编码器信号。 */
    c->speed_l=c->speed_r=0; /* 速度未知，置 0 仅作占位；遥测显示 NA。 */
#endif
    if(c->speed_plan<=0) {
        /* 相机仍出帧但识别异常时，保持最近一次电机和舵机输出。 */
        car_pid_pi_reset(&c->speed_pi_l); car_pid_pi_reset(&c->speed_pi_r);
        c->stall_l_ms=c->stall_r_ms=0; return;
    }
    kicking=0;
#if CAR_VISION_ONLY && CAR_OPEN_PWM_KICK_ENABLE
    kicking=(int32)(c->kick_until_ms-now)>0; /* 无符号差转有符号，兼容 ms 计数回绕。 */
#endif
    if(kicking) {
        /* 加力窗口内跳过目标爬坡，直接采用图像给出的巡航目标。 */
        c->speed_target=c->speed_plan;
    } else {
        step=clamp(c->speed_plan-c->speed_target,-CAR_SPEED_DECEL,CAR_SPEED_ACCEL);
        c->speed_target+=step;
    }
    step=clamp(c->steer_target-c->servo_us,-CAR_SERVO_SLEW_US,CAR_SERVO_SLEW_US);
    c->servo_us=(uint16)clamp(c->servo_us+step,CAR_SERVO_MIN_US,CAR_SERVO_MAX_US);
    car_turn_wheel_targets(c->servo_us,c->speed_target,&c->target_l,&c->target_r);
#if CAR_VISION_ONLY
    if(kicking) {
        /* 起步加力：两轮同给 KICK 占空比顶开静摩擦；窗口结束后 open_pwm_step 按目标平滑回落。 */
        c->pwm_l=c->pwm_r=CAR_OPEN_PWM_KICK;
    } else {
        c->pwm_l=open_pwm_step(c->pwm_l,c->target_l*CAR_OPEN_PWM_TRIM_L);
        c->pwm_r=open_pwm_step(c->pwm_r,c->target_r*CAR_OPEN_PWM_TRIM_R);
    }
#else
    c->pwm_l=car_pid_speed_step(&c->speed_pi_l,c->target_l,c->speed_l,CAR_SPEED_KP_L,CAR_SPEED_KI_L);
    c->pwm_r=car_pid_speed_step(&c->speed_pi_r,c->target_r,c->speed_r,CAR_SPEED_KP_R,CAR_SPEED_KI_R);
    c->stall_l_ms=(c->pwm_l>=CAR_STALL_PWM && magnitude(c->speed_l)<1) ? c->stall_l_ms+CAR_CONTROL_MS : 0;
    c->stall_r_ms=(c->pwm_r>=CAR_STALL_PWM && magnitude(c->speed_r)<1) ? c->stall_r_ms+CAR_CONTROL_MS : 0;
    if(c->stall_l_ms>=CAR_STALL_MS || c->stall_r_ms>=CAR_STALL_MS)
        car_control_stop(c,CAR_FAULT_STALL);
#endif
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把控制状态转换成屏幕和串口使用的短文本
// 参数说明     state：car_control_state 枚举值
// 返回参数     只读字符串，如 RUN、IMG STOP、ESTOP
// 逻辑说明     FORK STOP 是保留状态名；当前巡线异常不会进入该停车状态。
//-------------------------------------------------------------------------------------------------------------------
const char *car_control_state_name(uint8 state)
{
    switch(state) {
    case CAR_STOPPED:return "STOP";
    case CAR_RUNNING:return "RUN";
    case CAR_FAULT_IMAGE:return "IMG STOP";
    case CAR_FAULT_JUNCTION:return "FORK STOP";
    case CAR_FAULT_ENCODER:return "ENC STOP";
    case CAR_FAULT_STALL:return "STALL";
    case CAR_FAULT_ESTOP:return "ESTOP";
    case CAR_FAULT_IMU:return "IMU STOP";
    case CAR_FAULT_RING:return "RING STOP";
    case CAR_FAULT_FINISH:return "BLACK STOP";
    default:return "KEY STOP";
    }
}
#pragma section all restore
