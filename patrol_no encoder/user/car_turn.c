/*********************************************************************************************************************
* 文件名            car_turn.c
* 说明              普通弯道处理：沿中线转向，按偏差和弯曲程度减速，按舵角分配差速
* 左右弯统一使用带符号的图像偏差；当前模块不新增直角弯或掉头识别。
********************************************************************************************************************/
/*********************************************************************************************************************
* TC264 智能车 —— 直道与普通弯道规划  car_turn.c
*
* 输入图像的带符号偏差、弯曲程度和可信度，输出舵机目标及基础行驶目标。
* 转向由 PD 算；偏差或弯曲越大，基础目标越接近弯道值；可信度不足时受谨慎值限制。
* 再根据已平滑的舵角分配左右轮目标：向右转时左轮更快，向左转时右轮更快。
* 这里不实现特殊直角、掉头或岔路识别，当前纯视觉目标单位为占空比数值。
********************************************************************************************************************/
#include "car_turn.h"
#pragma section all "cpu0_dsram"
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将浮点数限制在上下界内
// 参数说明     x：输入；lo/hi：边界
// 返回参数     限幅后的值
//-------------------------------------------------------------------------------------------------------------------
static float clamp(float x,float lo,float hi) { return x<lo?lo:(x>hi?hi:x); }
#if CAR_TURN_SPEED_PLAN && !CAR_TURN_SPEED_BEND_ONLY
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     取偏差的绝对值
// 参数说明     x：带符号数值
// 返回参数     非负幅值
// 逻辑说明     减速量只看弯曲大小，转向仍保留左右符号；恒定速度模式下不需要，整段编掉。
//-------------------------------------------------------------------------------------------------------------------
static float magnitude(float x) { return x<0 ? -x : x; }
#endif

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     根据当前图像计算舵机目标与基础行驶目标
// 参数说明     steering：PD 跨帧历史
// 参数说明     v：有效图像结果；elapsed_ms：相邻帧采集时间差，ms
// 返回参数     steer_us：舵机目标 us；speed：当前模式下的基础目标
// 逻辑说明     severity 将偏差大小与弯曲程度合成 0~1，再在直道值和弯道值之间插值。
//-------------------------------------------------------------------------------------------------------------------
#if CAR_VISION_ONLY && CAR_IMG_MODE == CAR_IMG_MODE_SINGLE
/* Average only REAL green center points in a short near or mid window. */
static uint8 turn_center_band(const car_image_info_struct *v,int row,float *center)
{
    int i,count=0,sum=0;
    for(i=row-2;i<=row+2;i++) {
        if(i>=0 && i<CAR_IMG_SCAN_ROWS && v->row_flag[i]==CAR_ROW_FLAG_REAL) {
            sum+=(int)v->center[i]; count++;
        }
    }
    if(count<3) return 0;
    *center=(float)sum/(float)count;
    return 1;
}

/* 上一次"有近/中信息"时的转向目标，以及连续拿不到信息的帧数（见 car_config.h CAR_TURN_HOLD_LAST）。 */
static int16 turn_last_error = 0;
static uint8 turn_lost_hold  = 0;

/* Build the local centerline target used by the steering PD. */
static uint8 turn_local_error(const car_image_info_struct *v,int16 *error)
{
    float near_center=0,mid_center=0,target;
    uint8 near_ok=turn_center_band(v,CAR_IMG_ROW_NEAR,&near_center);
    uint8 mid_ok=turn_center_band(v,CAR_IMG_ROW_MID,&mid_center);
    int i,distance,best=-1,best_distance=CAR_IMG_SCAN_ROWS;
    (void)i; (void)distance; (void)best; (void)best_distance;
    if(near_ok && mid_ok) {
        target=(CAR_STEER_NEAR_WEIGHT*near_center+CAR_STEER_MID_WEIGHT*mid_center)/
               (CAR_STEER_NEAR_WEIGHT+CAR_STEER_MID_WEIGHT);
    } else if(near_ok || mid_ok) {
        target=near_ok ? near_center : mid_center;
    } else {
#if CAR_TURN_HOLD_LAST
        /* 车头这一片（近带 5 行 + 中带 5 行）都凑不够 3 行真测到线：说明近处根本没看清。
         * 旧逻辑会去取"离中带最近的一行"当目标 —— 那一行可能已经跑到 x=16 或 x=125，
         * 实测直接给出 -712 / +330 的满舵。这里改成沿用上一次的有效目标，
         * 连续 CAR_TURN_HOLD_FRAMES 帧都看不见才归零（直行，速度已被压到 CAUTIOUS）。 */
        /* 整帧一行真测到线的都没有（冲出赛道 / 全黑全白）：保持老行为，交回 quality=0 让上层停车。 */
        for(i=0;i<CAR_IMG_SCAN_ROWS;i++) { if(v->row_flag[i]==CAR_ROW_FLAG_REAL) { break; } }
        if(i>=CAR_IMG_SCAN_ROWS) { *error = 0; return 0; }
        if(turn_lost_hold < CAR_TURN_HOLD_FRAMES) { *error = turn_last_error; }
        else                                      { *error = 0; }
        if(turn_lost_hold < 255) { turn_lost_hold ++; }
        return 1;
#else
        for(i=0;i<CAR_IMG_SCAN_ROWS;i++) {
            distance=i-CAR_IMG_ROW_MID; if(distance<0) distance=-distance;
            if(v->row_flag[i]==CAR_ROW_FLAG_REAL && distance<best_distance) {
                best=i; best_distance=distance;
            }
        }
        if(best<0) { *error=0; return 0; }
        target=v->center[best];
#endif
    }
    *error=(int16)clamp((target-CAR_IMG_CENTER)*1000.0f/CAR_IMG_CENTER,-1000,1000);
#if CAR_TURN_HOLD_LAST
    turn_last_error = *error;
    turn_lost_hold  = 0;
#endif
    return (near_ok && mid_ok) ? 2 : 1;
}
#endif

car_turn_output car_turn_plan(car_pid_pd *steering,const car_image_info_struct *v,uint32 elapsed_ms)
{
    car_turn_output out;
    int16 steering_error_norm=v->err_norm;
#if CAR_VISION_ONLY && CAR_IMG_MODE == CAR_IMG_MODE_SINGLE
    uint8 quality=turn_local_error(v,&steering_error_norm);
    if(!quality) {
        car_pid_pd_reset(steering);
        out.steer_us=CAR_SERVO_MID_US; out.speed=0; return out;
    }
#endif
#if CAR_TURN_SPEED_PLAN
    float severity;
#endif
#if CAR_TURN_SPEED_PLAN && !CAR_TURN_SPEED_BEND_ONLY
    float e=clamp(steering_error_norm/1000.0f,-1,1);
#endif
    out.steer_us=car_pid_steering_step(steering,steering_error_norm,elapsed_ms);
#if CAR_TURN_SPEED_PLAN
#if CAR_TURN_SPEED_BEND_ONLY
    severity=clamp((float)v->bend_norm/(float)CAR_TURN_BEND_FULL,0,1);
#else
    severity=clamp(magnitude(e)*1.3f+v->bend_norm/650.0f,0,1);
#endif
    out.speed=CAR_SPEED_STRAIGHT-(CAR_SPEED_STRAIGHT-CAR_SPEED_BEND)*severity;
    if(v->confidence<65 || v->far_rows<3
#if CAR_VISION_ONLY && CAR_IMG_MODE == CAR_IMG_MODE_SINGLE
       || quality<2
#endif
       )
        out.speed=clamp(out.speed,0,CAR_SPEED_CAUTIOUS);
#else
    out.speed=CAR_SPEED_STRAIGHT;
#endif
    return out;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按当前舵角给左右驱动轮分配差速目标
// 参数说明     servo_us：已限制变化速率的舵机命令，us
// 参数说明     speed：基础目标；left/right：两个输出地址
// 返回参数     无；写入 *left、*right
// 逻辑说明     先还原实际转向符号，再将舵角归一化并乘差速比例；不在这里实施最终 PWM 限幅。
//-------------------------------------------------------------------------------------------------------------------
void car_turn_wheel_targets(uint16 servo_us,float speed,float *left,float *right)
{
    float turn=CAR_SERVO_SIGN*((float)servo_us-CAR_SERVO_MID_US);
    turn=clamp(turn/(turn<0 ? CAR_SERVO_MID_US-CAR_SERVO_MIN_US :
                    CAR_SERVO_MAX_US-CAR_SERVO_MID_US),-1,1)*CAR_TURN_SPEED_RATIO;
    *left=speed*(1+turn);
    *right=speed*(1-turn);
}
#pragma section all restore
