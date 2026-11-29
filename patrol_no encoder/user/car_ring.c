/*********************************************************************************************************************
* 文件名            car_ring.c
* 说明              圆环处理：接近入口 -> 入环 -> 环内绕行 -> 出环 -> 完成
* 图像提供岔口与弯向，IMU 提供累计转角；本模块不直接操作电机或调用停车。
********************************************************************************************************************/
/*********************************************************************************************************************
* TC264 智能车 —— 保留的 IMU 圆环状态机  car_ring.c
*
* 历史流程：接近入口 -> 入环 -> 环内绕行 -> 出环 -> 完成。
* 依赖图像提供岔路/选支信息，IMU 提供沿入环方向累计的角度。
* 当前 CAR_VISION_ONLY=1、CAR_RING_ENABLE=0，本模块不参与圆环控制。
* 当前图像模块也不检测岔路；仅打开圆环宏并不能得到完整圆环能力。
********************************************************************************************************************/
#include "car_ring.h"
#include <string.h>
#pragma section all "cpu0_dsram"
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     帧计数加一并饱和在 255
// 参数说明     x：原计数
// 返回参数     更新后的计数
//-------------------------------------------------------------------------------------------------------------------
static uint8 increment(uint8 x) { return x<255 ? x+1 : x; }

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     上电清空圆环状态和 IMU 记录
// 参数说明     r：圆环状态地址
// 返回参数     无
//-------------------------------------------------------------------------------------------------------------------
void car_ring_init(car_ring *r)
{
    memset(r,0,sizeof(*r));
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     重新进入接近入口状态，清除上一圈的阶段历史
// 参数说明     r：圆环状态地址
// 返回参数     无
// 逻辑说明     保留 IMU 有效标志及最后采样时刻；清除方向、累计角和完成标志。
//-------------------------------------------------------------------------------------------------------------------
void car_ring_restart(car_ring *r)
{
    r->state=CAR_RING_APPROACH; r->completed=0;
    r->clear_frames=r->hint_frames=0;
    r->direction=r->hint_dir=0; r->yaw_deg=0;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     判断是否正在入环、绕环或出环
// 参数说明     r：状态，只读
// 返回参数     1 = 圆环开启且处于上述阶段；0 = 普通道路或关闭
//-------------------------------------------------------------------------------------------------------------------
uint8 car_ring_active(const car_ring *r)
{
    return CAR_RING_ENABLE && r->state>=CAR_RING_ENTER && r->state<=CAR_RING_EXIT;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     检查启动/运行所需的 IMU 时效
// 参数说明     r：状态；now：当前时刻，ms
// 返回参数     1 = 可用；0 = 未准备好或采样过期
// 逻辑说明     圆环关闭时直接通过，不要求安装 IMU。
//-------------------------------------------------------------------------------------------------------------------
uint8 car_ring_ready(const car_ring *r,uint32 now)
{
    return !CAR_RING_ENABLE || (r->imu_ready && now-r->imu_ms<=CAR_IMU_TIMEOUT_MS);
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     给旧图像接口提供当前阶段的选支方向
// 参数说明     r：圆环状态
// 返回参数     -1 左、+1 右、0 不指定
// 逻辑说明     入环选入环方向，出环选反方向；当前图像适配器不会执行此请求。
//-------------------------------------------------------------------------------------------------------------------
int16 car_ring_route(const car_ring *r)
{
    if(!CAR_RING_ENABLE) return 0;
    if(r->state==CAR_RING_ENTER) return r->direction;
    if(r->state==CAR_RING_EXIT) return -r->direction;
    return 0;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     检查角速度有效性并按时间累加车身转角
// 参数说明     r：状态；yaw_dps：右转为正的角速度，度/秒
// 参数说明     valid：本次样本有效；running：车辆是否运行；now：当前 ms
// 返回参数     1 = 样本可用；0 = 数据或连续性异常
// 逻辑说明     只在运行且圆环活动阶段累计角度，并乘入环方向统一正负含义。
//-------------------------------------------------------------------------------------------------------------------
uint8 car_ring_motion(car_ring *r,float yaw_dps,uint8 valid,uint8 running,uint32 now)
{
    uint32 dt=now-r->imu_ms;
    uint8 had_sample=r->imu_ready;
    if(!valid || !(yaw_dps>=-CAR_IMU_MAX_DPS && yaw_dps<=CAR_IMU_MAX_DPS)) {
        r->imu_ready=0;
        return 0;
    }
    r->imu_ready=1; r->imu_ms=now;
    if(!CAR_RING_ENABLE || !running) return 1;
    if(!had_sample || dt>CAR_IMU_TIMEOUT_MS) return 0;
    if(car_ring_active(r))
        r->yaw_deg+=yaw_dps*r->direction*(dt/1000.0f);
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     用新图像和累计转角推进圆环阶段
// 参数说明     r：状态；v：图像结果
// 参数说明     junction_frames：连续岔路帧数；time：帧采集时刻，ms
// 返回参数     1 = 切换选支阶段，需要复位转向微分；0 = 不需要
// 逻辑说明     接近阶段积累稳定弯向；入环消除岔路后转环内；接近一圈再允许出环。
// 逻辑说明     当前圆环关闭，此函数直接返回 0。
//-------------------------------------------------------------------------------------------------------------------
uint8 car_ring_vision(car_ring *r,const car_image_info_struct *v,uint8 junction_frames,uint32 time)
{
    int16 hint;
    uint8 reset_steering=0;
    if(!CAR_RING_ENABLE) return 0;
    // 入口先确认连续的弯向提示；没有可靠提示时，不猜对称岔口的方向。
    if(r->state==CAR_RING_APPROACH) {
        if(!v->junction && v->valid) {
            hint=v->err_far-v->err_near;
            hint=hint>CAR_RING_HINT_PIXELS ? 1 : (hint< -CAR_RING_HINT_PIXELS ? -1 : 0);
            r->hint_frames=(hint && hint==r->hint_dir) ? increment(r->hint_frames) : (hint ? 1 : 0);
            r->hint_dir=hint;
        }
        if(v->junction && junction_frames>=2 && v->near_rows>=5) {
            int16 direction=CAR_RING_ENTRY_DIR;
            if(!direction && r->hint_frames>=CAR_RING_HINT_FRAMES) direction=r->hint_dir;
            if(!direction) return 0; /* 没有稳定方向提示时，不猜测对称岔口的支路。 */
            r->direction=direction; r->state=CAR_RING_ENTER;
            r->yaw_deg=0; r->clear_frames=0; r->start_ms=r->phase_ms=time;
            reset_steering=1;
        }
    // 入环后要连续看到普通道路且已有一定转角，才认为进入环内。
    } else if(r->state==CAR_RING_ENTER) {
        r->clear_frames=(v->valid && !v->junction) ? increment(r->clear_frames) : 0;
        if(r->clear_frames>=CAR_RING_CLEAR_FRAMES && r->yaw_deg>=30) {
            r->state=CAR_RING_INSIDE; r->clear_frames=0;
        }
    // 环内只在累计角度进入出口窗口时，把再次出现的岔路当成出口。
    } else if(r->state==CAR_RING_INSIDE) {
        if(v->junction && junction_frames>=2 &&
           r->yaw_deg>=CAR_RING_EXIT_MIN_DEG && r->yaw_deg<=CAR_RING_MAX_DEG) {
            r->state=CAR_RING_EXIT; r->clear_frames=0; r->phase_ms=time;
            reset_steering=1;
        }
    // 出环阶段须连续恢复普通道路，并保持至少 200 ms，才标为完成。
    } else if(r->state==CAR_RING_EXIT) {
        r->clear_frames=(v->valid && !v->junction) ? increment(r->clear_frames) : 0;
        if(r->clear_frames>=CAR_RING_CLEAR_FRAMES && time-r->phase_ms>=200) {
            r->state=CAR_RING_DONE; r->completed=1;
        }
    }
    return reset_steering;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     检查 IMU 时效及圆环时间/角度上限
// 参数说明     r：状态，只读；now：当前 ms
// 返回参数     OK = 正常；IMU = 采样异常；LIMIT = 圆环过程超限
// 逻辑说明     只报告原因，真正的故障停车由 car_control_tick 执行。
//-------------------------------------------------------------------------------------------------------------------
car_ring_check_result car_ring_check(const car_ring *r,uint32 now)
{
    if(!car_ring_ready(r,now)) return CAR_RING_CHECK_IMU;
    if(car_ring_active(r) &&
       (now-r->start_ms>CAR_RING_TIMEOUT_MS || r->yaw_deg>CAR_RING_MAX_DEG || r->yaw_deg< -30 ||
        ((r->state==CAR_RING_ENTER || r->state==CAR_RING_EXIT) &&
         now-r->phase_ms>CAR_RING_BRIDGE_MS)))
        return CAR_RING_CHECK_LIMIT;
    return CAR_RING_CHECK_OK;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     圆环活动期间限制基础行驶目标
// 参数说明     r：状态；speed：规划器给出的目标
// 返回参数     受 CAR_RING_SPEED 限制的目标，非圆环时原样返回
// 逻辑说明     圆环当前关闭；传统模式该目标单位是编码器计数/10 ms。
//-------------------------------------------------------------------------------------------------------------------
float car_ring_limit_speed(const car_ring *r,float speed)
{
    if(!car_ring_active(r)) return speed;
    return speed<0 ? 0 : (speed>CAR_RING_SPEED ? CAR_RING_SPEED : speed);
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把圆环阶段转成调试文本
// 参数说明     state：car_ring_state
// 返回参数     ROAD、ENTER、LOOP、EXIT 或 DONE
//-------------------------------------------------------------------------------------------------------------------
const char *car_ring_state_name(uint8 state)
{
    switch(state) {
    case CAR_RING_ENTER:return "ENTER";
    case CAR_RING_INSIDE:return "LOOP";
    case CAR_RING_EXIT:return "EXIT";
    case CAR_RING_DONE:return "DONE";
    default:return "ROAD";
    }
}
#pragma section all restore
