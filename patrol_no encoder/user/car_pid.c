
/*********************************************************************************************************************
* TC264 智能车 —— 转向 PD 和传统速度 PI  car_pid.c
*
* 转向：图像偏差 -> 比例项 P + 滤波微分项 D -> 舵机目标脉宽。
* 速度：目标编码器计数 - 实测计数 -> P + 有条件累加的积分 I -> 电机 PWM。
* 当前纯视觉模式只使用转向 PD；速度 PI 仅保留给编码器闭环配置。
* 本模块只算数值，不写引脚；参数和限位集中在 car_config.h。
********************************************************************************************************************/
#include "car_pid.h"
#include "car_config.h"
#pragma section all "cpu0_dsram"
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     通用浮点限幅
// 参数说明     x：待限制值；lo/hi：上下界
// 返回参数     落在 [lo,hi] 内的值
//-------------------------------------------------------------------------------------------------------------------
static float clamp(float x,float lo,float hi) { return x<lo?lo:(x>hi?hi:x); }

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     清除转向偏差和微分历史
// 参数说明     pid：PD 状态地址
// 返回参数     无
// 逻辑说明     ready 清零后，下一次输入的微分从 0 开始，避免用旧帧制造突跳。
//-------------------------------------------------------------------------------------------------------------------
void car_pid_pd_reset(car_pid_pd *pid)
{
    pid->error=0; pid->derivative=0;
    pid->e_filt=0; pid->out=0;
    pid->ready=0; pid->ready_out=0;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     清空单轮速度 PI 的积分项
// 参数说明     pid：PI 状态地址
// 返回参数     无
// 逻辑说明     停车或保持输出时调用，避免旧积分在恢复后继续推高 PWM。
//-------------------------------------------------------------------------------------------------------------------
void car_pid_pi_reset(car_pid_pi *pid) { pid->integral=0; }

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     根据图像偏差计算舵机目标脉宽
// 参数说明     pid：跨帧 PD 历史
// 参数说明     error_norm：图像归一化偏差，-1000~1000；elapsed_ms：两帧采集时间差，ms
// 返回参数     限幅后的舵机脉宽，单位 us
// 逻辑说明     先把偏差变为 -1~1，将 dt 限制到 5~150 ms；微分先低通再叠加。
// 逻辑说明     结果 = 舵机中位 + 方向符号 × (KP×偏差 + KD×微分)，最后限制机械行程。
//-------------------------------------------------------------------------------------------------------------------
float car_pid_steering_step(car_pid_pd *pid,int16 error_norm,uint32 elapsed_ms)
{
    // e 是无量纲偏差；d 是偏差每秒的变化量，因而 KD 的单位包含秒。
    float e=clamp(error_norm/1000.0f,-1,1);
    float dt=clamp(elapsed_ms/1000.0f,0.005f,0.15f);
    float d;
    float target;

    // 1. 死区：偏差很小就直接当 0，图像的单帧抖动不再传到舵机（CAR_STEER_DEADBAND=0 关闭）。
    if((e <= (float)CAR_STEER_DEADBAND / 1000.0f) && (e >= -(float)CAR_STEER_DEADBAND / 1000.0f))
        e = 0.0f;

    // 2. P 项一阶低通：滤波值 = 旧值 + (新值-旧值)/2^SHIFT，SHIFT=0 等于不滤波。
    if(pid->ready) pid->e_filt += (e-pid->e_filt) / (float)(1 << CAR_STEER_LP_SHIFT);
    else           pid->e_filt  = e;

    // 3. 微分用滤波后的偏差计算，再把变化率低通一次，抑制舵机来回抽。
    d = pid->ready ? (pid->e_filt-pid->error)/dt : 0;
    pid->derivative+=CAR_STEER_D_ALPHA*(d-pid->derivative);
    pid->error=pid->e_filt; pid->ready=1;

    // 4. PD 合成，再做一次输出低通：舵机命令本身也柔和过渡（同样 SHIFT=0 关闭）。
    target=CAR_SERVO_MID_US+CAR_SERVO_SIGN*
        (CAR_STEER_KP*pid->e_filt+CAR_STEER_KD*pid->derivative);
    if(pid->ready_out) pid->out += (target-pid->out) / (float)(1 << CAR_STEER_OUT_SHIFT);
    else             { pid->out = target; pid->ready_out = 1; }

    return clamp(pid->out,CAR_SERVO_MIN_US,CAR_SERVO_MAX_US);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     传统模式下计算单轮速度 PI 输出，并防止积分越积越大
// 参数说明     pid：单轮积分历史
// 参数说明     target/actual：目标/实测编码器计数，每 10 ms；kp/ki：比例/积分增益
// 返回参数     0~CAR_MOTOR_LIMIT 的前进 PWM 数值
// 逻辑说明     先试算积分和输出；未饱和时允许积分，饱和时只允许积分向退出饱和的方向变化。
//-------------------------------------------------------------------------------------------------------------------
uint16 car_pid_speed_step(car_pid_pi *pid,float target,float actual,float kp,float ki)
{
    float error=target-actual;
    float candidate=pid->integral+ki*(CAR_CONTROL_MS/1000.0f)*error;
    float output=kp*error+candidate;
    /* 到上下限后，只有能帮助输出回到正常范围的误差才继续积分。 */
    if((output>=0 && output<=CAR_MOTOR_LIMIT) ||
       (output>CAR_MOTOR_LIMIT && error<0) || (output<0 && error>0))
        pid->integral=clamp(candidate,-CAR_MOTOR_LIMIT,CAR_MOTOR_LIMIT);
    return (uint16)clamp(kp*error+pid->integral,0,CAR_MOTOR_LIMIT);
}
#pragma section all restore
