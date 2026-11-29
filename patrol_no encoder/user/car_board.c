/*********************************************************************************************************************
* TC264 智能车 —— 硬件适配层  car_board.c
*
* 把控制算法算出的数值接到真实引脚上，算法本身见 car_control.c。
* 调用顺序：上电 init -> 主循环 vision/start/stop -> 每 10 ms 的 PIT 调用 tick -> outputs 写 PWM。
* controller 同时被主循环和中断访问，主循环读写时短暂关中断，结束后恢复原中断状态。
* 当前纯视觉模式不读取编码器或 IMU；电机使用开环占空比，舵机使用目标脉宽。
********************************************************************************************************************/
#include "car_board.h"
#pragma section all "cpu0_dsram"
// 唯一的实际控制器状态；主循环通过 car_board_status 取快照，不能直接修改它。
static car_control controller;
// 完整 DMA 帧完成的时刻，单位 ms；由摄像头中断写入，用于判断图像是否过期。
volatile uint32 car_capture_ms;
/* 键4（P11_3）硬急停的上电自检 ------------------------------------------------ */
#if CAR_ESTOP_ENABLE
static uint16 estop_low_ticks;                                  // 上电后 P11_3 连续为低的 tick 数
static uint8  estop_usable = 1;                                 // 1 = 这颗键正常，硬急停生效
static uint8  estop_checked;                                    // 1 = 自检已结束
#endif
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
/* ---------------- 陀螺仪驱动别名层（2026-11-28） ----------------
 * 上层只调 imu_dev_xxx；换模块只改 car_config.h 的 CAR_IMU_USE_MPU6050。
 * 两个模块在拓展板上是同一排针：P20_11 SCL / P20_14 SDA / P20_12 / P20_13。 */
#if CAR_IMU_USE_MPU6050
#define imu_dev_init()              (mpu6050_init())
#define imu_dev_get_all()           (mpu6050_get_all())                 /* 0x3B 起一次读 14 字节 */
#define imu_dev_gyro_z              (mpu6050_gyro_z)
#define imu_dev_acc_x               (mpu6050_acc_x)
#define imu_dev_acc_y               (mpu6050_acc_y)
#define imu_dev_acc_z               (mpu6050_acc_z)
#define imu_dev_gyro_transition(v)  (mpu6050_gyro_transition(v))
#define imu_dev_acc_transition(v)   (mpu6050_acc_transition(v))
#else
#define imu_dev_init()              (imu660rx_init())
#define imu_dev_get_all()           do { imu660rx_get_gyro(); imu660rx_get_acc(); } while(0)
#define imu_dev_gyro_z              (imu660rx_gyro_z)
#define imu_dev_acc_x               (imu660rx_acc_x)
#define imu_dev_acc_y               (imu660rx_acc_y)
#define imu_dev_acc_z               (imu660rx_acc_z)
#define imu_dev_gyro_transition(v)  (imu660rx_gyro_transition(v))
#define imu_dev_acc_transition(v)   (imu660rx_acc_transition(v))
#endif
static float yaw_bias;
static uint8 imu_ok;
static uint8 imu_init_ret;                                      // imu_dev_init() 的返回码：0 成功 / 1 自检 / 2 地址对但 WHO_AM_I 不对
static uint8 imu_fail_reason;                                   // 0 正常 / 1 自检 / 2 采样无效 / 3 零偏过大 / 4 标定时在动 / 5 地址(ID)不对
static float imu_bias_cal;
static uint8 imu_zero_lock;                                     // 1 = 车已经开跑，零偏锁定（不再自动补）
static uint8 imu_zero_n, imu_zero_move;
static float imu_zero_acc;
static uint8 imu_scan68, imu_scan69;                            // 自检失败时 0x68 / 0x69 上读到的 WHO_AM_I（诊断用）                                      // 标定出来的零偏，dps（屏幕 / 串口诊断用）
static float imu_yaw_dps;                                       // 最近一次去零偏、按符号修正后的 Z 轴角速度
static float imu_yaw_total;                                     // 不绕 ±180 的累计转角，只给标度标定看
static float imu_yaw_deg;                                       // 上电以来累计的转角，度，右为正，-180 ~ +180 环绕
static uint32 imu_yaw_ms;                                       // 上次积分的时刻，ms；0 = 还没积过一次
static float imu_cal_buf[CAR_IMU_CAL_SAMPLES];                  // 标定样本（排序后取中位数/四分位，约 800 B）
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取一次 IMU，并检查数值是否合理
// 参数说明     yaw：输出 Z 轴角速度，单位度/秒，尚未扣除零偏
// 返回参数     1 = 样本通过检查；0 = 数值异常（没插好 / 全 0 / 超量程）
// 逻辑说明     只判"读得到、数值合理"。**不再要求加速度 Z 轴占优**：模块竖着插在 8P 排针上时
//              加速度的 z 接近 0，旧判据 z*z>norm*0.5 会把一颗完全正常的模块判成故障，
//              这正是 module_test 里能用、这里却显示 IMU FAIL 的原因之一。
//-------------------------------------------------------------------------------------------------------------------
static uint8 imu_sample(float *yaw)
{
    float x,y,z,norm;
    imu_dev_get_all();                                          /* 陀螺 + 加速度同一次采样，避免两轴错帧 */
    *yaw=imu_dev_gyro_transition(imu_dev_gyro_z);
    x=imu_dev_acc_transition(imu_dev_acc_x);
    y=imu_dev_acc_transition(imu_dev_acc_y);
    z=imu_dev_acc_transition(imu_dev_acc_z); norm=x*x+y*y+z*z;
    /* 0.25 ~ 4 g：全 0（没插线）、全 1（总线拉高）都会被挡掉；正常平放或竖放都落在 1 g 附近。 */
    return norm>0.25f && norm<4.0f &&
           *yaw>=-CAR_IMU_MAX_DPS && *yaw<=CAR_IMU_MAX_DPS;
}
#endif
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停车静止时采样，估计 IMU 的角速度零偏
// 参数说明     无
// 返回参数     1 = 成功或当前配置无需 IMU；0 = 初始化、采样或稳定性检查失败（原因见 car_board_imu_fail_reason）
// 逻辑说明     1) 自检最多重试 CAR_IMU_INIT_RETRY 次；
//              2) 采 CAR_IMU_CAL_SAMPLES 个样本，允许最多 1/4 被判无效（单帧噪声 / 手碰一下），
//                 以前是一个坏样本就整段失败 —— 车上稍微动一下就显示 IMU FAIL；
//              3) 零偏 <= CAR_IMU_BIAS_MAX_DPS、方差 <= CAR_IMU_CAL_VAR_MAX（两边都按 module_test 的口径放宽过）。
//-------------------------------------------------------------------------------------------------------------------
uint8 car_board_imu_init(void)
{
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    int n, attempt, cnt, k, trimmed;
    float yaw, v, sum, p25, p50, p75;

    imu_ok=0;
    imu_bias_cal=0.0f;
    imu_zero_lock=0; imu_zero_n=0; imu_zero_move=0; imu_zero_acc=0.0f;
    imu_init_ret=0xFF;
    for(attempt=0;attempt<CAR_IMU_INIT_RETRY;attempt++) {
        imu_init_ret=(uint8)imu_dev_init();                     /* 0 = 成功 1 = 自检 2 = 地址对但 ID 不对 */
        if(0==imu_init_ret) break;
        system_delay_ms(CAR_IMU_INIT_RETRY_MS);
    }
    if(0!=imu_init_ret)
    {
        /* 自检/ID 检查失败时，分别到 0x68、0x69 上读 WHO_AM_I，把"没接线"和"AD0 没接地"分开：
         *   r1 = 两个地址都没人应答（接线 / 供电 / 模块坏）
         *   r6 = 0x69 应答 0x68（AD0 悬空或接了高电平）
         *   r7 = 0x68 上确实是 MPU6050，但寄存器写进去读不回来（上拉/时钟/干扰）
         *   2 == imu_init_ret 时本来就知道是 ID 不对，仍按上面的探测细分。 */
#if CAR_IMU_USE_MPU6050
        imu_scan68 = mpu6050_who_am_i_at(0x68);
        imu_scan69 = mpu6050_who_am_i_at(0x69);
        if(2 == imu_init_ret)       { imu_fail_reason = 5; }    /* 0x68 应答了，但 WHO_AM_I 不是 0x68 */
        else if(0x68 == imu_scan68) { imu_fail_reason = 7; }    /* 芯片在 0x68，但寄存器写不通 */
        else if(0x68 == imu_scan69) { imu_fail_reason = 6; }    /* AD0 没接地 -> 地址 0x69 */
        else                        { imu_fail_reason = 1; }    /* 两个地址都没人应答 */
#else
        imu_scan68 = 0xFF; imu_scan69 = 0xFF;
        imu_fail_reason = (2==imu_init_ret) ? 5 : 1;
#endif
        return 0;
    }

    /* 静止标定：采 CAR_IMU_CAL_SAMPLES 个样本，排序后取中位数当零偏、四分位距当"抖不抖"。
     * 用中位数/四分位而不是均值和方差，是为了抗离群点：软 IIC 偶尔读飞一个字节、
     * 或者上电时手还搭在车上，都不会把整段标定带跑（以前一颗坏样本就让屏幕上写 IMU FAIL r4）。 */
    for(attempt=0;attempt<CAR_IMU_CAL_ATTEMPTS;attempt++) {
        cnt=0;
        imu_fail_reason=2;
        for(n=0;n<CAR_IMU_CAL_SAMPLES;n++) {
            if(imu_sample(&yaw) && (cnt<CAR_IMU_CAL_SAMPLES)) { imu_cal_buf[cnt]=yaw; cnt++; }
            system_delay_ms(CAR_IMU_CAL_PERIOD_MS);             /* 200 x 5ms = 1 秒 */
        }
        if(cnt < (CAR_IMU_CAL_SAMPLES*3/4)) { continue; }       /* 超过 1/4 读不出来：重来一轮 */

        for(n=1;n<cnt;n++) {                                    /* 插入排序：启动时一次，代价可忽略 */
            v=imu_cal_buf[n]; k=n-1;
            while((k>=0) && (imu_cal_buf[k]>v)) { imu_cal_buf[k+1]=imu_cal_buf[k]; k--; }
            imu_cal_buf[k+1]=v;
        }
        p25=imu_cal_buf[cnt/4];
        p75=imu_cal_buf[(cnt*3)/4];
        /* 零偏取"去掉两端各 25% 之后的平均"（截尾均值）：比纯中位数更准，又和它一样抗离群点。 */
        sum=0.0f; trimmed=0;
        for(n=0;n<cnt;n++) {
            if((imu_cal_buf[n]>=p25) && (imu_cal_buf[n]<=p75)) { sum+=imu_cal_buf[n]; trimmed++; }
        }
        p50=(trimmed>0) ? (sum/(float)trimmed) : imu_cal_buf[cnt/2];
        yaw_bias=p50;
        imu_bias_cal=p50;

        imu_fail_reason=3;
        if((p50< -CAR_IMU_BIAS_MAX_DPS) || (p50>CAR_IMU_BIAS_MAX_DPS)) { continue; }

        imu_fail_reason=4;
        if((p75-p25) > CAR_IMU_CAL_SPREAD_MAX) {                /* 这一段真的在动：稳一下再采一轮 */
            system_delay_ms(200);
            continue;
        }

        imu_ok=1;
        imu_fail_reason=0;
        break;
    }
    if(!imu_ok) return 0;

#if CAR_RING_ENABLE
    car_control_motion(&controller,0,1,system_getval_ms());     /* 圆环靠这个标记「已有有效采样」 */
#endif
#endif
    return 1;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     查询陀螺仪本次上电是否可用（初始化 + 静止标定都过了）
// 参数说明     无
// 返回参数     1 = 可用；0 = 没编译 / 自检失败 / 标定失败
// 逻辑说明     给屏幕和串口用；不影响控制，圆环走的是 car_control_motion 里那条 valid 通道。
//-------------------------------------------------------------------------------------------------------------------
uint8 car_board_imu_ok(void)
{
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    return imu_ok;
#else
    return 0;
#endif
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     查询 IMU 初始化/标定失败的原因（屏幕和串口用来报具体是哪一步挂了）
// 参数说明     无
// 返回参数     0 = 没失败 / 1 = 自检(通信) / 2 = 采样无效 / 3 = 零偏过大 / 4 = 标定时在动 / 5 = 地址(ID)不对
//-------------------------------------------------------------------------------------------------------------------
uint8 car_board_imu_fail_reason(void)
{
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    return imu_fail_reason;
#else
    return 0;
#endif
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     查询标定出来的零偏（诊断用）
// 参数说明     无
// 返回参数     度/秒；没标定成功时为 0
//-------------------------------------------------------------------------------------------------------------------
float car_board_imu_bias_dps(void)
{
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    return imu_bias_cal;
#else
    return 0.0f;
#endif
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读诊断用的 WHO_AM_I 探测结果：(scan68 << 8) | scan69
// 参数说明     无
// 返回参数     高字节 = 0x68 上读到的值，低字节 = 0x69 上读到的值；0xFF 表示没人应答
//-------------------------------------------------------------------------------------------------------------------
uint16 car_board_imu_probe_raw(void)
{
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    return (uint16)(((uint16)imu_scan68 << 8) | imu_scan69);
#else
    return 0xFFFFu;
#endif
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取最近一拍的 Z 轴角速度（已扣零偏、已按 CAR_IMU_YAW_SIGN 修正）
// 参数说明     无
// 返回参数     角速度，单位度/秒；右转为正；IMU 不可用时返回 0
// 逻辑说明     每 CAR_CONTROL_MS 在 PIT 里刷新一次，主循环直接读即可。
//-------------------------------------------------------------------------------------------------------------------
float car_board_imu_yaw_dps(void)
{
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    return imu_yaw_dps;
#else
    return 0.0f;
#endif
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取上电以来累计的转角（**不绕 ±180**，上电清零），只给标度标定用
// 参数说明     无
// 返回参数     角度，单位度；IMU 不可用或未启用时为 0
// 逻辑说明     转 10 整圈应该读 ~3600；新 SCALE = 当前 SCALE x 3600 / 实测值。
//-------------------------------------------------------------------------------------------------------------------
float car_board_imu_yaw_total_deg(void)
{
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    return imu_yaw_total;
#else
    return 0.0f;
#endif
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取上电以来累计的转角（屏幕 / 诊断用）
// 参数说明     无
// 返回参数     角度，单位度，右转为正，-180 ~ +180；IMU 不可用或未启用时为 0
// 逻辑说明     在控制拍里按真实时间间隔积分 Z 轴角速度；只给显示用，不参与任何控制判断。
//-------------------------------------------------------------------------------------------------------------------
float car_board_imu_yaw_deg(void)
{
#if CAR_DRIVE_ENABLE && (CAR_IMU_ENABLE || CAR_RING_ENABLE)
    return imu_yaw_deg;
#else
    return 0.0f;
#endif
}
#if CAR_DRIVE_ENABLE
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把舵机高电平时间换算为 PWM 库的占空比数值
// 参数说明     us：脉宽，单位微秒
// 返回参数     0~PWM_DUTY_MAX 标度的占空比
// 逻辑说明     占空比 = 脉宽(us) × 频率(Hz) × PWM_DUTY_MAX / 1000000。
//-------------------------------------------------------------------------------------------------------------------
static uint32 servo_duty(uint16 us)
{ return (uint32)us*CAR_SERVO_HZ*PWM_DUTY_MAX/1000000UL; }
#if CAR_SERVO_SELFTEST
/* 舵机自检：慢扫一个来回，用来分离"硬件坏"和"算法错". */
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按配置次数慢扫舵机，再回到中位
// 参数说明     无
// 返回参数     无
// 逻辑说明     仅 CAR_SERVO_SELFTEST=1 时编译；在上电初始化中阻塞执行，正常循迹默认关闭。
//-------------------------------------------------------------------------------------------------------------------
static void servo_selftest(void)
{
    uint16 us;
    int cycle;
    for(cycle=0;cycle<CAR_SERVO_SELFTEST_CYCLES;cycle++)
    {
        for(us=CAR_SERVO_MIN_US; us<=CAR_SERVO_MAX_US; us+=20)
        {
            pwm_set_duty(CAR_SERVO_PWM,servo_duty(us)); system_delay_ms(10);
        }
        for(us=CAR_SERVO_MAX_US; us>=CAR_SERVO_MIN_US; us-=20)
        {
            pwm_set_duty(CAR_SERVO_PWM,servo_duty(us)); system_delay_ms(10);
        }
    }
    pwm_set_duty(CAR_SERVO_PWM,servo_duty(CAR_SERVO_MID_US));
}
#endif
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把控制器的左右电机 PWM 和舵机脉宽写到硬件
// 参数说明     无；读取本文件 controller
// 返回参数     无
// 逻辑说明     正常行驶由 10 ms PIT 调用；显式停车也会调用，以便马上清零电机输出。
//-------------------------------------------------------------------------------------------------------------------
static void outputs(void)
{
    pwm_set_duty(CAR_MOTOR_L_PWM,controller.pwm_l);
    pwm_set_duty(CAR_MOTOR_R_PWM,controller.pwm_r);
    pwm_set_duty(CAR_SERVO_PWM,servo_duty(controller.servo_us));
}
#endif
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     初始化控制状态、电机方向和 PWM，启动时保持停车
// 参数说明     无
// 返回参数     无
// 逻辑说明     舵机先放到中位，电机 PWM 为 0；调试模式不初始化驱动输出。
//-------------------------------------------------------------------------------------------------------------------
void car_board_init(void)
{
    car_control_init(&controller);
#if CAR_ESTOP_ENABLE
    estop_low_ticks=0; estop_usable=1; estop_checked=0;
#endif
#if CAR_DRIVE_ENABLE
    gpio_init(CAR_MOTOR_L_DIR,GPO,CAR_MOTOR_L_FORWARD,GPO_PUSH_PULL);
    gpio_init(CAR_MOTOR_R_DIR,GPO,CAR_MOTOR_R_FORWARD,GPO_PUSH_PULL);
    pwm_init(CAR_MOTOR_L_PWM,CAR_MOTOR_HZ,0);
    pwm_init(CAR_MOTOR_R_PWM,CAR_MOTOR_HZ,0);
    pwm_init(CAR_SERVO_PWM,CAR_SERVO_HZ,servo_duty(CAR_SERVO_MID_US));
#if CAR_SERVO_SELFTEST
    servo_selftest();
#endif
#if !CAR_VISION_ONLY
    encoder_dir_init(CAR_ENC_L_TIMER,CAR_ENC_L_A,CAR_ENC_L_B);
    encoder_dir_init(CAR_ENC_R_TIMER,CAR_ENC_R_A,CAR_ENC_R_B);
    encoder_clear_count(CAR_ENC_L_TIMER); encoder_clear_count(CAR_ENC_R_TIMER);
#endif
#endif
}
/* 周期控制仅由 PIT 调用；主循环访问 controller 时须保护共享数据。 */
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     每 10 ms 执行硬件急停检查、控制计算和 PWM 输出
// 参数说明     无；由 CCU60_CH0 中断调用
// 返回参数     无
// 逻辑说明     先检查键4，再检查控制器状态和超时，最后更新硬件输出。
// 逻辑说明     纯视觉模式把编码器输入置 0；传统模式读取并清空本周期编码器计数。
//-------------------------------------------------------------------------------------------------------------------
void car_board_tick(void)
{
#if CAR_DRIVE_ENABLE
#if CAR_VISION_ONLY
    int32 l=0,r=0;
#else
    int32 l=(int32)encoder_get_count(CAR_ENC_L_TIMER)*CAR_ENC_L_SIGN;
    int32 r=(int32)encoder_get_count(CAR_ENC_R_TIMER)*CAR_ENC_R_SIGN;
    encoder_clear_count(CAR_ENC_L_TIMER); encoder_clear_count(CAR_ENC_R_TIMER);
#endif
    /* 键4 物理急停：刷屏时主循环会被堵住，所以这一拍必须在中断里做。
     * 上电先自检：读到过高电平就认定按键正常；若一直低到自检窗口结束，
     * 说明这颗键没接 / 接错 / 常闭，本次上电不再用它拦车。 */
#if CAR_ESTOP_ENABLE
    if(!estop_checked)
    {
        if(gpio_get_level(P11_3)) { estop_usable=1; estop_checked=1; }
        else if(++estop_low_ticks>=CAR_ESTOP_BOOT_MS) { estop_usable=0; estop_checked=1; }
    }
    else if(estop_usable && !gpio_get_level(P11_3))
    {
        car_control_stop(&controller,CAR_FAULT_ESTOP);
    }
#endif
#if CAR_IMU_ENABLE || CAR_RING_ENABLE
    {
        float yaw=0;
        uint8 valid=imu_ok && imu_sample(&yaw);

        /* 静止自动补零偏：上电标定的那一刻传感器还没热，零偏会接着漂几个 dps；
         * 车摆在起跑线上静止的这段时间一直在纠；一旦真的开始转（连续 5 拍偏离 >8 dps）就锁定。 */
        if((0 != valid) && (0 == imu_zero_lock))
        {
            float dev = yaw - yaw_bias;
            if((dev < CAR_IMU_ZERO_DPS) && (dev > -CAR_IMU_ZERO_DPS))
            {
                imu_zero_acc += yaw;
                imu_zero_n   ++;
                imu_zero_move = 0;
                if(imu_zero_n >= CAR_IMU_ZERO_AVG_N)
                {
                    yaw_bias     = imu_zero_acc / (float)imu_zero_n;
                    imu_bias_cal = yaw_bias;
                    imu_zero_acc = 0.0f;
                    imu_zero_n   = 0;
                }
            }
            else if((dev > CAR_IMU_ZERO_LOCK_DPS) || (dev < -CAR_IMU_ZERO_LOCK_DPS))
            {
                if(++imu_zero_move >= CAR_IMU_ZERO_LOCK_N)
                {
                    imu_zero_lock = 1;
                    imu_zero_acc  = 0.0f;
                    imu_zero_n    = 0;
                }
            }
            else
            {
                imu_zero_move = 0;                                  /* 小抖动：不采信，也不锁定 */
            }
            /* 兜底：静止的车不该攒角度。累计过了 15 度就一定是车在转，立刻锁定，别再动零偏。 */
            if((imu_yaw_total > CAR_IMU_ZERO_MAX_DEG) || (imu_yaw_total < -CAR_IMU_ZERO_MAX_DEG))
            {
                imu_zero_lock = 1;
                imu_zero_acc  = 0.0f;
                imu_zero_n    = 0;
            }
        }

        imu_yaw_dps = (0 != valid) ? ((yaw-yaw_bias)*CAR_IMU_YAW_SIGN*CAR_IMU_GYRO_SCALE) : (0.0f);
        {                                                       /* 按真实间隔积分成角度，供屏幕/诊断看；不进控制 */
            uint32 now_ms = system_getval_ms();
            uint32 dt_ms  = now_ms - imu_yaw_ms;
            if((0 != valid) && (0 != imu_yaw_ms) && (dt_ms > 0) && (dt_ms < 200))
            {
                float step = imu_yaw_dps * (float)dt_ms / 1000.0f;
                imu_yaw_deg   += step;
                imu_yaw_total += step;
                while(imu_yaw_deg >   180.0f) { imu_yaw_deg -= 360.0f; }
                while(imu_yaw_deg <  -180.0f) { imu_yaw_deg += 360.0f; }
                if(imu_yaw_total >  100000.0f) { imu_yaw_total =  100000.0f; }
                if(imu_yaw_total < -100000.0f) { imu_yaw_total = -100000.0f; }
            }
            imu_yaw_ms = now_ms;
        }
#if CAR_RING_ENABLE
        car_control_motion(&controller,imu_yaw_dps,valid,system_getval_ms());
#endif
    }
#endif
    car_control_tick(&controller,l,r,system_getval_ms()); outputs();
#endif
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把一帧识别结果和真实采集时间送入控制器
// 参数说明     v：图像识别结果，只读
// 参数说明     capture_ms：完整 DMA 帧的完成时刻，单位 ms
// 返回参数     无
// 逻辑说明     短暂关中断保护 controller；传采集时间而非显示时间，避免旧帧被误当成新帧。
//-------------------------------------------------------------------------------------------------------------------
void car_board_vision(const car_image_info_struct *v,uint32 capture_ms)
{
    uint32 irq=interrupt_global_disable();
    car_control_vision(&controller,v,capture_ms);
    interrupt_global_enable(irq);
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     查询本次上电是否启用了键4硬件急停
// 参数说明     无
// 返回参数     1 = 硬件急停可用；0 = 配置关闭或上电自检判为不可用
// 逻辑说明     仅返回自检结论，不改变键4状态；屏幕用它显示 E4:ON/OFF。
//-------------------------------------------------------------------------------------------------------------------
uint8 car_board_estop_usable(void)
{
#if CAR_ESTOP_ENABLE
    return estop_usable;
#else
    return 0;                                                   // 关掉硬急停时屏幕也显示 E4:OFF
#endif
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     响应启动请求，检查键4和图像启动条件
// 参数说明     无；由主循环按键3调用
// 返回参数     1 = 进入运行状态；0 = 条件不足或驱动关闭
// 逻辑说明     须有新鲜图像和连续有效帧；本函数只改变控制状态，正常加力仍等下一次 PIT。
//-------------------------------------------------------------------------------------------------------------------
uint8 car_board_start(void)
{
    uint8 ok=0;
#if CAR_DRIVE_ENABLE
    uint32 irq=interrupt_global_disable();
#if CAR_ESTOP_ENABLE
    if(!estop_usable || gpio_get_level(P11_3))                  // 键被判废、或没被按住，才允许起步
#endif
        ok=car_control_start(&controller,system_getval_ms());
    interrupt_global_enable(irq);
#endif
    return ok;
}
/* 手动停车与黑带停车共用同一个零输出入口。 */
void car_board_stop(void)
{
    car_board_stop_reason(CAR_STOPPED);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按指定原因停车，清除控制目标并立即将电机 PWM 置零
// 参数说明     reason：CAR_STOPPED 或 CAR_FAULT_xxx
// 返回参数     无
// 逻辑说明     沿用原停车输出路径和中断保护；保留当前舵机角度。
//-------------------------------------------------------------------------------------------------------------------
void car_board_stop_reason(uint8 reason)
{
    uint32 irq=interrupt_global_disable();
    car_control_stop(&controller,reason);
#if CAR_DRIVE_ENABLE
    outputs();
#endif
    interrupt_global_enable(irq);
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     在中断保护下复制完整控制器快照
// 参数说明     out：调用者提供的结果结构体地址
// 返回参数     无；结果写入 *out
// 逻辑说明     用于主循环显示和判断状态，快照不会反向修改真实控制器。
//-------------------------------------------------------------------------------------------------------------------
void car_board_status(car_control *out)
{
    uint32 irq=interrupt_global_disable();
    *out=controller;
    interrupt_global_enable(irq);
}
#pragma section all restore
