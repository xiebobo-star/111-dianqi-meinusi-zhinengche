/*********************************************************************************************************************
* TC264 智能车 —— 整车参数表  car_config.h
*
* 常用调参顺序：运行模式 -> 电机占空比 -> 舵机方向/中位/限位 -> 转向 PD。
* 当前为纯视觉开环驱动：不读取编码器和 IMU，PWM 数值 10000 表示 100% 占空比。
* 图像阈值、黑白极性、扫描行和权重在 car_image.h；本文件主要配置控制与硬件。
* 宏单位不同：MS 通常为毫秒，US 为微秒，HZ 为赫兹；ESTOP_BOOT_MS 是历史命名的 tick 数。
********************************************************************************************************************/
#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

/* TC264D / C 型车 / MT9V034 / BDS300；参数须结合实际接线与调试结果使用。 */
#ifndef CAR_DRIVE_ENABLE
// 参数说明     驱动开关；编译命令若已定义该宏，下面的默认值不会覆盖它。
#define CAR_DRIVE_ENABLE        1   /* 1 启用驱动，键3启停、键4停车；0 只调试图像。 */
#endif
/* 1 = 图像转向 + 开环占空比；0 = 恢复传统编码器 PI，并由默认配置启用 IMU 圆环。 */
#ifndef CAR_VISION_ONLY
// 参数说明     1 为当前纯视觉开环；切回 0 前需核对编码器符号及 IMU/圆环适配。
#define CAR_VISION_ONLY          1
#endif

/* 火烧法（骨架抽取）：把白色路面烧成一条 1 像素宽的中线，上板看骨架、对比中线用。
 *
 * 跑在 CPU1 上（CPU1 本来空转）：CPU0 只投递一帧 + 读结果，一行代码都不等，帧率不受影响。
 * 骨架缓冲区、快照副本、结果结构体全在 cpu1_dsram（120KB，原本空闲），不占 CPU0 的 72KB。
 * 历史教训（2026-11-24）：第一版在 CPU0 上同步烧，一帧占满主循环约 200ms，帧率掉到 5 帧，
 * 帧龄超过 CAR_FRAME_TIMEOUT_MS=150 → 锁存 IMG STOP、PWM 归零、车不动。别在 CPU0 上烧。 */
#ifndef CAR_SKELETON_ENABLE
#define CAR_SKELETON_ENABLE         (1)     /* 1 = 编译进固件；0 = 整段编掉 */
#endif
#define CAR_SKELETON_WHILE_RUNNING  (0)     /* 1 = 跑车时也让 CPU1 烧（不影响 CPU0，但没必要） */
/* 实车用的是 1.8 寸 TFT180（128x160，SPI：SCL=P15_3 SDA=P15_5 CS=P15_2 RES=P15_1 DC=P15_0 BL=P15_4）。
 * 2 寸 IPS200（240x320）那块屏已经坏了。这里如果填 1，240x320 的驱动套在 128x160 的屏上，
 * 会表现为画面转了 90 度、只有前两行文字、图像区被裁掉，别乱改。 */
#define CAR_USE_IPS200          0
/* 屏幕装反了（画面上下颠倒）就改成 1：只改显示方向，别的都不动。 */
#define CAR_SCREEN_ROT180       0
/* 键4 = 硬件急停：PIT 10ms 中断里直接读 P11_3，低电平立刻把 PWM 清零（不等主循环刷屏）。
 * 置 0 可以彻底关掉这道急停（键4 只剩主循环里的普通停车）。
 * 上电自检：若 P11_3 连续 CAR_ESTOP_BOOT_MS 个 tick 都是低电平（按键没接 / 接错 / 常闭），
 * 本次上电就不再启用这道急停，屏幕最后一行显示 E4:OFF —— 看到它就说明该查线了。 */
#define CAR_ESTOP_ENABLE        1
#define CAR_ESTOP_BOOT_MS       200                     /* 200 × 10ms = 2 秒自检窗口 */
// 参数说明     固定控制周期，单位 ms；PIT、速度积分和占空比爬坡共同使用。
#define CAR_CONTROL_MS          25
// 参数说明     最近完整图像超过此毫秒数就算"帧超时"（启动门、good_frames 清零、盲开计时都用它）。
#define CAR_FRAME_TIMEOUT_MS    150
/* 帧超时之后怎么办（2026-11-27 改）：
 *   0 = 不停车（默认）：保持上一拍的舵量和占空比继续跑，新帧回来立刻接着算。
 *       为什么改：主循环偶发被刷屏/串口/骨架拖一下就可能超过 150 ms，一超就锁存停车、PWM 归零，
 *       车在弯里直接趴下，还得按键3 重新启动。带着上一拍指令再跑几十毫秒，比"就地停车"安全得多。
 *   1 = 老行为：car_control_stop(CAR_FAULT_IMAGE)，锁存停车、PWM 归零、屏上 why:IMG STOP。
 * 想留一道保险：把 CAR_FRAME_BLIND_STOP_MS 填个数（比如 2000）—— 连续这么久一个帧都没有才停。 */
#ifndef CAR_FRAME_TIMEOUT_STOP
#define CAR_FRAME_TIMEOUT_STOP  0
#endif
// 参数说明     帧超时之后"再盲开多久就强制停"，ms；0 = 永不因帧超时停车（只认按键和故障）
#define CAR_FRAME_BLIND_STOP_MS 0
// 参数说明     启动前至少连续收到的有效、非岔路图像数；异常帧会清零计数。
#define CAR_START_GOOD_FRAMES   3
// 参数说明     整屏预览刷新间隔，ms；不限制每帧识别，首帧立即显示。
//              50 = 20 fps 预览（摄像头 40 fps 的两帧取一帧），1000 = 1 秒只刷一次（画面看着像卡住）
#define CAR_DISPLAY_REFRESH_MS  50
// 参数说明     串口遥测间隔，ms；一条遥测约 110 字符，115200 波特下本身就要 10 ms，
//              所以必须和刷屏周期分开，不然串口会把预览帧率一起拖下去。
#define CAR_TELEMETRY_REFRESH_MS 200

/* 传统圆环配置：默认按图像弯向决定入环方向，绕行后在出口选反方向。
 * 当前纯视觉模式关闭圆环；当前图像模块没有岔路识别和选支，恢复圆环还需适配图像。
 * 左/右都是图像相对方向，不是地理方向。 */
#ifndef CAR_RING_ENABLE
#define CAR_RING_ENABLE          (!CAR_VISION_ONLY)
#endif
#if CAR_VISION_ONLY && CAR_RING_ENABLE
#error Pure vision mode cannot use the IMU-dependent ring state machine
#endif
// 参数说明     旧圆环入环方向：-1 左、+1 右、0 根据稳定的弯向提示决定。
#define CAR_RING_ENTRY_DIR       0
// 参数说明     圆环目标上限，传统模式单位为编码器计数/10 ms。
#define CAR_RING_SPEED           6.0f
// 参数说明     阶段转换需要连续恢复为有效且非岔路的帧数。
#define CAR_RING_CLEAR_FRAMES    4
// 参数说明     累计转角达到此度数后，才允许将岔路当成出口。
#define CAR_RING_EXIT_MIN_DEG    300.0f
// 参数说明     圆环累计转角上限，单位度；超过时报告圆环故障。
#define CAR_RING_MAX_DEG         430.0f
// 参数说明     从入环开始的总时间上限，单位 ms。
#define CAR_RING_TIMEOUT_MS      30000UL
// 参数说明     入环或出环阶段的单阶段时间上限，单位 ms。
#define CAR_RING_BRIDGE_MS       3000UL
// 参数说明     远端与近端偏差之差超过此像素数，才形成左/右方向提示。
#define CAR_RING_HINT_PIXELS     6
// 参数说明     连续多少帧出现同向提示，才允许自动选择入环方向。
#define CAR_RING_HINT_FRAMES     3
/* IMU 的 Z 轴须竖直，传给控制器的角速度以右转为正；符号取决于实际安装方向。 */
// 参数说明     IMU 角速度方向修正；乘后右转应为正值。
#define CAR_IMU_YAW_SIGN         (-1.0f)
// 参数说明     允许的角速度绝对值上限，单位度/秒。
#define CAR_IMU_MAX_DPS          950.0f   /* 单样本角速度上限：量程 ±1000，给到 950。
                                          * 原来 500 会把快转的样本当噪声丢掉，角度就会少一截 */
// 参数说明     IMU 样本最大允许间隔，单位 ms；只在相关模式启用。
#define CAR_IMU_TIMEOUT_MS       50
// 参数说明     静止零偏标定的采样次数，每次间隔 CAR_IMU_CAL_PERIOD_MS。
#define CAR_IMU_CAL_SAMPLES      200
// 参数说明     标定时每次采样的间隔，ms；200 × 5ms = 1 秒。别用 CAR_CONTROL_MS(25) —— 那是 5 秒。
#define CAR_IMU_CAL_PERIOD_MS    5

/* ---------------- 陀螺仪模块：IMU660RX / MPU6050（2026-11-28 新增） ----------------
 * 同一块拓展板、同一排针（P20_11 SCL / P20_14 SDA / P20_12 / P20_13）能插两种模块：
 *   0 = IMU660RX（原来那套，硬件 SPI0，一个字节都不用改）
 *   1 = MPU6050（GY-521，软件 IIC）：AD0 必须单独接 GND（= 地址 0x68），XDA/XCL/INT 悬空；
 *       板上 IMU660RA/660RX 那侧的 SA0/SDO、CS 两根空着（那不是地，别往 AD0 上接）
 * 上层（car_board.c）只调 imu_dev_xxx 别名，换模块只改这一个宏。 */
#ifndef CAR_IMU_USE_MPU6050
#define CAR_IMU_USE_MPU6050      1
#endif
#if CAR_IMU_USE_MPU6050
#define CAR_IMU_DEV_NAME         "MPU6050"       /* 屏上 / 串口显示用的模块名 */
#else
#define CAR_IMU_DEV_NAME         "IMU660RX"
#endif

/* 1 = 独立启用陀螺仪（不依赖圆环）：上电静止标定零偏 -> 每拍 tick 读一次 -> 屏上和串口能看到 yaw 角速度。
 *     纯视觉模式也能用；IMU 不在线时只在屏上显示 IMU FAIL，不会锁住起步。
 * 0 = 完全不读陀螺仪（整段编掉，跟以前一模一样）。 */
#ifndef CAR_IMU_ENABLE
/* 2026-11-29：按要求暂时停用陀螺仪相关逻辑；保留原定义，恢复时改回 1。 */
// #define CAR_IMU_ENABLE           1       /* 想彻底回到「不读陀螺仪」就改 0（整段编掉） */
#define CAR_IMU_ENABLE (0)
#endif
#if CAR_RING_ENABLE && !CAR_IMU_ENABLE
#error Ring state machine needs yaw: set CAR_IMU_ENABLE to 1
#endif

/* 静止零偏允许的上限，单位度/秒。MPU6050 手册零点误差最大 ±20dps（比 BMI270/ICM 大得多），
 * 门槛给 5 会把一颗正常模块判成「标定失败」。 */
#if CAR_IMU_ENABLE || CAR_RING_ENABLE
#if CAR_IMU_USE_MPU6050
#define CAR_IMU_BIAS_MAX_DPS     35.0f  /* 和 module_test 的 IMU_ATT_CALIB_BIAS_MAX 对齐（手册 ±20dps，给 35） */
#else
#define CAR_IMU_BIAS_MAX_DPS     5.0f
#endif
/* 标定时允许的抖动：改成看**四分位距**（p75-p25，单位 dps），比方差抗离群值。
 * 12 dps 的四分位距已经相当宽松（正常静止在 1~3 dps）；超过它才判 r4（真的在动）。
 * 原来的方差 1.0（标准差 1 dps）太紧 —— 手扶一下、地面微振就把正常模块判成标定失败。 */
#ifndef CAR_IMU_CAL_SPREAD_MAX
#define CAR_IMU_CAL_SPREAD_MAX   12.0f
#endif
/* 标定重试轮数：每轮 CAR_IMU_CAL_SAMPLES x CAR_IMU_CAL_PERIOD_MS = 1 秒。
 * 上电时手还在碰车、或者刚放下有振动，就再等 200 ms 采一轮，最多 2 轮。 */
#ifndef CAR_IMU_CAL_ATTEMPTS
#define CAR_IMU_CAL_ATTEMPTS     2
#endif

/* 角速度标度修正（2026-11-28）：MPU6050 手册里陀螺仪灵敏度公差就有 ±2%，克隆片更大。
 * 表现就是"转同一圈，角度总多/少固定的几度"，而且跟转得快慢无关（这是乘性误差，不是零漂）。
 * 这个系数同时作用在屏上的 dps 和角度积分上。
 *
 * 实测记录（波波，一圈的读数 vs 当时的 SCALE）：
 *   1.000 -> 370    0.973 -> 380    0.922 -> 395
 * **系数调小、读数反而变大**，这在乘性误差里是不可能的（乘 0.922 只可能变小）。
 * 结论：多出来的那几十度不是标度，是**零偏随温度/时间漂移**（每次上电不一样，所以 10/20/35 在变），
 * 叠在一次几秒的手转里就成了固定几十度。标度按手册典型值给 0.98 就够，真正的修法是下面的自动补零偏。
 *
 * 想自己复核标度：屏幕最后一行 TOT 是**不绕圈**的累计角度，转 10 整圈读它，期望 ~3600；
 * 新 SCALE = 当前 SCALE x 3600 / TOT。
 */
#ifndef CAR_IMU_GYRO_SCALE
#define CAR_IMU_GYRO_SCALE        (1.014f)   /* 2026-11-28 实车手调定稿：一圈读数回到 360（波波自调） */
#endif

/* 静止自动补零偏（2026-11-28）：上电标定那一刻传感器还没热，之后零偏会继续漂几个 dps；
 * 车摆在起跑线上静止这段时间一直在纠，**一旦车真的开始转就锁定**，不再改。
 * 表现对照：以前"每转一圈固定多 10~35 度"，补上以后误差应该只剩几度。 */
#ifndef CAR_IMU_ZERO_DPS
#define CAR_IMU_ZERO_DPS          (10.0f)  /* 偏离当前零偏不到这个值 -> 认为静止，继续采样（热点漂移一般 1~8 dps，
                                            * 门槛必须比它宽，否则"漂了 6 dps"既不算静止也不算在动，永远纠不上） */
#endif
#ifndef CAR_IMU_ZERO_LOCK_DPS
#define CAR_IMU_ZERO_LOCK_DPS     (30.0f)  /* 偏离超过这个值 -> 认为车开始转了（手转/环岛都在 60 dps 以上） */
#endif
#ifndef CAR_IMU_ZERO_MAX_DEG
#define CAR_IMU_ZERO_MAX_DEG      (15.0f)  /* 累计角度超过这么多度 -> 说明真的在转，立刻锁定（静止的车不该攒角度） */
#endif
#ifndef CAR_IMU_ZERO_LOCK_N
#define CAR_IMU_ZERO_LOCK_N       (5)      /* 连续这么多拍（5 x 25 ms）才锁定，躲开单次抖动 */
#endif
#ifndef CAR_IMU_ZERO_AVG_N
#define CAR_IMU_ZERO_AVG_N        (40)     /* 每 40 拍（约 1 秒）用平均值刷新一次零偏 */
#endif
/* 上电自检重试次数 / 间隔：GY-521 从通电到能应答可能要 100 ms 以上，第一次读 WHO_AM_I 常常失败。
 * 5 x 30 ms = 最多多花 150 ms 启动时间，比"一上电就判 IMU FAIL"值。 */
#ifndef CAR_IMU_INIT_RETRY
#define CAR_IMU_INIT_RETRY       5
#endif
#ifndef CAR_IMU_INIT_RETRY_MS
#define CAR_IMU_INIT_RETRY_MS    30
#endif
#endif

/* PWM+DIR 驱动：程序只给前进 PWM；PWM=0 为零驱动力，不施加主动反向制动。 */
// 参数说明     左电机 PWM：P21_2，ATOM0 通道0。
#define CAR_MOTOR_L_PWM         ATOM0_CH0_P21_2
// 参数说明     右电机 PWM：P21_4，ATOM0 通道2。
#define CAR_MOTOR_R_PWM         ATOM0_CH2_P21_4
// 参数说明     左电机方向引脚 P21_3；由 FORWARD 宏指定前进电平。
#define CAR_MOTOR_L_DIR         P21_3
// 参数说明     右电机方向引脚 P21_5；由 FORWARD 宏指定前进电平。
#define CAR_MOTOR_R_DIR         P21_5
/* 2026-11-29 按用户要求反转两侧电机：方向电平从 0/0 改为 1/1。
 * 纯视觉开环模式不用编码器，所以这里只改电机方向就够了；
 * 以后要是恢复编码器闭环，CAR_ENC_L_SIGN / CAR_ENC_R_SIGN 也要一起跟着取反。 */
#define CAR_MOTOR_L_FORWARD     1
#define CAR_MOTOR_R_FORWARD     1
// 参数说明     电机 PWM 频率，单位 Hz。
#define CAR_MOTOR_HZ            17000
#define CAR_MOTOR_LIMIT         4000  /* 电机绝对上限 40%，PWM_DUTY_MAX=10000。 */
// 参数说明     以下编码器配置仅 CAR_VISION_ONLY=0 时使用；左轮采用 TIM4。
#define CAR_ENC_L_TIMER         TIM4_ENCODER
// 参数说明     左轮编码器计数输入引脚。
#define CAR_ENC_L_A             TIM4_ENCODER_CH1_P02_8
// 参数说明     左轮编码器方向输入引脚。
#define CAR_ENC_L_B             TIM4_ENCODER_CH2_P00_9
// 参数说明     右轮编码器采用 TIM5；当前纯视觉配置不初始化它。
#define CAR_ENC_R_TIMER         TIM5_ENCODER
// 参数说明     右轮编码器计数输入引脚。
#define CAR_ENC_R_A             TIM5_ENCODER_CH1_P10_3
// 参数说明     右轮编码器方向输入引脚。
#define CAR_ENC_R_B             TIM5_ENCODER_CH2_P10_1
// 参数说明     左轮读数符号修正，前进时控制器应收到正计数。
#define CAR_ENC_L_SIGN          1
// 参数说明     右轮读数符号修正，前进时控制器应收到正计数。
#define CAR_ENC_R_SIGN          1
// 参数说明     单个 10 ms 周期允许的正向计数上限；传统模式异常检测用。
#define CAR_ENC_MAX_PER_TICK    2000
// 参数说明     高 PWM 且轮速接近零持续此毫秒数，传统模式判堵转。
#define CAR_STALL_MS            500
// 参数说明     堵转检测开始计时的 PWM 门槛；当前纯视觉模式不执行堵转检测。
#define CAR_STALL_PWM           700

/* 舵机使用 ATOM1，电机使用 ATOM0；以下是库里的通道枚举值。 */
#define CAR_SERVO_PWM           ATOM1_CH1_P33_9
// 参数说明     舵机信号频率，50 Hz 对应每 20 ms 一个周期。
#define CAR_SERVO_HZ            50
// 参数说明     舵机直行中位脉宽，单位 us；机械中位需实车校准。
/* 中位实测标定：直道稳定跑时 N 恒在 +170（车平行偏在中线左侧），按
 * MID = 1540 + SERVO_SIGN*STEER_KP*N_ss/1000 = 1540 - 150*0.17 改成 1514。
 * 改完直道稳态 N 应落到 ±40 内；若变成反向偏，说明符号错，改回 1540 再报告数值。 */
#define CAR_SERVO_MID_US        1514
// 参数说明     允许的最小脉宽，us；左右物理方向还取决于 SERVO_SIGN。
#define CAR_SERVO_MIN_US        1340
// 参数说明     允许的最大脉宽，us；保护舵机和转向机构不超行程。
#define CAR_SERVO_MAX_US        1740
// 参数说明     环内固定舵机脉宽，us；1514 us 在 50 Hz 下对应约 7.57% 占空比。
#define CAR_RING_HOLD_US        1644
#if CAR_RING_HOLD_US < CAR_SERVO_MIN_US || CAR_RING_HOLD_US > CAR_SERVO_MAX_US
#error Ring servo pulse is outside servo limits
#endif
#define CAR_SERVO_SIGN          (-1) /* 当前底盘的舵机方向修正；同时参与差速符号还原。 */
/* 舵机信号自检：置 1 后，上电按 20 us 步进、每步延时 10 ms 扫动指定来回次数。
 * 当前 1340~1740 us 限位下，每个来回包含 42 次延时，约 420 ms（另有函数调用开销）。
 * 自检期间不使用图像转向，便于检查脉宽、供电、机械限位和接线；正常跑车保持 0。 */
#define CAR_SERVO_SELFTEST          0
#define CAR_SERVO_SELFTEST_CYCLES   2
#define CAR_SERVO_SLEW_US       28  /* 每 25 ms 控制拍最多变化的脉宽，us；28 = 1120 us/s，满 400 us 约 0.36 s。 */
/* 转向柔和度（2026-11-21 第二次调）：舵机左右来回抽会干扰信号，三道柔化叠加：
 *   死区   —— 小偏差不跟，单帧抖动直接吃掉；
 *   P 低通 —— 偏差本身先滤一次；
 *   输出低通 —— PD 算出来的脉宽再滤一次；
 * 三层都为 0 时退回原来的纯 PD + 限速行为。 */
#define CAR_STEER_DEADBAND      25  /* 归一化偏差死区：|err_norm| <= 25（约 2.3 像素）当成 0 */
#define CAR_STEER_LP_SHIFT      1   /* 偏差低通：新值占 1/2；0 = 不滤 */
#define CAR_STEER_OUT_SHIFT     1   /* 输出脉宽低通：新值占 1/2；0 = 不滤 */
#define CAR_STEER_KP            240.0f /* 比例增益：每单位 -1~1 偏差对应的 us。 */
/* 满偏 err_norm=±1000 时输出 ±KP us。中位 1514 到 MIN 1340 只有 174 us、到 MAX 1740 有 226 us。
 * KP=280 时入弯很硬，但实车左右来回抽、干扰舵机信号；降到 240 并配合下面的死区/低通后，
 * 右侧 err_norm≈725、左侧≈942 打到限位，舵量仍够用，抖动明显减小。
 * 再往上加（300+）大部分工况都在限位上，只增加抖动风险，不会多出舵量。 */
#define CAR_STEER_KD            10.0f  /* 微分增益：单位 us*s / 归一化偏差；加大用来压住来回抽。 */
#define CAR_STEER_NEAR_WEIGHT   3   /* local near center contribution */
#define CAR_STEER_MID_WEIGHT    7   /* local mid center contribution */
#if CAR_STEER_NEAR_WEIGHT <= 0 || CAR_STEER_MID_WEIGHT <= 0
#error Steering center weights must be positive
#endif
// 参数说明     微分低通系数：越小越平滑但跟随越慢；不是图像阈值低通。
#define CAR_STEER_D_ALPHA       0.25f
/* 近/中两带都凑不够 3 行"真测到线"时（车头这一片没看清）怎么给方向：
 * 1 = 沿用上一次的有效目标，连续 CAR_TURN_HOLD_FRAMES 帧都看不见才归零（直行）
 * 0 = 旧逻辑：取"离中带最近的一行"当目标（实测会给出 -712 / +330 的满舵） */
#ifndef CAR_TURN_HOLD_LAST
#define CAR_TURN_HOLD_LAST      1
#endif
// 参数说明     拿不到近/中信息时最多沿用多少帧（40 fps 下 5 帧 = 125 ms）
#define CAR_TURN_HOLD_FRAMES    5

/* 开环占空比调参区：数值/10000 才是占空比，不是车速。
 * 例如 1500 = 15%；实际能否起步受电池、电机和负载影响。
 * 没有编码器反馈，电机推不动车时本模式不会自动增加目标占空比。 */
/* 当前档位：直道 20%、弯道 14%、谨慎 12%、上限 32%（上限和起步加力没动）。
 * 必须保持 谨慎<=弯道<=直道<=上限<=电机上限（编译期 #error 检查）。
 * 起步不再依赖巡航档：CAR_OPEN_PWM_KICK 在启动后短时给足占空比顶开静摩擦，
 * 之后才回落到这里的巡航档。所以巡航档可以低于电机起步门槛。
 * 想更快/更慢只调 STRAIGHT，一次 200~300（0.02~0.03 占空比）为一档；
 * BEND / CAUTIOUS 按同样的比例跟着走（必须保持 谨慎<=弯道<=直道 的编译期顺序）。
 * 再往下压要注意：占空比低于 ~15% 时电机可能推不动车（起步靠 KICK 顶开，巡航靠这个值维持）。 */
// 参数说明     直道基础占空比，2700 表示 27%；差速和左右修正后仍受上限约束。
/* 弯道减速（2026-11-21 定稿）：
 *   CAR_TURN_SPEED_PLAN = 1 保留弯道减速，0 则巡航恒为 STRAIGHT、不做速度规划；
 *   CAR_TURN_SPEED_BEND_ONLY = 1 只按几何弯曲程度 bend_norm 减速，不再把瞬时偏差算进去，
 *       所以弯里打舵不会让车速一涨一落（=0 为老公式 |e|*1.3 + bend/650）；
 *   CAR_TURN_BEND_FULL：bend_norm 到这个值就用满 BEND 目标（0~1000）。
 * 出弯加速由 CAR_OPEN_PWM_ACCEL 控制，故意设得比减速慢，回速是缓慢回升而不是窜。 */
#define CAR_TURN_SPEED_PLAN      (1)
#define CAR_TURN_SPEED_BEND_ONLY (1)
#define CAR_TURN_BEND_FULL       (700)
#define CAR_OPEN_PWM_STRAIGHT    2500 // 直道：20%（2026-11-24 从 2700 调低，方便看数据）
// 参数说明     弯曲程度最大时的基础占空比；轻弯在直道与此值之间插值。
#define CAR_OPEN_PWM_BEND        1800 // 弯道：15%（2026-11-27 晚从 1400 起，实车反馈"弯道有点太慢"）
// 参数说明     置信度低或远端行数不足时的基础目标上限。
#define CAR_OPEN_PWM_CAUTIOUS    1600 // 谨慎：13%（2026-11-27 晚从 1200 起；弯里置信度/远端行数不达标时按这一档跑）
// 参数说明     圆环独立基础 PWM，2200 = 22%；只在 HOLD/WAIT C 阶段使用。
#define CAR_OPEN_PWM_RING      2200
/* 纯视觉模式每轮最终 PWM 上限，也不得超过 CAR_MOTOR_LIMIT。
 * 必须比 STRAIGHT 高一点（现在 2000 的 115% = 2300，3200 足够；原来按 2700 的 3105 留的余量）,
 * 15% 的差速只剩内轮减速那一半，弯里推不动车头。 */
#define CAR_OPEN_PWM_LIMIT       3200
/* 起步加力（就是那个"二段加速"）：启动后 CAR_OPEN_PWM_KICK_MS 内两轮直接输出 KICK 占空比，
 * 把静摩擦顶开，窗口结束后再回落到巡航档。
 *
 * 2026-11-24 改：3200/200ms -> 2400/120ms。
 * 原因：32% 那一档是不过爬坡、一拍直接跳过去的（tick 里 pwm=KICK），所以只要中途发生一次
 * "停车 -> 再启动"，就会突然窜到 32%，体感就是"过一段时间突然转得飞快"。
 * 现在 2400 只比巡航 2000 高 20%，够顶开静摩擦，但不会再窜。
 *
 * 想彻底单段（完全没有第二档）：把 KICK 改成和 STRAIGHT 一样（2000），
 * 起步就变成"直接给巡航占空比"，推不动再回头抬 STRAIGHT。
 * 现象对照：窜车/突然变快 = KICK 太大或 KICK_MS 太长；起步不动 = KICK 太小或 KICK_MS 太短。 */
#ifndef CAR_OPEN_PWM_KICK_ENABLE
#define CAR_OPEN_PWM_KICK_ENABLE 0   /* 0 = 关闭二段加速（起步不再瞬间给大占空比）；1 = 启用 */
#endif
#define CAR_OPEN_PWM_KICK        2400
#define CAR_OPEN_PWM_KICK_MS     120
#define CAR_OPEN_PWM_ACCEL       20  /* 每 25 ms 最多加 20：出弯 BEND→STRAIGHT 约 1 秒（原 40 回得太急，像窜车）。 */
#define CAR_OPEN_PWM_DECEL       40  /* 每个 25 ms 控制拍最多减 40；故障停车直接归零。 */
// 参数说明     左轮目标乘法修正，1.0 不修正；用于两侧电机响应差异。
#define CAR_OPEN_PWM_TRIM_L      1.0f
// 参数说明     右轮目标乘法修正，1.0 不修正；修正后仍进行限幅及爬坡。
#define CAR_OPEN_PWM_TRIM_R      1.0f
// 编译期约束：谨慎 <= 弯道 <= 直道 <= 开环上限 <= 电机上限；不满足时拒绝编译。
#if CAR_OPEN_PWM_CAUTIOUS <= 0 || CAR_OPEN_PWM_CAUTIOUS > CAR_OPEN_PWM_BEND || CAR_OPEN_PWM_BEND > CAR_OPEN_PWM_STRAIGHT || CAR_OPEN_PWM_STRAIGHT > CAR_OPEN_PWM_LIMIT || CAR_OPEN_PWM_LIMIT > CAR_MOTOR_LIMIT
#error Invalid open-loop PWM ordering or limit
#endif
#if CAR_OPEN_PWM_RING <= 0 || CAR_OPEN_PWM_RING > CAR_OPEN_PWM_LIMIT || CAR_OPEN_PWM_RING > CAR_MOTOR_LIMIT
#error Invalid ring PWM target
#endif
#if CAR_OPEN_PWM_KICK <= 0 || CAR_OPEN_PWM_KICK > CAR_OPEN_PWM_LIMIT || CAR_OPEN_PWM_KICK > CAR_MOTOR_LIMIT
#error Invalid start kick duty
#endif
#if CAR_OPEN_PWM_ACCEL <= 0 || CAR_OPEN_PWM_DECEL <= 0
#error Open-loop PWM ramp steps must be positive
#endif

/* 规划器统一使用 CAR_SPEED_xxx 名称，但单位取决于模式。
 * 纯视觉：映射到上面的 PWM 参数；传统模式：每 10 ms 的编码器计数。 */
#if CAR_VISION_ONLY
#define CAR_SPEED_STRAIGHT      ((float)CAR_OPEN_PWM_STRAIGHT)
#define CAR_SPEED_BEND          ((float)CAR_OPEN_PWM_BEND)
#define CAR_SPEED_CAUTIOUS      ((float)CAR_OPEN_PWM_CAUTIOUS)
#define CAR_SPEED_ACCEL         ((float)CAR_OPEN_PWM_ACCEL)
#define CAR_SPEED_DECEL         ((float)CAR_OPEN_PWM_DECEL)
#else
/* 以下仅传统模式使用，单位是编码器计数/10 ms，不是转/分或米/秒。 */
#define CAR_SPEED_STRAIGHT      18.0f
#define CAR_SPEED_BEND          8.0f
#define CAR_SPEED_CAUTIOUS      6.0f
#define CAR_SPEED_ACCEL         0.20f /* 每拍允许增加的目标计数/10 ms。 */
#define CAR_SPEED_DECEL         1.00f
#endif
// 参数说明     传统模式左轮速度 PI 的比例增益；纯视觉模式不使用。
#define CAR_SPEED_KP_L          25.0f
// 参数说明     传统模式右轮速度 PI 的比例增益。
#define CAR_SPEED_KP_R          25.0f
// 参数说明     传统模式左轮速度 PI 的积分增益，按实际控制周期积分。
#define CAR_SPEED_KI_L          40.0f /* 单位：PWM 数值 / (速度误差*s)。 */
// 参数说明     传统模式右轮速度 PI 的积分增益。
#define CAR_SPEED_KI_R          40.0f
// 参数说明     传统模式轮速低通系数；新测量值占该比例。
#define CAR_SPEED_FILTER        0.35f
/* 转弯时让外轮更快、内轮更慢；比例应结合轮距和转弯半径调试。 */
// 参数说明     最大差速比例：0.15 表示基础目标最多按左右各加减 15% 分配。
#define CAR_TURN_SPEED_RATIO    0.15f

/* 这里只按图像 y 分带统计有效行数，供速度规划使用；不是偏差计算的三条采样行。 */
// 参数说明     图像 y>=此值算近端；图像 y 越大越靠近车头。
#define CAR_BAND_NEAR_Y         86
// 参数说明     图像 y 位于此值和近端界限之间算中端，更小的 y 算远端。
#define CAR_BAND_MID_Y          60
#endif
