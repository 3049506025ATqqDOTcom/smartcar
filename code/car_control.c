/*
 * car_control.c
 *
 * 整车控制层，只负责调度，不重复实现底层算法：
 *   image_process.c  -> 二值化、扫线、赛道回显
 *   servo_control.c  -> 位置式 PID 打角
 *   motor_control.c  -> 电机方向、占空比、左右轮比例
 *
 * 数据流：
 *   [DMA] mt9v03x_finish_flag -> [主循环] car_image_process() -> g_target_middle
 *         -> [PIT 中断] car_control_isr() -> servo_control() / motor_speed()
 *
 *  Created on: 2026年12月11日
 *      Author: wu
 */

#include "car_control.h"
#include "image_process.h"
#include "servo_control.h"
#include "motor_control.h"

// 与 cpu0_main.c 一致：共享变量放 CPU0 的 RAM，PIT(CCU60_CH0) 中断也由 CPU0 响应
#pragma section all "cpu0_dsram"
static uint8  bin_image[MT9V03X_H][MT9V03X_W];       // 二值化图像，约 22KB
static track_info track;                             // 每行左右边界与中线

static volatile float  g_target_middle      = CAR_IMAGE_CENTER;  // 供中断读取的目标中线
static volatile int    g_motor_duty         = 0;                 // 当前基础占空比
static volatile uint8  g_car_run            = 0;                 // 0 = 停车
static volatile uint32 g_target_update_tick = 0;                 // 每产生一个有效目标就 +1

static uint32 last_update_tick = 0;                   // 中断里记录的上次目标版本
static uint16 no_update_ticks  = 0;                   // 连续没有新目标的中断次数
#pragma section all restore

/*
 * 小车初始化
 * 在 core0_main() 里 clock_init()/debug_init() 之后、cpu_wait_event_ready() 之前调用一次。
 * 内部依次初始化：摄像头 + 屏幕 -> 电机 -> 舵机与 PID -> 控制状态 -> 周期控制中断。
 * 注意：本函数会占用 CCU60_CH0 定时器，若原 main 里已有一套外设初始化，请删除那段避免重复初始化。
 * 示例：
 * car_init();
 */
void car_init(void)
{
    /* 1. 摄像头 + 屏幕（image_init 内部调 mt9v03x_init / ips114_init / 曝光设置） */
    image_init((uint16)CAR_CAMERA_EXPOSURE);

    /* 2. 电机：上电先给 0 占空比，避免初始化过程中冲车 */
    motor_init(CAR_MOTOR_L_PWM, CAR_MOTOR_L_DIR,
               CAR_MOTOR_R_PWM, CAR_MOTOR_R_DIR);
    duty_ratio_set(1.0f);                    // 左右轮先等占空比
    direction_set(CAR_DIRECTION_FORWARD);
    motor_speed(0);

    /* 3. 舵机 + PID：interrupt_cycle 必须等于 pit_ms_init 的周期，否则 dt 不准 */
    servo_control_init(CAR_SERVO_KP, CAR_SERVO_KI, CAR_SERVO_KD,
                       CAR_CONTROL_PERIOD_MS, CAR_SERVO_IMAX);
    servo_set(CAR_SERVO_MIDDLE_PWM);         // 上电回中

    /* 4. 控制状态复位 */
    g_target_middle      = CAR_IMAGE_CENTER;
    g_motor_duty         = CAR_BASE_DUTY;
    g_target_update_tick = 0;
    last_update_tick     = 0;
    no_update_ticks      = 0;
    g_car_run            = (uint8)1;         // 如需按键发车，改成 0，发车时再调 car_run_enable(1)

    /* 5. 启动周期控制中断，对应 isr.c 里的 cc60_pit_ch0_isr */
    pit_ms_init(CCU60_CH0, (uint32)CAR_CONTROL_PERIOD_MS);
}

/*
 * 处理一帧图像，输出舵机 PID 的打角输入 target_middle
 * 参数：无（内部直接使用 mt9v03x_image）
 * 返回：本次的 target_middle（图像坐标系 0 ~ MT9V03X_W-1，中心 93.5）
 * 用法：主循环里反复调用；有新帧才处理，返回值同时写入全局供 car_control_isr() 使用。
 * 示例：
 * while (TRUE) { car_image_process(); }
 * 也可以直接把返回值喂给 servo_control() 做单步调试：
 * servo_control(car_image_process());
 *
 * 处理流程：等待采集完成 -> 大津法二值化并回显 -> 扫线 -> 取近处若干行加权平均
 *          -> 一阶低通 -> 得到目标中线。丢线时保持上一帧目标，不随便打角。
 */
float car_image_process(void)
{
    int   row;
    int   valid_rows = 0;
    float weighted_sum = 0.0f;
    float weight_sum   = 0.0f;
    float target;

    if (!mt9v03x_finish_flag)                // 没有新帧，沿用上一帧目标
        return g_target_middle;
    mt9v03x_finish_flag = 0;                 // 先清标志，让 DMA 可以继续采下一帧

    otsu_binarization(bin_image);            // 内部已把二值图回显到 ips114
    (void)scan_track(bin_image, &track);     // 填 track：left_border / right_border / midline
#if CAR_SHOW_TRACK
    track_show(&track);                      // 红=左边界 蓝=右边界 绿=中线
#endif

    for (row = CAR_TRACK_ROW_START; row <= CAR_TRACK_ROW_END; row++)
    {
        int   left   = track.left_border[row];
        int   right  = track.right_border[row];
        float weight;

        /* scan_track 对没找到黑边的行填 0 / W-1，这里把它当成无效行剔除 */
        if (left == 0 && right == (MT9V03X_W - 1)) continue;
        if (right <= left) continue;
        if (track.midline[row] <= 0.0f ||
            track.midline[row] >= (float)(MT9V03X_W - 1)) continue;

        weight = (float)(row - CAR_TRACK_ROW_START + 1);   // 越靠近车头权重越大
        weighted_sum += track.midline[row] * weight;
        weight_sum   += weight;
        valid_rows++;
    }

    if (valid_rows >= CAR_MIN_VALID_ROWS)
    {
        target = weighted_sum / weight_sum;
        if (target < 0.0f) target = 0.0f;
        if (target > (float)(MT9V03X_W - 1)) target = (float)(MT9V03X_W - 1);

        /* 低通滤波：抑制单行跳变引起的舵机抖动 */
        g_target_middle = CAR_FILTER_ALPHA * target
                        + (1.0f - CAR_FILTER_ALPHA) * g_target_middle;
        g_target_update_tick++;              // 通知中断：目标是新的、有效的
    }
    /* else：丢线/十字/全白，保持上一帧目标；中断里靠超时做停车保护 */

    return g_target_middle;
}

/*
 * 电机 + 舵机周期控制，放在 isr.c 的 PIT 中断里调用
 * 参数：无；周期由 CAR_CONTROL_PERIOD_MS 决定
 * 示例（isr.c）：
 * #include "car_control.h"
 * IFX_INTERRUPT(cc60_pit_ch0_isr, 0, CCU6_0_CH0_ISR_PRIORITY)
 * {
 *     interrupt_global_enable(0);
 *     pit_clear_flag(CCU60_CH0);
 *     car_control_isr();
 * }
 *
 * 注意：本函数只做输出，不做图像处理、不延时，保证中断够短。
 */
void car_control_isr(void)
{
    int    duty;
    int    servo_duty;
    float  steer;
    float  ratio;

    if (!g_car_run)
    {
        servo_set(CAR_SERVO_MIDDLE_PWM);
        motor_speed(0);
        return;
    }

    /* 摄像头不出图 / 连续丢线 -> 超时停车，防止保持旧目标一直冲 */
    if (g_target_update_tick != last_update_tick)
    {
        last_update_tick = g_target_update_tick;
        no_update_ticks  = 0;
    }
    else
    {
        no_update_ticks++;
        if (no_update_ticks > CAR_TARGET_TIMEOUT)
        {
            motor_speed(0);
            return;
        }
    }

    /* 1. 舵机：把图像算出的目标中线交给 PID，得到打角 pwm */
    servo_duty = servo_control(g_target_middle);

    /* 2. 电机：按打角量做左右轮差速，内侧慢外侧快
     *    duty_ratio_set(r) 里 L = duty*sqrt(r)，R = duty/sqrt(r)，r>1 时左轮更快。
     *    若实车上舵机打角方向与差速方向相反，把 CAR_DIFF_GAIN 改成负数即可。 */
    if (servo_duty >= CAR_SERVO_MIDDLE_PWM)
        steer = (float)(servo_duty - CAR_SERVO_MIDDLE_PWM) /
                (float)(CAR_SERVO_MAX_PWM - CAR_SERVO_MIDDLE_PWM);
    else
        steer = (float)(servo_duty - CAR_SERVO_MIDDLE_PWM) /
                (float)(CAR_SERVO_MIDDLE_PWM - CAR_SERVO_MIN_PWM);
    if (steer >  1.0f) steer =  1.0f;
    if (steer < -1.0f) steer = -1.0f;
    ratio = 1.0f + CAR_DIFF_GAIN * steer;
    if (ratio < 0.5f) ratio = 0.5f;
    duty_ratio_set(ratio);

    duty = g_motor_duty;
    direction_set(CAR_DIRECTION_FORWARD);
    motor_speed(duty);                       // 内部已做 0~10000 限幅
}

/*
 * 设置基础速度（可在主循环里按赛道类型动态调速）
 * 参数：duty:电机 pwm 占空比 0~10000
 */
void car_set_speed(int duty)
{
    if (duty < 0)     duty = 0;
    if (duty > 10000) duty = 10000;
    g_motor_duty = duty;
}

/*
 * 启动 / 停车开关
 * 参数：enable:非 0 运行，0 停车并让舵机回中
 */
void car_run_enable(uint8 enable)
{
    g_car_run = (uint8)(enable ? 1 : 0);
    if (!g_car_run)
    {
        servo_set(CAR_SERVO_MIDDLE_PWM);
        motor_speed(0);
    }
}

/*
 * 读取当前目标中线（调试/上位机观察用）
 */
float car_get_target_middle(void)
{
    return g_target_middle;
}
