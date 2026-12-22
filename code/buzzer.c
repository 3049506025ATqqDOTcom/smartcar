/*
 * buzzer.c
 *
 *  Created on: 2026年12月22日
 *      Author: wu
 *
 *  一次性非阻塞蜂鸣器驱动。
 *  计时基准：STM0 的 32 位自由运行计数器 TIM0（clock_init() 后已 100MHz 运行），
 *  (uint32)(now - start) 的无符号减法天然处理计数器回绕，单次延时需小于约 42.9s。
 *
 *  状态机：BZ_IDLE -> BZ_ON(响) -> BZ_GAP(静音) -> BZ_ON ... -> BZ_IDLE
 *  每个阶段只记录"开始时刻 + 持续 tick 数"，buzzer_poll() 到点才翻转一次 IO，
 *  平时快速返回，不占用 CPU、不阻塞主循环、不影响已有的 20ms PIT 控制中断。
 */
#include "buzzer.h"
#include "IfxStm.h"

typedef enum
{
    BZ_IDLE = 0,        // 空闲
    BZ_ON,              // 正在响
    BZ_GAP,             // 两声之间的间隔
} buzzer_phase_enum;

typedef struct
{
    uint8  phase;       // 当前阶段
    uint8  remain;      // 还剩几声
    uint32 on_ticks;    // 每声持续的 tick 数
    uint32 gap_ticks;   // 间隔的 tick 数
    uint32 start;       // 本阶段开始时的 TIM0 值
    uint32 ticks;       // 本阶段的 tick 长度
    uint32 ticks_per_ms;// 每毫秒的 tick 数（100MHz 时为 100000）
} buzzer_state_struct;

// beep() 可能从中断里调用，poll() 在主循环里执行，因此整体 volatile 防止编译器优化掉跨上下文的读写
static volatile buzzer_state_struct buzzer;

// 进入新阶段：最后写 phase，作为"状态已生效"的标志
static void buzzer_phase_start(uint8 phase, uint32 ticks)
{
    buzzer.start = IfxStm_getLower(&MODULE_STM0);
    buzzer.ticks = ticks;
    buzzer.phase = phase;
}

static void buzzer_stop(void)
{
    gpio_set_level(BUZZER_PIN, BUZZER_OFF_LEVEL);
    buzzer.phase  = BZ_IDLE;
    buzzer.remain = 0;
}

//-------------------------------------------------------------------------------------------------------------------
//  函数简介      蜂鸣器初始化
//  备注信息      须在 clock_init() 之后调用；默认输出关断电平
//-------------------------------------------------------------------------------------------------------------------
void buzzer_init(void)
{
    uint32 int_state;

    gpio_init(BUZZER_PIN, GPO, BUZZER_OFF_LEVEL, GPO_PUSH_PULL);

    int_state = interrupt_global_disable();
    buzzer.ticks_per_ms = (uint32)IfxStm_getFrequency(&MODULE_STM0) / 1000;
    if (buzzer.ticks_per_ms == 0) buzzer.ticks_per_ms = 100000;   // 100MHz 兜底
    buzzer.on_ticks  = 0;
    buzzer.gap_ticks = 0;
    buzzer.start     = 0;
    buzzer.ticks     = 0;
    buzzer_stop();
    interrupt_global_enable(int_state);
}

//-------------------------------------------------------------------------------------------------------------------
//  函数简介      触发一次鸣叫序列（立即返回，不等待）
//  参数说明      count            响几声，0 表示立即停止
//  参数说明      duration_ms      每声持续时长(ms)
//  备注信息      序列进行中再次调用会从头重启；可在中断里安全调用
//-------------------------------------------------------------------------------------------------------------------
void beep(uint8 count, uint16 duration_ms)
{
    uint32 int_state;
    uint32 on_ms  = duration_ms;
    uint32 gap_ms = BUZZER_GAP_MS;

    if (on_ms  > BUZZER_MAX_MS) on_ms  = BUZZER_MAX_MS;
    if (gap_ms > BUZZER_MAX_MS) gap_ms = BUZZER_MAX_MS;

    int_state = interrupt_global_disable();     // 保护与主循环 poll() 之间的竞态
    if (count == 0 || on_ms == 0)
    {
        buzzer_stop();
    }
    else
    {
        buzzer.on_ticks  = buzzer.ticks_per_ms * on_ms;
        buzzer.gap_ticks = buzzer.ticks_per_ms * gap_ms;
        buzzer.remain    = count;
        gpio_set_level(BUZZER_PIN, BUZZER_ON_LEVEL);
        buzzer_phase_start(BZ_ON, buzzer.on_ticks);
    }
    interrupt_global_enable(int_state);
}

//-------------------------------------------------------------------------------------------------------------------
//  函数简介      蜂鸣器状态机调度（已由 core0_main() 的 while(TRUE) 调用）
//  备注信息      未到点时只做一次 32 位减法比较即返回；到点才关中断做阶段切换
//-------------------------------------------------------------------------------------------------------------------
void buzzer_poll(void)
{
    uint32 now;
    uint32 int_state;

    now = IfxStm_getLower(&MODULE_STM0);
    if (buzzer.phase == BZ_IDLE || (uint32)(now - buzzer.start) < buzzer.ticks) return;

    int_state = interrupt_global_disable();
    if (buzzer.phase != BZ_IDLE && (uint32)(now - buzzer.start) >= buzzer.ticks)
    {
        if (buzzer.phase == BZ_ON)
        {
            gpio_set_level(BUZZER_PIN, BUZZER_OFF_LEVEL);
            if (buzzer.remain > 1)
            {
                buzzer.remain--;
                buzzer_phase_start(BZ_GAP, buzzer.gap_ticks);
            }
            else
            {
                buzzer.phase  = BZ_IDLE;
                buzzer.remain = 0;
            }
        }
        else                                    // BZ_GAP 到点，开始下一声
        {
            gpio_set_level(BUZZER_PIN, BUZZER_ON_LEVEL);
            buzzer_phase_start(BZ_ON, buzzer.on_ticks);
        }
    }
    interrupt_global_enable(int_state);
}
