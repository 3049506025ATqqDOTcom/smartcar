/*
 * buzzer.h
 *
 *  Created on: 2026年12月22日
 *      Author: wu
 *
 *  非阻塞蜂鸣器：buzzer_init() 初始化，beep(count, duration) 触发鸣叫。
 *  计时用 STM0 的自由运行计数器（100MHz），由 buzzer_poll() 推进状态机，
 *  无忙等、不新增中断，CPU0 主循环已经调用 buzzer_poll()，其它程序不受影响。
 *
 *  跨核安全：beep() 可在 CPU0/CPU1 或中断里调用，与 CPU0 的 buzzer_poll() 之间
 *  由 iLLD 核间自旋锁（CMPSWAP.W）+ 本核中断屏蔽保护；状态机与 GPIO 只由 poll 推进。
 *  注意 buzzer_poll() 必须固定在同一个核的主循环里持续调用，不要在多个核都调。
 *
 *  用法：buzzer_init();          // 初始化一次，须在 clock_init() 之后
 *        beep(3, 100);           // 滴 3 声，每声 100ms，间隔 BUZZER_GAP_MS
 *        beep(0, 0);             // 立即停止（若正在响）
 */

#ifndef CODE_BUZZER_H_
#define CODE_BUZZER_H_

#include "zf_common_typedef.h"
#include "zf_common_interrupt.h"
#include "zf_driver_gpio.h"

//====================================================硬件配置====================================================
#define BUZZER_PIN          P11_11         // 蜂鸣器引脚
#define BUZZER_ON_LEVEL     1              // 有效电平：高电平响；低电平触发的蜂鸣器改成 0
#define BUZZER_OFF_LEVEL    (1 - BUZZER_ON_LEVEL)
#define BUZZER_GAP_MS       100u            // 两声之间的静音时长(ms)
#define BUZZER_MAX_MS       20000u         // 单次时长上限，保证 tick 数不溢出 32 位计数器
//====================================================硬件配置====================================================

//====================================================函数声明====================================================
void buzzer_init (void);                            // 初始化引脚与内部状态
void beep        (uint8 count, uint16 duration_ms); // 响 count 声，每声 duration_ms 毫秒，非阻塞
void buzzer_poll (void);                            // 内部调度：已由 CPU0 主循环调用，无需手动调用
//====================================================函数声明====================================================

#endif /* CODE_BUZZER_H_ */
