#pragma once
/* ============================================================
 * 系统节拍 + 任务表调度
 *   - sysTick 由 1ms 硬件定时器中断累加，精确且与主循环无关
 *   - 任务表在 sys_tick.cpp 里，{函数, 周期ms, 上次执行}，周期 0 = 每轮都跑
 * ============================================================ */

#include <stdint.h>

extern volatile uint32_t sysTick;      // 开机以来的毫秒数（中断里 ++）

typedef struct {
  void     (*proc)(void);
  uint16_t interval;                   // 周期 ms，0 = 每次 system_proc 都执行
  uint32_t last;                       // 上次执行时的 sysTick
} task_t;

void sys_tick_init(void);              // setup() 里最先调用
void wait_tick(uint32_t ms);           // 等 ms 个节拍（只在初始化时用）
void system_proc(void);                // loop() 里反复调用
