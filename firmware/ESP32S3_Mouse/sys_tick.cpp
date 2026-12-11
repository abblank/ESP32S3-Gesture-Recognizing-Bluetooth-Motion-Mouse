#include <Arduino.h>
#include "sys_tick.h"
#include "config.h"

#include "buttons.h"
#include "imu.h"
#include "motion.h"
#include "led.h"
#include "dtw.h"
#include "actions.h"

/* ============================================================
 * 1ms 硬件节拍
 * ============================================================ */

volatile uint32_t sysTick = 0;

// 中断里只做计数，绝不调用 Serial / I2C / BLE
static void IRAM_ATTR sys_tick_callback(void)
{
  sysTick++;
}

void sys_tick_init(void)
{
  hw_timer_t *t = timerBegin(0, 80, true);   // APB 80MHz / 80 = 1MHz，1 count = 1us
  timerAttachInterrupt(t, &sys_tick_callback, true);
  timerAlarmWrite(t, 1000, true);            // 1000us 溢出一次 = 1ms，自动重装
  timerAlarmEnable(t);
}

void wait_tick(uint32_t ms)
{
  uint32_t t = sysTick;
  while ((uint32_t)(sysTick - t) < ms) { }
}

/* ============================================================
 * 任务表：{执行函数, 周期ms, 上次执行}
 *   周期写在这里就够了，任务函数内部不要再自己掐表
 * ============================================================ */

static task_t task[] = {
#if TEST_MODE == 0
  { buttons_proc,   2,                 0 },   // 按键去抖 + 手势状态机
  { imu_cali_proc,  CALI_PERIOD_MS,    0 },   // 零偏采样（只在校准期间干活）
  { imu_proc,       SAMPLE_PERIOD_MS,  0 },   // 读 MPU + 姿态解算
  { imu_log_proc,   500,               0 },   // 空闲时输出 LOG
#else
  { buttons_proc,   2,                 0 },
  { motion_test_proc, TEST_PERIOD_MS,  0 },   // 测试模式：不依赖 IMU
#endif
  { motion_proc,    10,                0 },   // 角度 -> 速度 -> 位移
  { dtw_proc,       DTW_SAMPLE_MS,     0 },   // 手势轨迹录制（只在录制时干活）
  { dtw_serial_proc, 20,               0 },   // 串口命令："C <cmd> <slot>"
  { led_proc,       LED_REFRESH_MS,    0 },   // 灯效 + 连接状态
  { actions_proc,   20,                0 },   // 滚轮模式：按住左右键连续滚动
};

static const uint16_t task_total = sizeof(task) / sizeof(task[0]);

void system_proc(void)
{
  const uint32_t now = sysTick;

  for (uint16_t i = 0; i < task_total; ++i) {
    if ((uint32_t)(now - task[i].last) >= task[i].interval) {
      task[i].last += task[i].interval;                 // 固定节拍累加，长跑不漂移
      if ((uint32_t)(now - task[i].last) >= task[i].interval)
        task[i].last = now;                             // 落后超过一整拍（被阻塞）就重新对齐
      task[i].proc();
    }
  }
}
