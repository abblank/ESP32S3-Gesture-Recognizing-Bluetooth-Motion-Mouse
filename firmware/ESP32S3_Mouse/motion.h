#pragma once
/* ============================================================
 * 运动层：角度 -> 速度 -> 位移
 *   速度 = (角度 - 死区) * PX_PER_DEG * 灵敏度
 *   位移 = 速度 * dt，累积成整数后通过 HID 发出去
 * ============================================================ */

#include <stdint.h>

void motion_proc(void);         // 任务：10ms
void motion_test_proc(void);    // 任务：TEST_MODE != 0 时用

bool motion_is_paused(void);    // 中键单击：暂停 / 恢复
bool motion_is_frozen(void);    // 快速转头中，光标暂时冻结
void motion_toggle_pause(void);

/* 长按中键循环：指针 -> 滚动 -> 灵敏度 -> 指针 */
#define MV_POINTER   0
#define MV_SCROLL    1
#define MV_SENS      2

void    motion_cycle_mode(void);
uint8_t motion_mode(void);
bool    motion_is_scroll(void);
bool    motion_is_sens_mode(void);
void    motion_step_sens(int8_t dir);   // +1 加，-1 减（灵敏度模式下左右键调用）

void motion_cycle_sens(void);      // 灵敏度档位循环
float motion_sens_scale(void);     // 当前灵敏度倍数
void  motion_init(void);           // 从 flash 读回灵敏度
void  motion_set_sens_percent(uint8_t pct);   // 100 = 1.00x（PC 界面滑块下发）
uint8_t motion_sens_percent(void);
uint8_t motion_sens_index(void);
void motion_speed(float *vx, float *vy);   // 调试用，返回平滑后的速度
