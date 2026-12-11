#pragma once
/* ============================================================
 * DTW 手势：录制 + 模板匹配 + flash 存储
 *
 * 流程：
 *   中键长按  -> 录 2 秒手部轨迹，存成一条模板（写进 flash/NVS）
 *   中键双击  -> 录 2 秒，和所有模板算 DTW 距离，取最小的那个
 *                距离够小就发 PLAY_DONE(模板号)，PC 端执行对应操作
 *
 * 轨迹一个点 = (angle_x, angle_z)，单位 0.1 度，10ms 一个点，200 点 = 2 秒
 * ============================================================ */

#include <stdint.h>

#define DTW_SAMPLES       200      // 2 秒 @ 10ms
#define DTW_SAMPLE_MS     10
#define DTW_TEMPLATES     8        // 最多记 8 个手势

/* 识别阈值（归一化单位）：
 *   轨迹先做 z 归一化（减均值、除以 RMS），所以数值和角度大小无关。
 *   1.0 = 平均每点差一个"手势幅度"；越小越严。
 *   认不出就调大（400），误识别就调小（150）
 */
#define DTW_THRESHOLD     300.0f

/* 手势幅度下限（0.1 度 RMS）：录到的基本是静止就不算手势 */
#define DTW_MIN_RMS       25.0f

/* 存储格式版本：改了归一化方式就 +1，旧模板会自动作废 */
#define DTW_STORE_VER     2

void dtw_init(void);              // 挂 flash，载入模板
void dtw_learn_start(void);       // 中键长按：开始/提前结束学习
void dtw_replay(void);            // 中键双击：开始识别
bool dtw_busy(void);              // 正在录
void dtw_proc(void);              // 任务：DTW_SAMPLE_MS
void dtw_clear_all(void);         // 清空所有模板
void dtw_delete_slot(uint8_t slot);       // 删除某个槽位（0 起）
void dtw_learn_to_slot(uint8_t slot);     // 学到一个指定槽位（覆盖）
void dtw_send_slot(uint8_t slot);         // 把某槽位的轨迹分块发给 PC
void dtw_handle_command(const uint8_t *data, size_t len);   // HID 命令入口
void dtw_import_packet(const uint8_t *data, size_t len);    // 导入轨迹分包(0xFFE2)
void dtw_serial_proc(void);       // 任务：解析串口命令 "C <cmd> <slot>"
void dtw_start_sync(void);        // BLE 连上时把全部模板轨迹推给 PC
uint8_t dtw_mask(void);           // 哪些槽位有模板（bit0 = 1 号）
uint16_t dtw_sample_count(void);  // 当前录到多少点（调试用）
void dtw_set_done_hook(void (*hook)(void));   // 录完回调（恢复指示灯）
