#pragma once
/* ============================================================
 * 传感器层：MPU6050 -> 零偏 -> Mahony -> 两个控制角
 *   angle_x : 前后方向角度（度）
 *   angle_z : 左右方向角度（度）
 * ============================================================ */

#include <stdint.h>

bool imu_init(void);          // Wire + 复位配置 + 校验 ID，失败返回 false
bool imu_is_ok(void);         // 芯片在线
bool imu_is_ready(void);      // 零偏校准完成，角度可用

void imu_cali_start(void);    // 发起零偏校准（非阻塞）
bool imu_cali_busy(void);
void imu_cali_proc(void);     // 任务：CALI_PERIOD_MS 采样一次
void imu_proc(void);          // 任务：SAMPLE_PERIOD_MS 读数据 + 姿态
void imu_log_proc(void);      // 任务：500ms 打印

float imu_angle_x(void);      // 控制角：前后
float imu_angle_z(void);      // 控制角：左右
float imu_ang_speed_dps(void); // 参与控制的两个轴(gx,gz)的合成角速度，度/秒
float imu_gyro_dps_x(void);    // 上下轴角速度（度/秒）
float imu_gyro_dps_z(void);    // 左右轴角速度（度/秒）
float imu_pitch(void);        // 原始欧拉角，调试用
float imu_roll(void);
