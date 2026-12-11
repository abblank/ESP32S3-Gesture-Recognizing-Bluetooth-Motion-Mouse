#pragma once
/* ============================================================
 * 指示灯模板
 *
 * 想改灯效只动两处：
 *   1) led.cpp 最上面的 PATTERN[] 表 —— 每个状态一行：{颜色, 效果, 周期ms, 参数}
 *   2) LED_ST_xxx 枚举 —— 需要新状态时才加
 *
 * 效果说明：
 *   LED_EFFECT_SOLID   常亮       参数无效
 *   LED_EFFECT_BREATH  呼吸       参数 = 最暗时的亮度百分比 0~100
 *   LED_EFFECT_BLINK   闪烁       参数 = 亮灯占空比 1~99 (%)
 * ============================================================ */

#include <stdint.h>

typedef enum {
  LED_EFFECT_SOLID = 0,
  LED_EFFECT_BREATH,
  LED_EFFECT_BLINK,
  LED_EFFECT_CHASE      // 流水灯：颜色在色环上跑（单颗灯珠就用变色来表现流动）
} led_effect_t;

typedef struct {
  uint32_t     color;        // 0xRRGGBB
  led_effect_t effect;
  uint16_t     period_ms;    // 一个完整周期的时长（常亮忽略）
  uint8_t      param;        // 呼吸=最暗亮度%，闪烁=亮灯占空比%
} led_pattern_t;

typedef enum {
  LED_ST_BOOT = 0,   // 开机（等 IMU 初始化）
  LED_ST_CALI,       // 陀螺校准中
  LED_ST_ADV,        // 广播中未连接
  LED_ST_CONN,       // 已连接
  LED_ST_LOST,       // 刚断开
  LED_ST_ERROR,      // MPU 通信失败
  LED_ST_PAUSED,     // 鼠标已暂停（中键单击）
  LED_ST_LEARN,      // 手势录制中
  LED_ST_SCROLL,     // 滚动模式（流水灯）
  LED_ST_SENS,       // 灵敏度调节（绿灯闪）
  LED_ST_COUNT
} led_state_t;

void led_init(void);                 // 初始化灯带（setup 里调用）
void led_set_state(led_state_t s);   // 手动指定状态（暂停/学习等）
void led_follow_link(void);          // 交还给"连接状态自动管理"
led_state_t led_state_get(void);
void led_proc(void);                 // 任务：LED_REFRESH_MS
