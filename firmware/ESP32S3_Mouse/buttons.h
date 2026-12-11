#pragma once
/* ============================================================
 * 按键层：电平 -> 去抖 -> 手势状态机 -> Gesture 事件
 *   只负责"发生了什么事"，不关心"要做什么"（那是 actions.cpp）
 * ============================================================ */

#include <stdint.h>

enum BtnId : uint8_t {
  BTN_LEFT = 0,
  BTN_MID = 1,
  BTN_RIGHT = 2,
  BTN_COUNT = 3
};

enum Gesture : uint8_t {
  G_PRESS = 0,        // 物理按下
  G_RELEASE,          // 物理松开
  G_CLICK,            // 单击（松开后 GESTURE_CLICK_MS 内没有第二下）
  G_DOUBLE_CLICK,     // 双击
  G_LONG_PRESS,       // 长按（按住超过 GESTURE_LONG_MS，只触发一次）
  G_HOLD_REPEAT,      // 长按后继续按住，每 GESTURE_REPEAT_MS 一次
  G_COMBO_LM,         // 左+中
  G_COMBO_LR,         // 左+右
  G_COMBO_MR,         // 中+右
  G_COMBO_ALL,        // 三键
  G_COUNT
};

// 回调签名：(哪个键, 什么手势, 按住多久 ms)
typedef void (*GestureCallback)(uint8_t btn, Gesture g, uint32_t heldMs);

void buttons_init(void);
void buttons_proc(void);                                   // 任务：2ms
bool buttons_bind(uint8_t btn, Gesture g, GestureCallback cb);   // 传 nullptr 解绑
void buttons_bind_all_press(GestureCallback on_press, GestureCallback on_release);

// 组合键成立时用来清掉所有 HID 按下状态（由 actions 注册）
void buttons_set_cancel_hook(void (*hook)(void));
