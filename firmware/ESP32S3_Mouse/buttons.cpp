#include <Arduino.h>
#include "buttons.h"
#include "config.h"
#include "sys_tick.h"

/* ============================================================
 * 每个按键一个非阻塞状态机
 * ============================================================ */

struct BtnFsm {
  uint8_t  pin;
  bool     raw;           // 最近一次电平（未去抖）
  bool     level;         // 去抖后的状态, true = 按下
  uint32_t rawAt;         // 电平变化时刻
  uint32_t pressAt;       // 本次按下时刻
  uint32_t releaseAt;     // 本次松开时刻
  bool     longFired;     // 长按已触发
  uint32_t lastRepeatAt;  // 上次重复触发时刻
  bool     pendingClick;  // 松开后等待单击确认
  bool     suppressClick; // 双击/组合后不再补发单击
};

static BtnFsm g_btn[BTN_COUNT] = {
  { BTN_PIN_LEFT,   false, false, 0, 0, 0, false, 0, false, false },
  { BTN_PIN_MIDDLE, false, false, 0, 0, 0, false, 0, false, false },
  { BTN_PIN_RIGHT,  false, false, 0, 0, 0, false, 0, false, false },
};

static GestureCallback g_bind[BTN_COUNT][G_COUNT];
static void (*g_cancelHook)(void) = nullptr;

void buttons_init(void)
{
  pinMode(BTN_PIN_LEFT, INPUT_PULLUP);
  pinMode(BTN_PIN_MIDDLE, INPUT_PULLUP);
  pinMode(BTN_PIN_RIGHT, INPUT_PULLUP);
}

bool buttons_bind(uint8_t btn, Gesture g, GestureCallback cb)
{
  if (btn >= BTN_COUNT || g >= G_COUNT) return false;
  g_bind[btn][g] = cb;
  return true;
}

void buttons_bind_all_press(GestureCallback on_press, GestureCallback on_release)
{
  for (uint8_t b = 0; b < BTN_COUNT; ++b) {
    buttons_bind(b, G_PRESS, on_press);
    buttons_bind(b, G_RELEASE, on_release);
  }
}

void buttons_set_cancel_hook(void (*hook)(void))
{
  g_cancelHook = hook;
}

static void dispatchGesture(uint8_t btn, Gesture g, uint32_t heldMs)
{
  if (btn >= BTN_COUNT || g >= G_COUNT) return;
  GestureCallback cb = g_bind[btn][g];
  if (cb) cb(btn, g, heldMs);
}

static bool readPressed(uint8_t btn)
{
  bool lv = digitalRead(g_btn[btn].pin);
  return BTN_ACTIVE_LOW ? (lv == LOW) : (lv == HIGH);
}

// 另一颗键是否已经按住，且按下时刻在组合窗口内
static int comboPartner(uint8_t btn, uint32_t now)
{
  for (uint8_t i = 0; i < BTN_COUNT; i++) {
    if (i == btn) continue;
    if (g_btn[i].level && (now - g_btn[i].pressAt) <= COMBO_WINDOW_MS) return i;
  }
  return -1;
}

static Gesture comboGesture(uint8_t a, uint8_t b)
{
  if ((a == BTN_LEFT && b == BTN_MID) || (a == BTN_MID && b == BTN_LEFT))
    return G_COMBO_LM;
  if ((a == BTN_LEFT && b == BTN_RIGHT) || (a == BTN_RIGHT && b == BTN_LEFT))
    return G_COMBO_LR;
  return G_COMBO_MR;   // 中+右
}

static void onPressEdge(uint8_t b, uint32_t now)
{
  BtnFsm &f = g_btn[b];
  f.pressAt      = now;
  f.longFired    = false;
  f.lastRepeatAt = now;

  bool wasPending = f.pendingClick;
  f.pendingClick = false;

  // 组合键：第二键不再单独发按下，避免多出一次瞬时点击
  int partner = comboPartner(b, now);
  if (partner >= 0) {
    Gesture g = comboGesture(b, (uint8_t)partner);
    if (g_btn[0].level && g_btn[1].level && g_btn[2].level) g = G_COMBO_ALL;

    dispatchGesture(b, g, 0);

    f.suppressClick = true;
    f.longFired = true;
    g_btn[partner].suppressClick = true;
    g_btn[partner].pendingClick  = false;
    g_btn[partner].longFired     = true;

    if (g_cancelHook) g_cancelHook();
    DBG("[GEST] combo %d (btn %d + %d)\n", (int)g, b, partner);
    return;
  }

  // 物理按下永远转发给 HID：双击的"第二下"也必须真的按下去，
  // 否则主机的输入栈只看到一次点击，永远不会触发系统双击
  dispatchGesture(b, G_PRESS, 0);

  // 上一次单击还在等待期 -> 再补一个双击事件（附加语义，不动 HID）
  if (wasPending) {
    dispatchGesture(b, G_DOUBLE_CLICK, 0);
    f.suppressClick = true;      // 双击之后不再补发单击
  }
}

static void onReleaseEdge(uint8_t b, uint32_t now)
{
  BtnFsm &f = g_btn[b];
  f.releaseAt = now;
  dispatchGesture(b, G_RELEASE, now - f.pressAt);

  if (f.longFired) {          // 长按过，不再产生单击
    f.suppressClick = false;
    return;
  }
  if (f.suppressClick) {      // 双击第二下 / 组合键
    f.suppressClick = false;
    return;
  }
  f.pendingClick = true;
}

static void buttonTick(uint8_t b, uint32_t now)
{
  BtnFsm &f = g_btn[b];

  bool pressedNow = readPressed(b);
  if (pressedNow != f.raw) {
    f.raw   = pressedNow;
    f.rawAt = now;
  }

  // 去抖
  if (f.raw != f.level && (now - f.rawAt) >= BTN_DEBOUNCE_MS) {
    f.level = f.raw;
    if (f.level) onPressEdge(b, now);
    else         onReleaseEdge(b, now);
  }

  // 长按 / 长按后重复
  if (f.level) {
    uint32_t held = now - f.pressAt;
    if (!f.longFired && held >= GESTURE_LONG_MS) {
      f.longFired    = true;
      f.lastRepeatAt = now;
      dispatchGesture(b, G_LONG_PRESS, held);
    } else if (f.longFired && (now - f.lastRepeatAt) >= GESTURE_REPEAT_MS) {
      f.lastRepeatAt = now;
      dispatchGesture(b, G_HOLD_REPEAT, held);
    }
  }

  // 单击确认超时
  if (f.pendingClick && (now - f.releaseAt) >= GESTURE_CLICK_MS) {
    f.pendingClick = false;
    dispatchGesture(b, G_CLICK, f.releaseAt - f.pressAt);
  }
}

void buttons_proc(void)
{
  const uint32_t now = sysTick;
  for (uint8_t i = 0; i < BTN_COUNT; i++) buttonTick(i, now);
}
