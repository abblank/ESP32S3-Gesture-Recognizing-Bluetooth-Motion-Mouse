#include <Arduino.h>

#include "actions.h"
#include "config.h"
#include "sys_tick.h"
#include "buttons.h"
#include "hid_mouse.h"
#include "motion.h"
#include "imu.h"
#include "led.h"
#include "dtw.h"

/* ============================================================
 * 按键 -> HID 位
 * ============================================================ */
static bool     scrollHeldL = false;
static bool     scrollHeldR = false;
static uint32_t nextAutoScroll = 0;

static uint8_t hidBitOf(uint8_t btn)
{
  switch (btn) {
    case BTN_LEFT:  return HID_LEFT;
    case BTN_MID:   return HID_MIDDLE;
    default:        return HID_RIGHT;
  }
}

/* ============================================================
 * 基础物理层：按下/松开直接转发 HID，保证能拖拽
 * ============================================================ */
static void hid_press_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)g; (void)heldMs;

  // 先在自定义报告里上报按键（电脑端监视器靠它显示，不依赖系统吃不到的鼠标集合）
  hid.sendGesture(HID_EVT_BTN, hidBitOf(btn), 1, btn);

  if (btn == BTN_MID) return;      // 中键是纯功能键：不发给电脑

  if (motion_is_scroll()) {
    // 滚动模式：左键向上滚、右键向下滚；按住会按 SCROLL_HOLD_MS 的节奏慢慢滚
    hid.move(0, 0, (btn == BTN_LEFT) ? 1 : -1);

    if (btn == BTN_LEFT) scrollHeldL = true;
    else                 scrollHeldR = true;
    nextAutoScroll = sysTick + SCROLL_HOLD_DELAY_MS;
    return;
  }

  if (motion_is_sens_mode()) {
    // 灵敏度模式：左键减、右键加，不发点击；按住会连续调
    motion_step_sens(btn == BTN_LEFT ? -1 : +1);

    if (btn == BTN_LEFT) scrollHeldL = true;
    else                 scrollHeldR = true;
    nextAutoScroll = sysTick + SENS_HOLD_DELAY_MS;
    return;
  }

  hid.press(hidBitOf(btn));
}

static void hid_release_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)g; (void)heldMs;

  hid.sendGesture(HID_EVT_BTN, hidBitOf(btn), 0, btn);

  if (btn == BTN_MID) return;

  if (motion_is_scroll()) {        // 滚动模式：只清按住状态，不发 HID 松开
    if (btn == BTN_LEFT) scrollHeldL = false;
    else                 scrollHeldR = false;
    return;
  }

  if (motion_is_sens_mode()) {         // 灵敏度模式：只清按住状态
    if (btn == BTN_LEFT) scrollHeldL = false;
    else                 scrollHeldR = false;
    return;
  }

  hid.release(hidBitOf(btn));
}

static void cancel_all_callback(void)
{
  hid.releaseAll();
}

/* 按当前模式设置指示灯：指针=连接灯，滚动=流水灯，灵敏度=绿灯闪 */
static void apply_mode_led(void)
{
  if (motion_is_paused()) { led_set_state(LED_ST_PAUSED); return; }

  switch (motion_mode()) {
    case MV_SCROLL: led_set_state(LED_ST_SCROLL); break;
    case MV_SENS:   led_set_state(LED_ST_SENS);   break;
    default:        led_follow_link();            break;
  }
}

/* ============================================================
 * 中键（功能键）
 *   单按    -> 暂停 / 恢复鼠标（方便把手挪回舒服的位置）
 *   长按    -> 学习手势（DTW 录制）
 *   双击    -> 识别手势（DTW 回放）
 * ============================================================ */
static void mid_click_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)btn; (void)g; (void)heldMs;

  motion_toggle_pause();

  if (motion_is_paused()) {
    led_set_state(LED_ST_PAUSED);
    hid.sendGesture(HID_EVT_PAUSE);
  } else {
    apply_mode_led();                 // 恢复时按当前模式亮灯，不用回到默认
    hid.sendGesture(HID_EVT_RESUME);
  }
}

static void mid_long_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)btn; (void)g; (void)heldMs;

  motion_cycle_mode();               // 长按中键：指针 -> 滚动 -> 灵敏度 -> 指针
  apply_mode_led();

  DBG("[MODE] %s, sens=%u%%\n",
      motion_is_scroll() ? "SCROLL" : (motion_is_sens_mode() ? "SENS" : "POINTER"),
      (unsigned)motion_sens_percent());
}

static void mid_double_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)btn; (void)g; (void)heldMs;

  dtw_replay();                      // 指示灯同上
}

// 左+中：清空所有手势模板
static void combo_clear_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)btn; (void)g; (void)heldMs;
  dtw_clear_all();
  led_follow_link();
}

/* ============================================================
 * 组合键
 * ============================================================ */
static void combo_recal_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)btn; (void)g; (void)heldMs;
  if (!imu_is_ok()) return;
  imu_cali_start();
  led_set_state(LED_ST_CALI);
}

static void combo_status_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)btn; (void)g; (void)heldMs;

  float vx = 0, vy = 0;
  motion_speed(&vx, &vy);
  DBG("[STAT] conn=%d pause=%d frozen=%d led=%d ang=(%.1f,%.1f) v=(%.0f,%.0f) dtw=%u\n",
      hid.isConnected(), motion_is_paused(), motion_is_frozen(), (int)led_state_get(),
      imu_angle_x(), imu_angle_z(), vx, vy, (unsigned)dtw_sample_count());
}

/* ============================================================
 * 预留的空回调（想用就把 registerDefaultGestures 里对应行打开）
 * ============================================================ */
static void left_click_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)btn; (void)g; (void)heldMs;
  // TODO: 左键单击的附加动作
}

static void left_double_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)btn; (void)g; (void)heldMs;
  // TODO: 左键双击
}

static void left_hold_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)btn; (void)g; (void)heldMs;
  // TODO: 左键长按（拖拽锁定之类）
}

static void sens_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)btn; (void)g; (void)heldMs;
  motion_cycle_sens();
}

static void scroll_callback(uint8_t btn, Gesture g, uint32_t heldMs)
{
  (void)btn; (void)g; (void)heldMs;
  motion_cycle_mode();
}

/* 录制结束后把灯恢复成连接状态 */
static void dtw_done_callback(void)
{
  led_follow_link();
}

/* 滚轮模式下按住左右键：按固定节奏慢慢滚 */
void actions_proc(void)
{
  // 灵敏度模式下按住左右键 = 连续加减
  if (motion_is_sens_mode()) {
    if (!scrollHeldL && !scrollHeldR) return;

    uint32_t t = sysTick;
    if ((int32_t)(t - nextAutoScroll) < 0) return;

    motion_step_sens(scrollHeldL ? -1 : +1);
    nextAutoScroll = t + SENS_HOLD_MS;
    return;
  }

  if (!motion_is_scroll()) {
    scrollHeldL = scrollHeldR = false;
    return;
  }
  if (!scrollHeldL && !scrollHeldR) return;

  uint32_t now = sysTick;
  if ((int32_t)(now - nextAutoScroll) < 0) return;

  hid.move(0, 0, scrollHeldL ? 1 : -1);
  nextAutoScroll = now + SCROLL_HOLD_MS;
}

/* ============================================================
 * 默认绑定表
 * ============================================================ */
void actions_init(void)
{
  // 1) 物理层：三键直通 HID
  buttons_bind_all_press(hid_press_callback, hid_release_callback);
  buttons_set_cancel_hook(cancel_all_callback);

  // 2) 中键 = 功能键
  buttons_bind(BTN_MID, G_CLICK,        mid_click_callback);
  buttons_bind(BTN_MID, G_LONG_PRESS,   mid_long_callback);
  buttons_bind(BTN_MID, G_DOUBLE_CLICK, mid_double_callback);

  // 3) 组合键
  buttons_bind(BTN_LEFT, G_COMBO_LR, combo_recal_callback);    // 左+右：重新校准
  buttons_bind(BTN_MID,  G_COMBO_MR, combo_status_callback);   // 中+右：打印状态
  buttons_bind(BTN_LEFT, G_COMBO_LM, combo_clear_callback);    // 左+中：清空手势模板

  // 4) 预留（想启用就把注释打开）
  // buttons_bind(BTN_LEFT,  G_CLICK,        left_click_callback);
  // buttons_bind(BTN_LEFT,  G_DOUBLE_CLICK, left_double_callback);
  // buttons_bind(BTN_LEFT,  G_LONG_PRESS,   left_hold_callback);
  // buttons_bind(BTN_RIGHT, G_DOUBLE_CLICK, sens_callback);    // 右键双击：切灵敏度
  // buttons_bind(BTN_RIGHT, G_LONG_PRESS,   scroll_callback);  // 右键长按：切滚轮

  dtw_set_done_hook(dtw_done_callback);
  motion_init();
  dtw_init();
}
