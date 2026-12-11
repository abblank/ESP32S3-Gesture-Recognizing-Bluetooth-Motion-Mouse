#include <Arduino.h>

#include "led.h"
#include "config.h"
#include "sys_tick.h"
#include "hid_mouse.h"
#include "imu.h"
#include "dtw.h"
#include "motion.h"

#if RGB_TYPE == 1
  #include <Adafruit_NeoPixel.h>
  static Adafruit_NeoPixel strip(1, RGB_PIN, NEO_GRB + NEO_KHZ800);
#endif

/* ============================================================
 * 颜色（想换配色改这里）
 * ============================================================ */
#define C_WHITE     ((uint32_t)0xFFFFFF)
#define C_BLUE      ((uint32_t)0x0000FF)
#define C_GREEN     ((uint32_t)0x00FF00)
#define C_RED       ((uint32_t)0xFF0000)
#define C_MAGENTA   ((uint32_t)0xFF00FF)
#define C_YELLOW    ((uint32_t)0xFFB000)
#define C_PURPLE    ((uint32_t)0x8000FF)
#define C_CYAN      ((uint32_t)0x00FFFF)

/* ============================================================
 * 灯效表 —— 每个状态一行，顺序必须和 led_state_t 一致
 *   {颜色, 效果, 周期ms, 参数}
 * ============================================================ */
static const led_pattern_t PATTERN[LED_ST_COUNT] = {
  /* BOOT   开机等 IMU   */ { C_WHITE,   LED_EFFECT_SOLID,    0,  0   },
  /* CALI   校准中       */ { C_WHITE,   LED_EFFECT_BREATH, 2000, 40   },
  /* ADV    广播未连接   */ { C_BLUE,    LED_EFFECT_BREATH, 2000, 12   },
  /* CONN   已连接       */ { C_GREEN,   LED_EFFECT_SOLID,    0,  0   },
  /* LOST   刚断开       */ { C_RED,     LED_EFFECT_BLINK,   500, 50   },
  /* ERROR  MPU 故障     */ { C_MAGENTA, LED_EFFECT_BLINK,   100, 50   },
  /* PAUSED 鼠标暂停     */ { C_YELLOW,  LED_EFFECT_BREATH, 1200, 25   },
  /* LEARN  手势学习中   */ { C_PURPLE,  LED_EFFECT_BREATH,  400, 30   },
  /* SCROLL 滚动模式     */ { C_CYAN,    LED_EFFECT_CHASE,   800,  0 },
  /* SENS   灵敏度调节   */ { C_GREEN,   LED_EFFECT_BLINK,   400, 50 },
};

#define LOST_BLINK_TIMES   3

/* ============================================================
 * 内部状态
 * ============================================================ */
static led_state_t state      = LED_ST_BOOT;
static bool        manual     = false;   // true = 由 led_set_state 指定，不跟随连接状态
static uint32_t    stateSince = 0;
static uint32_t    lastDraw   = 0;
static bool        hadConn    = false;   // 是否连接过（用来判断"刚断开"）

/* ---------------- 底层写灯 ---------------- */
static void led_write(uint32_t color, uint8_t level)
{
  uint8_t r = (uint8_t)(((color >> 16) & 0xFF) * level / 255 * RGB_BRIGHTNESS / 255);
  uint8_t g = (uint8_t)(((color >>  8) & 0xFF) * level / 255 * RGB_BRIGHTNESS / 255);
  uint8_t b = (uint8_t)(( color        & 0xFF) * level / 255 * RGB_BRIGHTNESS / 255);
#if RGB_TYPE == 1
  strip.setPixelColor(0, strip.Color(r, g, b));
  strip.show();
#else
  ledcWrite(0, r); ledcWrite(1, g); ledcWrite(2, b);
#endif
}

void led_init(void)
{
#if RGB_TYPE == 1
  strip.begin();
  strip.setBrightness(255);      // 亮度已经在 led_write 里算，这里给满
  strip.clear();
  strip.show();
#else
  ledcSetup(0, 5000, 8); ledcSetup(1, 5000, 8); ledcSetup(2, 5000, 8);
  ledcAttachPin(RGB_PIN_R, 0); ledcAttachPin(RGB_PIN_G, 1); ledcAttachPin(RGB_PIN_B, 2);
#endif
  // 开机自检：白闪两下，确认灯珠/引脚没问题（看不到闪就是硬件或 RGB_PIN 不对）
  for (uint8_t i = 0; i < 2; ++i) {
    led_write(C_WHITE, 255);
    wait_tick(70);
    led_write(0, 0);
    wait_tick(70);
  }

  state      = LED_ST_BOOT;
  manual     = false;
  stateSince = sysTick;

  DBG("[LED] pattern num=%u, scroll.effect=%u, sens.effect=%u\n",
      (unsigned)LED_ST_COUNT,
      (unsigned)PATTERN[LED_ST_SCROLL].effect,
      (unsigned)PATTERN[LED_ST_SENS].effect);
}

void led_set_state(led_state_t s)
{
  if (s == state) return;
  state      = s;
  stateSince = sysTick;
  // 连接类状态交回自动管理，其余（暂停/学习）由调用者负责恢复
  manual = !(s == LED_ST_ADV || s == LED_ST_CONN || s == LED_ST_LOST);
}

void led_follow_link(void)
{
  manual     = false;
  state      = hid.isConnected() ? LED_ST_CONN : LED_ST_ADV;
  stateSince = sysTick;
}

led_state_t led_state_get(void) { return state; }

/* ---------------- 连接状态自动机 ---------------- */
static void link_update(void)
{
  bool conn = hid.isConnected();

  if (conn) {
    hadConn = true;
    if (state != LED_ST_CONN) { state = LED_ST_CONN; stateSince = sysTick; }
    return;
  }

  if (hadConn) {
    hadConn    = false;
    state      = LED_ST_LOST;
    stateSince = sysTick;
    return;
  }

  if (state == LED_ST_LOST) {
    // 闪够 LOST_BLINK_TIMES 次再回到广播呼吸
    uint32_t total = (uint32_t)PATTERN[LED_ST_LOST].period_ms * LOST_BLINK_TIMES;
    if ((uint32_t)(sysTick - stateSince) >= total) { state = LED_ST_ADV; stateSince = sysTick; }
    return;
  }

  if (state != LED_ST_ADV) { state = LED_ST_ADV; stateSince = sysTick; }
}

/* ---------------- 渲染 ---------------- */
// 色环取色：h = 0~255
static uint32_t hue_color(uint8_t h)
{
  uint8_t region = h / 43;
  uint8_t rem    = (uint8_t)((h - region * 43) * 6);
  uint8_t q = (uint8_t)(255 - rem), t = rem;
  uint8_t r = 0, g = 0, b = 0;

  switch (region) {
    case 0: r = 255; g = t;   b = 0;   break;
    case 1: r = q;   g = 255; b = 0;   break;
    case 2: r = 0;   g = 255; b = t;   break;
    case 3: r = 0;   g = q;   b = 255; break;
    case 4: r = t;   g = 0;   b = 255; break;
    default:r = 255; g = 0;   b = q;   break;
  }
  return ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
}

static void render(const led_pattern_t &p, uint32_t t)
{
  uint8_t level = 255;

  if (p.effect == LED_EFFECT_CHASE) {
    /* 流水灯：色相在色环上匀速转（多色、连续），叠一层正弦呼吸，
     * 没有任何跳变。color = hue(t)，亮度 = 120±135·sin */
    uint32_t period = p.period_ms ? p.period_ms : 3000;
    uint8_t  hue    = (uint8_t)((t % period) * 255 / period);

    float ph = (float)(t % 600) / 600.0f;                 // 0..1
    float s  = sinf(ph * 6.28318f);                       // -1..1
    uint8_t lv = (uint8_t)(120 + 135 * (0.5f + 0.5f * s));

    led_write(hue_color(hue), lv);
    return;
  }

  switch (p.effect) {
    case LED_EFFECT_SOLID:
      level = 255;
      break;

    case LED_EFFECT_BREATH: {
      uint32_t period = p.period_ms ? p.period_ms : 1000;
      uint32_t half   = period / 2;
      uint32_t phase  = t % period;
      uint8_t  k      = (phase < half) ? (uint8_t)(phase * 255 / half)
                                       : (uint8_t)((period - phase) * 255 / half);
      uint8_t  lo     = (uint8_t)((uint16_t)p.param * 255 / 100);
      level = (uint8_t)(lo + (uint32_t)(255 - lo) * k / 255);
      break;
    }

    case LED_EFFECT_BLINK: {
      uint32_t period = p.period_ms ? p.period_ms : 500;
      uint32_t on     = period * p.param / 100;
      level = ((t % period) < on) ? 255 : 0;
      break;
    }
  }

  led_write(p.color, level);
}

void led_proc(void)
{
  uint32_t now = sysTick;
  if ((uint32_t)(now - lastDraw) < LED_REFRESH_MS) return;
  lastDraw = now;

  // 正在录手势（学习/识别）优先显示，不管是按键触发还是 PC 命令触发
  if (dtw_busy()) {
    if (state != LED_ST_LEARN) { state = LED_ST_LEARN; manual = false; stateSince = now; }
    render(PATTERN[LED_ST_LEARN], now - stateSince);
    return;
  }
  // 录完了：回到暂停/连接状态
  if (state == LED_ST_LEARN) {
    if (motion_is_paused()) { state = LED_ST_PAUSED; manual = true; }
    else                    { led_follow_link(); }
    stateSince = now;
  }

#if TEST_MODE == 0
  // 校准中：校准一结束就交回连接状态（不管是开机校准还是组合键重新校准）
  if (state == LED_ST_CALI && !imu_cali_busy()) {
    led_follow_link();
  }
  // 开机阶段：等 IMU 就绪 / 报错
  else if (!manual && state == LED_ST_BOOT) {
    if (imu_cali_busy())      { state = LED_ST_CALI; stateSince = now; }
    else if (imu_is_ready())  { state = LED_ST_ADV;  stateSince = now; }
    else if (!imu_is_ok())    { state = LED_ST_ERROR; stateSince = now; }
  }
#else
  if (!manual && state == LED_ST_BOOT) { state = LED_ST_ADV; stateSince = now; }
#endif

  // 连接类状态自动维护
  if (!manual && (state == LED_ST_ADV || state == LED_ST_CONN || state == LED_ST_LOST))
    link_update();

  render(PATTERN[state], now - stateSince);
}
