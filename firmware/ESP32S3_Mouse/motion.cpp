#include <Arduino.h>
#include <Preferences.h>
#include <math.h>

#include "motion.h"
#include "config.h"
#include "sys_tick.h"
#include "imu.h"
#include "hid_mouse.h"

/* ============================================================
 * 状态
 * ============================================================ */
static bool    paused  = false;      // 中键单击切换
static uint8_t g_mode  = MV_POINTER; // 长按中键循环：指针 / 滚动 / 灵敏度
static uint8_t sensIndex  = SENS_DEFAULT;

static const float SENS_SCALE[SENS_LEVELS] = { 1.0f, 1.8f, 3.0f };

static uint8_t sensPercent = 100;    // PC 滑块设置的倍率（100 = 1.00x），和档位相乘
static Preferences prefs;

static float vxSmooth = 0, vySmooth = 0;   // 等效速度（只给日志）
static float accX = 0, accY = 0;          // 位移累积（不足 1px 的部分）
static float accWheel = 0;
static float wheelVel = 0;               // 平滑后的滚轮速度（格/秒）
static float lastAngX = 0, lastAngZ = 0;  // 上一拍参与映射的角度（差分基准）
static bool  fastFrozen = false;          // 正在快速转头 -> 光标冻结

/* ============================================================ */
bool motion_is_paused(void)   { return paused; }
bool motion_is_frozen(void)   { return fastFrozen; }
bool motion_is_scroll(void)   { return g_mode == MV_SCROLL; }
bool motion_is_sens_mode(void){ return g_mode == MV_SENS; }
uint8_t motion_mode(void)     { return g_mode; }

void motion_cycle_mode(void)
{
  g_mode = (uint8_t)((g_mode + 1) % 3);

  accX = accY = 0;
  accWheel = 0;
  wheelVel = 0;
  lastAngX = imu_angle_x();      // 切模式先对齐基准，避免跳一下
  lastAngZ = imu_angle_z();

  static const char *names[3] = { "POINTER", "SCROLL", "SENS" };
  DBG("[MOTION] mode -> %s\n", names[g_mode]);
}

void motion_step_sens(int8_t dir)
{
  int16_t v = (int16_t)sensPercent + (dir > 0 ? 5 : -5);
  if (v < 10)  v = 10;
  if (v > 255) v = 255;

  motion_set_sens_percent((uint8_t)v);
  hid.sendGesture(HID_EVT_SENS, (uint8_t)v);   // 同步给 PC
}
uint8_t motion_sens_index(void) { return sensIndex; }

void motion_toggle_pause(void)
{
  paused = !paused;
  vxSmooth = vySmooth = 0;
  accX = accY = 0;
  accWheel = 0;
  wheelVel = 0;
  lastAngX = imu_angle_x();          // 恢复时把基准对齐到当前姿态，不会跳一下
  lastAngZ = imu_angle_z();
  DBG("[MOTION] %s\n", paused ? "暂停" : "恢复");
}


void motion_cycle_sens(void)
{
  sensIndex = (sensIndex + 1) % SENS_LEVELS;
  DBG("[MOTION] sens=x%.1f\n", SENS_SCALE[sensIndex]);
}

float motion_sens_scale(void) { return SENS_SCALE[sensIndex] * sensPercent / 100.0f; }

void motion_init(void)
{
  prefs.begin("cfg", false);
  sensPercent = prefs.getUChar("sens", 100);
  if (sensPercent < 10) sensPercent = 10;
  DBG("[MOTION] 灵敏度 %.2fx（flash 读回）\n", sensPercent / 100.0f);
}

void motion_set_sens_percent(uint8_t pct)
{
  if (pct < 10) pct = 10;
  sensPercent = pct;
  prefs.putUChar("sens", pct);
  DBG("[MOTION] 灵敏度设为 %.2fx\n", pct / 100.0f);
}

uint8_t motion_sens_percent(void) { return sensPercent; }

void motion_speed(float *vx, float *vy)
{
  if (vx) *vx = vxSmooth;
  if (vy) *vy = vySmooth;
}

/* 小角速度软拐点：替代死区
 *   g(w) = 1 + C * (1 - w/W)^2   (w < W)
 *   g(w) = 1                     (w >= W)
 * 在 w = W 处 g = 1、g' = 0，所以增益曲线和线性段斜率连续。
 */
static float knee_gain(float dps)
{
  float a = fabsf(dps);

  if (a < KNEE_FLOOR_DPS) return 0.0f;

  float x = a / KNEE_DPS;
  if (x >= 1.0f) return 1.0f;

  float k = 1.0f - x;
  return 1.0f + KNEE_CURVE_C * k * k;
}

/* ============================================================
 * 主任务：角度 -> 速度 -> 位移
 * ============================================================ */
void motion_proc(void)
{
  static uint32_t lastTick = 0;
  float dt = (uint32_t)(sysTick - lastTick) / 1000.0f;
  lastTick = sysTick;
  if (dt <= 0.0f || dt > 0.05f) dt = 0.01f;

  // 两个控制角（轴的选择和方向宏都在 config.h）
  float ax = imu_angle_x();
  float az = imu_angle_z();
#if INVERT_X
  ax = -ax;
#endif
#if INVERT_Z
  az = -az;
#endif

  // 不再对角度做死区，角度的柔化改为按角速度做（见下面的 knee_gain）
  float degX = ax;
  float degZ = az;
  float gainX = knee_gain(imu_gyro_dps_x());   // 上下轴
  float gainZ = knee_gain(imu_gyro_dps_z());   // 左右轴

  // 暂停 / 没连上 / 没校准：只同步基准角，不发位移（恢复时不会跳一下）
  if (paused || !imu_is_ready() || !hid.isConnected()) {
    lastAngX = degX;
    lastAngZ = degZ;
    fastFrozen = false;
    vxSmooth = vySmooth = 0;
    return;
  }

  // ---- 快速转头保护：转得快说明在调姿势，先冻住光标 ----
  float speed = imu_ang_speed_dps();
  if (!fastFrozen && speed > FAST_TURN_DPS) {
    fastFrozen = true;
    DBG("[MOTION] 快速转头 %.0f dps，冻结光标\n", speed);
  } else if (fastFrozen && speed < FAST_TURN_DPS * FAST_TURN_RELEASE) {
    fastFrozen = false;
    DBG("[MOTION] 转头结束，从当前角度继续\n");
  }

  if (fastFrozen) {
    lastAngX = degX;          // 基准跟着走，解冻时不产生位移
    lastAngZ = degZ;
    vxSmooth = vySmooth = 0;
    return;
  }

  // ---- 核心映射：角度的变化量 -> 位移 ----
  // 位移 = K * Δ角度，而 Δ角度 = 角速度 * dt，
  // 所以等价于"角速度 * 系数 -> 鼠标速度"，也等价于"角度 * 系数 -> 鼠标位置"：
  // 倾斜保持不动 -> 角度不变 -> 光标停住；手腕转一下 -> 按转动量走一段。
  float sens = motion_sens_scale();      // 档位 × PC 滑块倍率

  if (g_mode == MV_SCROLL) {
    // 角度变化率 -> 滚轮速度（格/秒），再做一次平滑，
    // 这样出格是均匀的，不会某一拍突然蹦好几格
    float rate = (degX - lastAngX) / SCROLL_DEG_PER_STEP / dt;
    lastAngX = degX;
    lastAngZ = degZ;

    wheelVel += (rate - wheelVel) * SCROLL_SMOOTH_ALPHA;

    accWheel += wheelVel * dt;
    int steps = (int)accWheel;
    if (steps >  SCROLL_MAX_STEPS) steps =  SCROLL_MAX_STEPS;
    if (steps < -SCROLL_MAX_STEPS) steps = -SCROLL_MAX_STEPS;
    accWheel -= steps;
    if (steps) hid.move(0, 0, (int8_t)steps);
    return;
  }

  // 光标横向(X)由左右角决定，纵向(Y)由上下角决定，各自乘本轴的角速度增益
  float dxf = (degZ - lastAngZ) * PX_PER_DEG * sens * gainZ;   // 左右 -> X
  float dyf = (degX - lastAngX) * PX_PER_DEG * sens * gainX;   // 上下 -> Y
  lastAngX = degX;
  lastAngZ = degZ;

  // 单次变化太大（比如从暂停恢复、或者手抖）就限一下
  float lim = MAX_SPEED_PX_S * dt;
  if (dxf >  lim) dxf =  lim;
  if (dxf < -lim) dxf = -lim;
  if (dyf >  lim) dyf =  lim;
  if (dyf < -lim) dyf = -lim;

  vxSmooth = dxf / dt;          // 等效速度，给状态日志看
  vySmooth = dyf / dt;

  accX += dxf;
  accY += dyf;

  int stepX = (int)accX;
  int stepY = (int)accY;
  if (stepX >  MAX_STEP_PER_REPORT) stepX =  MAX_STEP_PER_REPORT;
  if (stepX < -MAX_STEP_PER_REPORT) stepX = -MAX_STEP_PER_REPORT;
  if (stepY >  MAX_STEP_PER_REPORT) stepY =  MAX_STEP_PER_REPORT;
  if (stepY < -MAX_STEP_PER_REPORT) stepY = -MAX_STEP_PER_REPORT;
  accX -= stepX;
  accY -= stepY;

  if (stepX || stepY) hid.move((int8_t)stepX, (int8_t)stepY);
}

/* ============================================================
 * 测试模式：不依赖 MPU6050
 * ============================================================ */
void motion_test_proc(void)
{
  static float ang = 0, px = 0, py = 0;

  if (!hid.isConnected()) return;

#if TEST_MODE == 1
  hid.move(0, -10);
#elif TEST_MODE == 2
  hid.move(0, 10);
#elif TEST_MODE == 3
  // 画圆：角度自增，位移取目标点与当前点的差（不重置 px/py，否则每圈会跳）
  ang += 10.0f * 0.01745329f;
  while (ang >= 2 * PI) {
    ang -= 2 * PI;
    // 注意：这里不重置 px/py
  }

  float tx = 30.0f * cosf(ang);
  float ty = 30.0f * sinf(ang);

  int dx = (int)lroundf(tx - px);
  int dy = (int)lroundf(ty - py);

  if (dx || dy) {
    hid.move((int8_t)dx, (int8_t)dy);
    px += dx;
    py += dy;
  }
#endif
}
