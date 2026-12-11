#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>

#include "dtw.h"
#include "config.h"
#include "sys_tick.h"
#include "imu.h"
#include "motion.h"
#include "hid_mouse.h"

/* ============================================================
 * 模板与录制缓冲（静态分配，不碰动态内存）
 *   轨迹存的是"归一化之后"的数据：减均值、除以 RMS、放大 1000 取整
 *   这样和手势幅度、起始角度、陀螺漂移的绝对值全都无关
 * ============================================================ */
static int16_t tX[DTW_TEMPLATES][DTW_SAMPLES];   // 匹配用（老模板已按极性换算）
static int16_t tZ[DTW_TEMPLATES][DTW_SAMPLES];
static int16_t oX[DTW_TEMPLATES][DTW_SAMPLES];   // 原始数据（PC 显示/导出用，保持录制时的样子）
static int16_t oZ[DTW_TEMPLATES][DTW_SAMPLES];
static bool    tValid[DTW_TEMPLATES];

static int16_t rX[DTW_SAMPLES];
static int16_t rZ[DTW_SAMPLES];

enum DtwMode : uint8_t { M_IDLE = 0, M_LEARN, M_RECOG };

static DtwMode  mode   = M_IDLE;
static uint16_t rCount = 0;
static uint32_t rT0    = 0;
static uint32_t rLast  = 0;
static uint8_t  nextSlot = 0;
static float    rRms   = 0;
static int8_t   learnSlot = -1;      // -1 = 自动找空槽

/* 命令队列（HID 回调里只置标志，真正的动作在 dtw_proc 里做） */
static volatile uint8_t  cmdCode = 0;
static volatile uint8_t  cmdSlot = 0;

/* 轨迹上传状态机 */
static int8_t   upSlot  = -1;
static uint8_t  upSeq   = 0;
static uint16_t upIndex = 0;
static uint8_t  syncPos = 0xFF;      // 0xFF = 没有同步任务
static int8_t   impSlot  = -1;       // 正在导入的槽位
static uint16_t impCount = 0;
static uint8_t  prevSeq  = 0;        // 录制实时预览的块序号
static bool     sensPending = false; // 待发送的灵敏度
static uint32_t sensPendingAt = 0;

static void (*g_doneHook)(void) = nullptr;
static Preferences prefs;

/* ============================================================
 * flash 读写
 * ============================================================ */
static void slot_key(uint8_t i, char *buf, size_t n)
{
  snprintf(buf, n, "t%u", (unsigned)i);
}

static void dtw_save_slot(uint8_t i)
{
  static uint8_t buf[DTW_SAMPLES * 4];
  memcpy(buf, tX[i], sizeof(tX[i]));
  memcpy(buf + sizeof(tX[i]), tZ[i], sizeof(tZ[i]));

  char key[8];
  slot_key(i, key, sizeof(key));

  size_t written = prefs.putBytes(key, buf, sizeof(buf));
  if (written != sizeof(buf)) {
    // NVS 写失败多半是空间不够，别把这条当成已保存，否则重启就没人了
    tValid[i] = false;
    DBG("[DTW] 写 flash 失败（%u/%u 字节，NVS 剩余 %u 条）\n",
        (unsigned)written, (unsigned)sizeof(buf), (unsigned)prefs.freeEntries());
    return;
  }

  // 回读确认真的落地了
  if (prefs.getBytesLength(key) != sizeof(buf)) {
    tValid[i] = false;
    DBG("[DTW] 回读校验失败，模板 %u 没存住\n", (unsigned)(i + 1));
    return;
  }

  tValid[i] = true;
  DBG("[DTW] 模板 %u 已写入 flash（%u 字节，NVS 剩余 %u 条）\n",
      (unsigned)(i + 1), (unsigned)written, (unsigned)prefs.freeEntries());
}


static void dtw_load(void)
{
  prefs.begin("dtw", false);

  // 归一化方式变过就作废旧模板
  uint16_t ver = prefs.getUShort("ver", 0);
  if (ver != DTW_STORE_VER) {
    DBG("[DTW] 存储版本 %u -> %u，清空旧模板\n", ver, DTW_STORE_VER);
    for (uint8_t i = 0; i < DTW_TEMPLATES; ++i) {
      char key[8];
      slot_key(i, key, sizeof(key));
      prefs.remove(key);
      tValid[i] = false;
    }
    prefs.putUShort("ver", DTW_STORE_VER);
    return;
  }
  static uint8_t buf[DTW_SAMPLES * 4];

  /* 老模板（flash 里 f 标记为 0）录制时用的是 TPL_INVERT_X / TPL_INVERT_Z 的极性。
   * 现在极性变成 INVERT_X / INVERT_Z，两者只差一个正负号：
   *    新值 = 旧值 × (新极性 / 旧极性)
   * 轴本身不用动 —— 你选轴时就保证了"上下通道还是上下通道"，只是符号可能相反。
   *
   * flash 里的原始数据一个字节都不改（PC 显示的就是它），
   * 只有匹配用的 tX/tZ 副本做符号翻转。
   */
  const int8_t flipUp   = (int8_t)((TPL_INVERT_X ? -1 : 1) * (INVERT_X ? -1 : 1));
  const int8_t flipSide = (int8_t)((TPL_INVERT_Z ? -1 : 1) * (INVERT_Z ? -1 : 1));
  uint32_t legacyCount = 0;

  /* 一次性修复：之前那版"旋转换算"把老模板的上下写反着存进了 flash，
   * 这里把它翻回来，恢复成录制时的原始数据（只翻一次）。 */
  bool undoFlip = (prefs.getUChar("unflip2", 0) == 0);

  for (uint8_t i = 0; i < DTW_TEMPLATES; ++i) {
    char key[8];
    slot_key(i, key, sizeof(key));

    size_t len = prefs.getBytesLength(key);
    tValid[i] = (len == sizeof(buf)) && (prefs.getBytes(key, buf, sizeof(buf)) == sizeof(buf));
    if (!tValid[i]) continue;

    memcpy(oX[i], buf, sizeof(oX[i]));                       // 原始（显示/导出）
    memcpy(oZ[i], buf + sizeof(oX[i]), sizeof(oZ[i]));

    char fk[8];
    snprintf(fk, sizeof(fk), "f%u", (unsigned)i);
    bool legacy = (prefs.getUChar(fk, 0) == 0);

    if (legacy && undoFlip) {
      for (uint16_t k = 0; k < DTW_SAMPLES; ++k) oX[i][k] = (int16_t)-oX[i][k];

      uint8_t tmp[DTW_SAMPLES * 4];
      memcpy(tmp, oX[i], sizeof(oX[i]));
      memcpy(tmp + sizeof(oX[i]), oZ[i], sizeof(oZ[i]));
      prefs.putBytes(key, tmp, sizeof(tmp));
      DBG("[DTW] %u 号：恢复成录制时的原始数据\n", (unsigned)(i + 1));
    }

    for (uint16_t k = 0; k < DTW_SAMPLES; ++k) {
      tX[i][k] = legacy ? (int16_t)(oX[i][k] * flipUp)   : oX[i][k];
      tZ[i][k] = legacy ? (int16_t)(oZ[i][k] * flipSide) : oZ[i][k];
    }
    if (legacy) legacyCount++;
  }

  if (undoFlip) prefs.putUChar("unflip2", 1);

  if (legacyCount)
    DBG("[DTW] 老模板 %u 条，按极性换算匹配数据（上%+d / 左%+d），显示数据保持原样\n",
        (unsigned)legacyCount, (int)flipUp, (int)flipSide);
}

uint8_t dtw_mask(void)
{
  uint8_t m = 0;
  for (uint8_t i = 0; i < DTW_TEMPLATES; ++i)
    if (tValid[i]) m |= (1u << i);
  return m;
}

void dtw_clear_all(void)
{
  for (uint8_t i = 0; i < DTW_TEMPLATES; ++i) {
    char key[8];
    slot_key(i, key, sizeof(key));
    prefs.remove(key);
    tValid[i] = false;
  }
  nextSlot = 0;
  DBG("[DTW] 所有模板已清除\n");
}

/* ============================================================
 * 归一化：减均值 + 除以 RMS（两条轴一起算），再放大 1000
 *   返回 RMS（0.1 度单位），用来判断这个手势够不够大
 * ============================================================ */
static float normalize_seq(int16_t *x, int16_t *z, uint16_t n)
{
  if (n < 2) return 0;

  float mx = 0, mz = 0;
  for (uint16_t i = 0; i < n; ++i) { mx += x[i]; mz += z[i]; }
  mx /= n; mz /= n;

  float s = 0;
  for (uint16_t i = 0; i < n; ++i) {
    float dx = x[i] - mx, dz = z[i] - mz;
    s += dx * dx + dz * dz;
  }
  float rms = sqrtf(s / n);

  float scale = (rms > 1.0f) ? (1000.0f / rms) : 1.0f;

  for (uint16_t i = 0; i < n; ++i) {
    x[i] = (int16_t)((x[i] - mx) * scale);
    z[i] = (int16_t)((z[i] - mz) * scale);
  }
  return rms;
}

/* ============================================================
 * DTW：Sakoe-Chiba 带约束（|i-j| <= band），两行滚动数组
 *   带约束能挡住"把静止段对齐到手势段"这种扭曲
 * ============================================================ */
#define DTW_INF  0x3FFFFFFFu

static uint32_t dtw_dist(const int16_t *ax, const int16_t *az,
                         const int16_t *bx, const int16_t *bz,
                         uint16_t n, uint16_t band)
{
  static uint32_t prev[DTW_SAMPLES + 1];
  static uint32_t cur[DTW_SAMPLES + 1];

  // D(0,0)=0，其余为 INF：少了这句整张表都不可达，永远算不出距离
  prev[0] = 0;
  for (uint16_t j = 1; j <= n; ++j) prev[j] = DTW_INF;

  for (uint16_t i = 1; i <= n; ++i) {
    cur[0] = DTW_INF;
    for (uint16_t j = 1; j <= n; ++j) {
      cur[j] = DTW_INF;
    }

    uint16_t jlo = (i > band) ? (uint16_t)(i - band) : 1;
    uint16_t jhi = (i + band < n) ? (uint16_t)(i + band) : n;

    for (uint16_t j = jlo; j <= jhi; ++j) {
      uint32_t dx = (uint32_t)abs((int)ax[i - 1] - (int)bx[j - 1]);
      uint32_t dz = (uint32_t)abs((int)az[i - 1] - (int)bz[j - 1]);
      uint32_t cost = dx + dz;

      uint32_t best = prev[j - 1];
      if (prev[j] < best) best = prev[j];
      if (cur[j - 1] < best) best = cur[j - 1];
      if (best >= DTW_INF) continue;

      cur[j] = cost + best;
    }
    memcpy(prev, cur, (n + 1) * sizeof(uint32_t));
  }

  if (prev[n] >= DTW_INF) return DTW_INF;
  return prev[n] / (2u * n);
}

/* 导入分包：[A5 40 slot seq count (x,z)...]，x/z 是 int8，和导出的单位一致 */
void dtw_import_packet(const uint8_t *d, size_t len)
{
  if (len < 5 || d[0] != 0xA5 || d[1] != 0x40) return;
  if (impSlot < 0) return;

  uint8_t slot = d[2];
  uint8_t cnt  = d[4];
  if (slot != (uint8_t)impSlot) return;
  if ((uint16_t)(d[3]) == 0) impCount = 0;          // seq=0 重新开始

  for (uint8_t i = 0; i < cnt && impCount < DTW_SAMPLES; ++i) {
    int8_t vx = (int8_t)d[5 + i * 2];
    int8_t vz = (int8_t)d[5 + i * 2 + 1];
    tX[slot][impCount] = (int16_t)vx * 24;          // 还原成归一化后的 int16
    tZ[slot][impCount] = (int16_t)vz * 24;
    oX[slot][impCount] = tX[slot][impCount];
    oZ[slot][impCount] = tZ[slot][impCount];
    impCount++;
  }

  if (impCount >= DTW_SAMPLES) {
    dtw_save_slot(slot);
    hid.sendGesture(HID_EVT_LEARN_DONE, (uint8_t)(slot + 1), 200, dtw_mask());
    DBG("[DTW] %u 号导入完成\n", (unsigned)(slot + 1));

    upSlot  = (int8_t)slot;                          // 回推给 PC 确认
    upSeq   = 0;
    upIndex = 0;
    impSlot = -1;
  }
}

/* ============================================================
 * 坐标对称
 *   模板存的是"当时的坐标系"下的轨迹。只要轴换过（X<->Y）、方向反过、
 *   或者模块物理转了 90 度，同一个手势在这套坐标里就变成了旋转/镜像后的形状。
 *   所以匹配时把模板按 8 种对称摆法各算一次，取最小的那个 —— 这样
 *   config.h 里的轴定义怎么改，旧模板都还能用。
 * ============================================================ */
/* ============================================================
 * 录制状态机
 * ============================================================ */
static void record_start(DtwMode m)
{
  mode   = m;
  rCount = 0;
  rT0    = sysTick;
  rLast  = sysTick;

  hid.sendGesture(m == M_LEARN ? HID_EVT_LEARN_START : HID_EVT_PLAY_START, dtw_mask());
  DBG("[DTW] %s：请做手势（2 秒）\n", m == M_LEARN ? "学习" : "识别");
}

static void record_finish(void)
{
  DtwMode m = mode;
  mode = M_IDLE;

  if (rCount < 20) {
    DBG("[DTW] 采样太少(%u)，忽略\n", (unsigned)rCount);
    if (g_doneHook) g_doneHook();
    return;
  }

  // 归一化（模板和待识别轨迹用同一套处理，才可比）
  float rms = normalize_seq(rX, rZ, rCount);
  rRms = rms;

  if (rms < DTW_MIN_RMS) {
    DBG("[DTW] 动作太小（RMS %.0f < %.0f），不算手势\n", rms, DTW_MIN_RMS);
    hid.sendGesture(HID_EVT_LEARN_DONE, 0, 0, dtw_mask());
    if (g_doneHook) g_doneHook();
    return;
  }

  if (m == M_LEARN) {
    uint8_t slot = 0xFF;

    if (learnSlot >= 0 && learnSlot < DTW_TEMPLATES) {
      slot = (uint8_t)learnSlot;          // PC 指定的槽位
    } else {
      for (uint8_t i = 0; i < DTW_TEMPLATES; ++i)
        if (!tValid[i]) { slot = i; break; }

      if (slot == 0xFF) {
        slot = nextSlot;
        nextSlot = (nextSlot + 1) % DTW_TEMPLATES;
      }
    }
    learnSlot = -1;

    memcpy(tX[slot], rX, sizeof(tX[slot]));
    memcpy(tZ[slot], rZ, sizeof(tZ[slot]));
    dtw_save_slot(slot);

    hid.sendGesture(HID_EVT_LEARN_DONE, (uint8_t)(slot + 1), (uint8_t)rCount, dtw_mask());
    DBG("[DTW] 学习完成：%u 号模板，%u 点，幅度 RMS %.0f\n",
        (unsigned)(slot + 1), (unsigned)rCount, rms);

    upSlot  = (int8_t)slot;      // 立刻把这条轨迹推回 PC，界面直接能画
    upSeq   = 0;
    upIndex = 0;
  } else {
    uint32_t best = DTW_INF;
    int      bestSlot = -1;
    uint16_t band = DTW_SAMPLES / 5;      // 允许 20% 的时间错位

    DBG("[DTW] 本次手势幅度 RMS %.0f\n", rms);

    for (uint8_t i = 0; i < DTW_TEMPLATES; ++i) {
      if (!tValid[i]) continue;

      uint32_t slotBest = DTW_INF;
      uint8_t  kBest    = 0;

      uint32_t d = dtw_dist(rX, rZ, tX[i], tZ[i], DTW_SAMPLES, band);
      if (d < slotBest) { slotBest = d; }

      DBG("[DTW] 对比模板 %u: 距离 %u\n", (unsigned)(i + 1), (unsigned)slotBest);

      if (slotBest < best) { best = slotBest; bestSlot = i; }
    }

    if (bestSlot >= 0 && (float)best <= DTW_THRESHOLD) {
      hid.sendGesture(HID_EVT_PLAY_DONE, (uint8_t)(bestSlot + 1),
                      (uint8_t)(best > 255 ? 255 : best), dtw_mask());
      DBG("[DTW] 识别为 %d 号，距离 %u（阈值 %.0f）\n", bestSlot + 1,
          (unsigned)best, DTW_THRESHOLD);
    } else {
      hid.sendGesture(HID_EVT_PLAY_DONE, 0,
                      (uint8_t)(best > 255 ? 255 : best), dtw_mask());
      DBG("[DTW] 没认出来：最小距离 %u，阈值 %.0f\n",
          best >= DTW_INF ? 0u : (unsigned)best, DTW_THRESHOLD);
    }
  }

  if (g_doneHook) g_doneHook();
}

// BLE 一连上就把所有模板推过去，PC 端不发命令也能画出轨迹
void dtw_start_sync(void)
{
  syncPos = 0;
  hid.sendGesture(HID_EVT_SYNC, dtw_mask());

  // 灵敏度等 800ms 再发：刚连上时主机可能还没订阅通知，太早会丢
  sensPending = true;
  sensPendingAt = sysTick;
  DBG("[DTW] 同步模板轨迹给 PC（掩码 0x%02X）\n", dtw_mask());
}

void dtw_init(void)
{
  hid.setCommandHandler(dtw_handle_command);
  hid.setImportHandler(dtw_import_packet);
  hid.setConnectHandler(dtw_start_sync);
  dtw_load();
  mode = M_IDLE;
  DBG("[DTW] 已载入模板掩码 0x%02X（NVS 剩余 %u 条，每条约 800 字节）\n",
      dtw_mask(), (unsigned)prefs.freeEntries());
}

bool dtw_busy(void) { return mode != M_IDLE; }
uint16_t dtw_sample_count(void) { return rCount; }

void dtw_set_done_hook(void (*hook)(void))
{
  g_doneHook = hook;
}

void dtw_learn_start(void)
{
  if (mode == M_LEARN) { record_finish(); return; }
  if (mode != M_IDLE)  return;
  learnSlot = -1;
  record_start(M_LEARN);
}

void dtw_learn_to_slot(uint8_t slot)
{
  if (slot >= DTW_TEMPLATES) return;
  if (mode != M_IDLE) return;
  learnSlot = (int8_t)slot;
  record_start(M_LEARN);
}

void dtw_delete_slot(uint8_t slot)
{
  if (slot >= DTW_TEMPLATES) return;

  char key[8];
  slot_key(slot, key, sizeof(key));
  prefs.remove(key);
  tValid[slot] = false;

  DBG("[DTW] 已删除 %u 号模板\n", (unsigned)(slot + 1));
  hid.sendGesture(HID_EVT_SLOT_DEL, (uint8_t)(slot + 1), 0, dtw_mask());
}

void dtw_send_slot(uint8_t slot)
{
  if (slot >= DTW_TEMPLATES || !tValid[slot]) {
    DBG("[DTW] %u 号没有模板，不传\n", (unsigned)(slot + 1));
    return;
  }
  upSlot  = (int8_t)slot;
  upSeq   = 0;
  upIndex = 0;
  DBG("[DTW] 开始上传 %u 号轨迹\n", (unsigned)(slot + 1));
}

/* HID 回调里调：只记命令，别在这里做重活 */
void dtw_handle_command(const uint8_t *data, size_t len)
{
  if (len < 3 || data[0] != 0xA5) return;
  cmdSlot = data[2];
  cmdCode = data[1];

  DBG("[DTW] 收到命令 %u，槽位 %u\n", (unsigned)cmdCode, (unsigned)(cmdSlot + 1));
}

void dtw_replay(void)
{
  if (mode != M_IDLE) return;
  record_start(M_RECOG);
}

/* ============================================================
 * 串口命令通道（备用）：一行 "C <code> <slot>"，和 HID 命令同一套 code
 * ============================================================ */
void dtw_serial_proc(void)
{
  static char buf[32];
  static uint8_t n = 0;

  while (Serial.available()) {
    char c = (char)Serial.read();

    if (c == '\n' || c == '\r') {
      buf[n] = 0;
      if (n > 0) {
        unsigned code = 0, slot = 0;
        if (sscanf(buf, "C %u %u", &code, &slot) == 2 && slot < DTW_TEMPLATES) {
          cmdCode = (uint8_t)code;
          cmdSlot = (uint8_t)slot;
          DBG("[CMD] 串口命令 %u，槽位 %u\n", code, slot + 1);
        }
      }
      n = 0;
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    }
  }
}

/* 把模板轨迹切成 13 点一块，每 10ms 发一块（够 BLE 慢慢发） */
static void upload_tick(void)
{
  // 没有正在上传的槽位：看看同步任务里还有没有下一块
  if (upSlot < 0 && syncPos != 0xFF) {
    while (syncPos < DTW_TEMPLATES && !tValid[syncPos]) syncPos++;

    if (syncPos >= DTW_TEMPLATES) {
      syncPos = 0xFF;
      return;
    }
    upSlot  = (int8_t)syncPos++;
    upSeq   = 0;
    upIndex = 0;
  }

  if (upSlot < 0) return;

  uint8_t  slot = (uint8_t)upSlot;
  uint8_t  payload[26];
  uint8_t  n = 0;

  while (upIndex < DTW_SAMPLES && n < 13) {
    int16_t vx = tX[slot][upIndex] / 24;      // 发换算后的数据，和实时预览同一套符号
    int16_t vz = tZ[slot][upIndex] / 24;
    if (vx >  127) vx =  127;
    if (vx < -127) vx = -127;
    if (vz >  127) vz =  127;
    if (vz < -127) vz = -127;

    payload[n * 2]     = (uint8_t)(int8_t)vx;
    payload[n * 2 + 1] = (uint8_t)(int8_t)vz;
    n++;
    upIndex++;
  }

  hid.sendTrajChunk(slot, upSeq++, n, payload, (uint8_t)(n * 2));

  if (upIndex >= DTW_SAMPLES) {
    DBG("[DTW] %u 号轨迹上传完成（%u 块）\n", (unsigned)(slot + 1), (unsigned)upSeq);
    upSlot = -1;
  }
}

static void handle_pending_command(void)
{
  uint8_t code = cmdCode;
  if (!code) return;
  cmdCode = 0;

  switch (code) {
    case 1: dtw_learn_to_slot(cmdSlot); break;
    case 2: dtw_delete_slot(cmdSlot);   break;
    case 3: dtw_clear_all();            break;
    case 4: dtw_send_slot(cmdSlot);     break;
    case 5:
      if (mode == M_LEARN) record_finish();
      break;
    case 6:                                   // 设置灵敏度倍率（slot = 百分比）
      motion_set_sens_percent(cmdSlot);
      break;
    case 7:                                   // 开始导入某个槽位（数据走 0xFFE2）
      impSlot  = (int8_t)cmdSlot;
      impCount = 0;
      DBG("[DTW] 准备导入 %u 号\n", (unsigned)(cmdSlot + 1));
      break;
    case 8:                                   // 查询状态：回位图 + 推送全部轨迹
      dtw_start_sync();
      break;
    default: break;
  }
}

void dtw_proc(void)
{
  handle_pending_command();
  upload_tick();

  if (sensPending && (uint32_t)(sysTick - sensPendingAt) > 800) {
    sensPending = false;
    hid.sendGesture(HID_EVT_SENS, motion_sens_percent());
  }

  if (mode == M_IDLE) return;
  if ((uint32_t)(sysTick - rLast) < DTW_SAMPLE_MS) return;
  rLast = sysTick;

  if (!imu_is_ready()) return;

  if (rCount < DTW_SAMPLES) {
    rX[rCount] = (int16_t)(imu_angle_x() * 10.0f);
    rZ[rCount] = (int16_t)(imu_angle_z() * 10.0f);
    rCount++;

    // 每 6 个点推一块给 PC，边录边画（槽位 0xFF = 实时预览）
    // 用 int16 原值（0.1 度），不再压成 int8，否则画出来是台阶状
    if (rCount % 6 == 0) {
      uint8_t payload[24];
      uint8_t cnt = 0;
      for (uint8_t k = 0; k < 6; ++k) {
        int16_t vx = rX[rCount - 6 + k];
        int16_t vz = rZ[rCount - 6 + k];
        payload[cnt++] = (uint8_t)(vx & 0xFF);
        payload[cnt++] = (uint8_t)((vx >> 8) & 0xFF);
        payload[cnt++] = (uint8_t)(vz & 0xFF);
        payload[cnt++] = (uint8_t)((vz >> 8) & 0xFF);
      }
      hid.sendTrajChunk(0xFF, prevSeq++, 6, payload, cnt, 0x31);
    }
  }

  if (rCount >= DTW_SAMPLES || (uint32_t)(sysTick - rT0) >= DTW_SAMPLES * DTW_SAMPLE_MS)
    record_finish();
}
