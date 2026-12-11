#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "imu.h"
#include "config.h"
#include "sys_tick.h"

/* ============================================================
 * MPU6050 寄存器
 * ============================================================ */
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

#define GYRO_LSB          16.4f      // ±2000dps
#define ACC_LSB           16384.0f   // ±2g
#define DEG2RAD           0.01745329f

/* ============================================================
 * 运行状态
 * ============================================================ */
static bool    imuOk    = false;     // 芯片能通信
static bool    imuReady = false;     // 校准完成
static float   gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;

static float   angX = 0, angZ = 0;   // 控制角（度）
static float   pitchDeg = 0, rollDeg = 0;
static float   gyroX = 0, gyroY = 0, gyroZ = 0;   // 陀螺角速度 dps，调轴时看这个
static float   zeroX = 0, zeroZ = 0;              // 校准零点（度），见 angles_set_zero()

static void angles_set_zero(float ax, float ay, float az);

/* ---------------- I2C 基础读写 ---------------- */

static bool mpuRead(uint8_t reg, uint8_t *buf, uint8_t len)
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

static bool mpuWrite(uint8_t reg, uint8_t val)
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool mpuReadRaw(int16_t *gx, int16_t *gy, int16_t *gz,
                       int16_t *ax, int16_t *ay, int16_t *az)
{
  uint8_t b[14];
  if (!mpuRead(REG_ACCEL_XOUT_H, b, 14)) return false;
  *ax = (int16_t)((b[0] << 8) | b[1]);
  *ay = (int16_t)((b[2] << 8) | b[3]);
  *az = (int16_t)((b[4] << 8) | b[5]);
  *gx = (int16_t)((b[8]  << 8) | b[9]);
  *gy = (int16_t)((b[10] << 8) | b[11]);
  *gz = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

/* ---------------- ID 判断 / 诊断 ---------------- */

static const char *mpuIdName(uint8_t id)
{
  switch (id) {
    case 0x68: return "MPU6050/MPU9150";
    case 0x98: return "MPU6050 clone（和 STM32 工程同一块）";
    case 0x70: return "MPU6500";
    case 0x71: return "MPU9250";
    case 0x73: return "MPU9255";
    default:   return "unknown";
  }
}

// 标准片 0x68，本模块 0x98，兼容型号各自不同
static bool mpuIdOk(uint8_t id)
{
  return id == 0x68 || id == 0x98 || id == 0x70 || id == 0x71 || id == 0x73;
}

static void mpuDiag(void)
{
  DBG("[I2C] scan:");
  for (uint8_t a = 1; a < 127; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) DBG(" 0x%02X", a);
  }
  DBG("\n");

  static const uint8_t regs[] = { 0x75, 0x6B, 0x1A, 0x1B, 0x1C };
  for (uint8_t i = 0; i < sizeof(regs); ++i) {
    uint8_t v = 0;
    if (mpuRead(regs[i], &v, 1)) DBG("[MPU] reg 0x%02X = 0x%02X\n", regs[i], v);
    else                         DBG("[MPU] reg 0x%02X read fail\n", regs[i]);
  }
}

static bool mpuConfig(void)
{
  mpuWrite(REG_PWR_MGMT_1, 0x80);          // 复位
  wait_tick(100);
  mpuWrite(REG_PWR_MGMT_1, 0x01);          // 唤醒，PLL X 陀螺参考
  mpuWrite(REG_SMPLRT_DIV, 1000 / 200 - 1);
  mpuWrite(REG_CONFIG, 0x03);              // DLPF 44Hz
  mpuWrite(REG_GYRO_CONFIG, 0x18);         // ±2000dps
  mpuWrite(REG_ACCEL_CONFIG, 0x00);        // ±2g

  // 回读确认写入生效（写不进 = 总线/地址有问题）
  uint8_t pwr = 0;
  if (mpuRead(REG_PWR_MGMT_1, &pwr, 1) && pwr != 0x01)
    DBG("[MPU] PWR_MGMT_1 readback=0x%02X (expect 0x01)\n", pwr);

  return true;
}

bool imu_init(void)
{
  Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN, MPU_I2C_HZ);
  Wire.setClock(MPU_I2C_HZ);

  uint8_t id = 0;
  if (!mpuRead(REG_WHO_AM_I, &id, 1)) {
    DBG("[MPU] no ACK at 0x%02X (SDA=%d SCL=%d)\n", MPU_ADDR, MPU_SDA_PIN, MPU_SCL_PIN);
    mpuDiag();
    return false;
  }

  DBG("[MPU] WHO_AM_I=0x%02X (%s)\n", id, mpuIdName(id));

  if (!mpuIdOk(id)) {
    // 未知 ID：先用 100k 复读一次，排除 400k 下的上拉/走线问题
    Wire.setClock(100000);
    uint8_t id2 = 0;
    if (mpuRead(REG_WHO_AM_I, &id2, 1)) DBG("[MPU] @100k: id=0x%02X\n", id2);
    else                                DBG("[MPU] @100k: read fail\n");
    Wire.setClock(MPU_I2C_HZ);

#if MPU_ID_STRICT
    DBG("[MPU] id 0x%02X 不在白名单(0x68/0x98/0x70/0x71/0x73)\n", id);
    mpuDiag();
    return false;
#else
    DBG("[MPU] id 未知，仍按 MPU6050 继续配置\n");
#endif
  }

  imuOk = mpuConfig();
  return imuOk;
}

bool imu_is_ok(void)    { return imuOk; }
bool imu_is_ready(void) { return imuReady; }
float imu_angle_x(void) { return angX; }
float imu_angle_z(void) { return angZ; }
float imu_pitch(void)   { return pitchDeg; }
float imu_roll(void)    { return rollDeg; }

// 上下(gx) 和 左右(gz) 的合成角速度，用来判断"是不是在快速转头"
float imu_ang_speed_dps(void)
{
  return sqrtf(gyroX * gyroX + gyroZ * gyroZ);
}

float imu_gyro_dps_x(void) { return gyroX; }
float imu_gyro_dps_z(void) { return gyroZ; }

/* ============================================================
 * Mahony 姿态（kp=3.0 ki=0，与第六学期 STM32 工程一致）
 * ============================================================ */
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
static float rMat[3][3];
static const float AHRS_KP = 3.0f;

static inline float sqf(float x) { return x * x; }

static void ahrsComputeMatrix(void)
{
  float q1q1 = sqf(q1), q2q2 = sqf(q2), q3q3 = sqf(q3);
  float q0q1 = q0 * q1, q0q2 = q0 * q2, q0q3 = q0 * q3;
  float q1q2 = q1 * q2, q1q3 = q1 * q3, q2q3 = q2 * q3;

  rMat[0][0] = 1.0f - 2.0f * q2q2 - 2.0f * q3q3;
  rMat[0][1] = 2.0f * (q1q2 - q0q3);
  rMat[0][2] = 2.0f * (q1q3 + q0q2);
  rMat[1][0] = 2.0f * (q1q2 + q0q3);
  rMat[1][1] = 1.0f - 2.0f * q1q1 - 2.0f * q3q3;
  rMat[1][2] = 2.0f * (q2q3 - q0q1);
  rMat[2][0] = 2.0f * (q1q3 - q0q2);
  rMat[2][1] = 2.0f * (q2q3 + q0q1);
  rMat[2][2] = 1.0f - 2.0f * q1q1 - 2.0f * q2q2;
}

static void ahrsInitFromAcc(float ax, float ay, float az)
{
  float roll  = atan2f(ay, az);
  float pitch = -atan2f(ax, az);
  float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
  float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);

  q0 = cr * cp;
  q1 = sr * cp;
  q2 = cr * sp;
  q3 = -sr * sp;
  ahrsComputeMatrix();
}

static void ahrsUpdate(float gx, float gy, float gz,
                       float ax, float ay, float az, float dt)
{
  float ex = 0, ey = 0, ez = 0, recip;

  recip = sqf(ax) + sqf(ay) + sqf(az);
  if (recip > 0.01f) {
    recip = 1.0f / sqrtf(recip);
    ax *= recip; ay *= recip; az *= recip;

    ex += (ay * rMat[2][2] - az * rMat[2][1]);
    ey += (az * rMat[2][0] - ax * rMat[2][2]);
    ez += (ax * rMat[2][1] - ay * rMat[2][0]);
  }

  gx += AHRS_KP * ex;
  gy += AHRS_KP * ey;
  gz += AHRS_KP * ez;

  gx *= 0.5f * dt;
  gy *= 0.5f * dt;
  gz *= 0.5f * dt;

  float qa = q0, qb = q1, qc = q2;
  q0 += (-qb * gx - qc * gy - q3 * gz);
  q1 += ( qa * gx + qc * gz - q3 * gy);
  q2 += ( qa * gy - qb * gz + q3 * gx);
  q3 += ( qa * gz + qb * gy - qc * gx);

  recip = 1.0f / sqrtf(sqf(q0) + sqf(q1) + sqf(q2) + sqf(q3));
  q0 *= recip; q1 *= recip; q2 *= recip; q3 *= recip;
  ahrsComputeMatrix();
}

/* ============================================================
 * 零偏校准：状态机，不阻塞主循环
 * ============================================================ */
static bool     caliActive = false;
static uint32_t caliT0 = 0;
static double   caliSx = 0, caliSy = 0, caliSz = 0;
static uint32_t caliN = 0;

void imu_cali_start(void)
{
  caliActive = true;
  caliT0     = sysTick;
  caliSx = caliSy = caliSz = 0;
  caliN  = 0;
  imuReady = false;
  DBG("[MPU] 校准开始，保持静止 %d ms\n", GYRO_CALI_MS);
}

bool imu_cali_busy(void) { return caliActive; }

void imu_cali_proc(void)
{
  if (!caliActive) return;

  int16_t gx, gy, gz, ax, ay, az;
  if (mpuReadRaw(&gx, &gy, &gz, &ax, &ay, &az)) {
    caliSx += gx; caliSy += gy; caliSz += gz; caliN++;
  }

  if ((uint32_t)(sysTick - caliT0) < GYRO_CALI_MS) return;

  caliActive = false;
  if (caliN == 0) return;

  gyroBiasX = caliSx / caliN;
  gyroBiasY = caliSy / caliN;
  gyroBiasZ = caliSz / caliN;
  DBG("[MPU] bias: %.1f %.1f %.1f (LSB), n=%u\n",
      gyroBiasX, gyroBiasY, gyroBiasZ, (unsigned)caliN);

  if (mpuReadRaw(&gx, &gy, &gz, &ax, &ay, &az)) {
    float axn = ax / ACC_LSB, ayn = ay / ACC_LSB, azn = az / ACC_LSB;
    ahrsInitFromAcc(axn, ayn, azn);
    pitchDeg = -asinf(rMat[2][0]) / DEG2RAD;
    rollDeg  =  atan2f(rMat[2][1], rMat[2][2]) / DEG2RAD;
    angles_set_zero(axn, ayn, azn);      // 当前姿态就是 0 度
  }

  imuReady = true;
  DBG("[MPU] 校准完成，零点 ang=(%.1f, %.1f)\n", zeroX, zeroZ);
  DBG("[MPU] 如果鼠标一直往一个方向跑，说明零点没对上\n");
}

/* ============================================================
 * 角度：两个控制角
 *
 *   angle_x 前后：atan2(ax, az)
 *   angle_z 左右：atan2(ay, az)（config 里可改成陀螺偏航积分）
 *
 * 零点很关键：校准结束的那一刻把当前读数记成 0 度，之后都减去它。
 * 这样不管模块怎么装、开机是平放还是斜着拿，"回正"就是 0 度，
 * 否则 atan2 出来的绝对值会直接当成速度，一上电鼠标就自己往一边跑。
 * ============================================================ */
static float accAngX = 0, accAngZ = 0;  // 低通后的加速度倾角
static float gxAng = 0, gyAng = 0, gzAng = 0;   // 三轴陀螺积分角

static float wrap180(float d)
{
  while (d >  180.0f) d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  return d;
}

static float rawAngleX(float ax, float az) { return atan2f(ax, az) / DEG2RAD; }
static float rawAngleZ(float ay, float az) { return atan2f(ay, az) / DEG2RAD; }

// 校准结束时调用：把当前姿态定位成 0 度
static void angles_set_zero(float ax, float ay, float az)
{
#if ANGLE_FROM_ACC
  zeroX = rawAngleX(ax, az);
  zeroZ = rawAngleZ(ay, az);
  accAngX = zeroX;
  accAngZ = zeroZ;
#else
  zeroX = pitchDeg;
  zeroZ = rollDeg;
#endif
  gxAng = gyAng = gzAng = 0;   // 陀螺积分角从 0 开始（相对校准姿态）
}

static void updateAngles(float ax, float ay, float az,
                         float gxDps, float gyDps, float gzDps, float dt)
{
  // 加速度倾角（低通，跨 ±180 只按最短路径走）
  float rx = rawAngleX(ax, az);
  float rz = rawAngleZ(ay, az);
  accAngX += wrap180(rx - accAngX) * 0.25f;
  accAngZ += wrap180(rz - accAngZ) * 0.25f;

  // 陀螺三个轴各自积分成角度；加速度测不到的"绕 Z 摆"就靠 gzAng
  gxAng += gxDps * dt;
  gyAng += gyDps * dt;
  gzAng += gzDps * dt;

  // 上下
#if   ANGLE_X_SRC == SRC_GYRO_X
  angX = gxAng;
#elif ANGLE_X_SRC == SRC_GYRO_Y
  angX = gyAng;
#elif ANGLE_X_SRC == SRC_GYRO_Z
  angX = gzAng;
#elif ANGLE_FROM_ACC
  angX = wrap180(accAngX - zeroX);
#else
  angX = wrap180(pitchDeg - zeroX);
#endif

  // 左右
#if   ANGLE_Z_SRC == SRC_GYRO_Z
  angZ = gzAng;
#elif ANGLE_Z_SRC == SRC_GYRO_Y
  angZ = gyAng;
#elif ANGLE_Z_SRC == SRC_GYRO_X
  angZ = gxAng;
#elif ANGLE_FROM_ACC
  angZ = wrap180(accAngZ - zeroZ);
#else
  angZ = wrap180(rollDeg - zeroZ);
#endif
}

void imu_proc(void)
{
  static uint32_t lastTick  = 0;
  static uint32_t lastRetry = 0;

  // 没就绪：每 2s 重试一次初始化
  if (!imuReady) {
    if (!imuOk && (uint32_t)(sysTick - lastRetry) >= 2000) {
      lastRetry = sysTick;
      if (imu_init()) imu_cali_start();
    }
    return;
  }

  float dt = (uint32_t)(sysTick - lastTick) / 1000.0f;
  lastTick = sysTick;
  if (dt > 0.05f) dt = 0.05f;

  int16_t rgx, rgy, rgz, rax, ray, raz;
  if (!mpuReadRaw(&rgx, &rgy, &rgz, &rax, &ray, &raz)) return;

  float gx = (rgx - gyroBiasX) / GYRO_LSB * DEG2RAD;
  float gy = (rgy - gyroBiasY) / GYRO_LSB * DEG2RAD;
  float gz = (rgz - gyroBiasZ) / GYRO_LSB * DEG2RAD;

  float ax = rax / ACC_LSB;
  float ay = ray / ACC_LSB;
  float az = raz / ACC_LSB;

  ahrsUpdate(gx, gy, gz, ax, ay, az, dt);

  pitchDeg = -asinf(rMat[2][0]) / DEG2RAD;
  rollDeg  =  atan2f(rMat[2][1], rMat[2][2]) / DEG2RAD;

  gyroX = gx / DEG2RAD;
  gyroY = gy / DEG2RAD;
  gyroZ = gz / DEG2RAD;

  updateAngles(ax, ay, az, gyroX, gyroY, gyroZ, dt);
}

void imu_log_proc(void)
{
  if (!imuReady) return;                 // 校准完之前不打印，免得刷一堆 0.0
  DBG("[IMU] ang_x=%6.1f ang_z=%6.1f | pitch=%6.1f roll=%6.1f | g=(%5.1f,%5.1f,%5.1f)dps\n",
      angX, angZ, pitchDeg, rollDeg, gyroX, gyroY, gyroZ);
}
