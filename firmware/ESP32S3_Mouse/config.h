#pragma once
/* ============================================================
 * 全部可调参数集中在这里
 *   调手感、改方向、换引脚，只动这个文件，逻辑代码不用碰
 * ============================================================ */

#include <stdint.h>

/* ---------------- 固件版本 ---------------- */
/* 改代码时顺手改一下，烧录后串口第一行会打出来，用来确认新固件真的进去了 */
#define FW_VERSION            "2026-11-10"

/* ---------------- 蓝牙 ---------------- */
#define MOUSE_DEVICE_NAME     "JZA Mouse"
#define MOUSE_MANUFACTURER    "JZA"
#define MOUSE_BATTERY_LEVEL   100

/* ---------------- 调试串口 ----------------
 * 默认关闭：Serial.printf 在 100Hz 任务里很占 CPU，也会拖慢 BLE。
 * 调试时临时改成 1 即可。
 * HID_SERIAL_EVENTS：是否把 [HIDG] 事件行打到串口（串口通道兜底要用，默认关）
 */
#define DEBUG_SERIAL          0
#define HID_SERIAL_EVENTS     0
#if DEBUG_SERIAL
  #define DBG(...) Serial.printf(__VA_ARGS__)
#else
  #define DBG(...) do {} while (0)
#endif

/* ---------------- 测试模式（不接 MPU 也能验证鼠标/灯） ----------------
 * 0 = 正常飞鼠
 * 1 = 每 1s 向上移 10px
 * 2 = 每 1s 向下移 10px
 * 3 = 画圆（30ms 一步）
 */
#define TEST_MODE             0
#if TEST_MODE == 3
  #define TEST_PERIOD_MS      30
#else
  #define TEST_PERIOD_MS      1000
#endif

/* ---------------- I2C / MPU6050 ---------------- */
#define MPU_SDA_PIN           8
#define MPU_SCL_PIN           9
#define MPU_I2C_HZ            400000
#define MPU_ADDR              0x68      // AD0 接地=0x68, 接 3V3=0x69
/* WHO_AM_I 白名单：标准片 0x68，本模块（和第六学期 STM32 工程同一块）是 0x98 */
#define MPU_ID_STRICT         1         // 1=ID 不在白名单就放弃；0=无视 ID 强行按 MPU6050 配置

/* ---------------- 采样与校准 ---------------- */
#define SAMPLE_PERIOD_MS      10        // IMU 采样周期 10ms = 100Hz
#define GYRO_CALI_MS          1500      // 开机静止校准时长
#define CALI_PERIOD_MS        5         // 校准期间采样周期

/* ---------------- 鼠标映射：角度 -> 速度 -> 位移 ----------------
 * 控制角（单位 度）：
 *   angle_x : 前后方向
 *   angle_z : 左右方向
 *
 * 角度来源可选（见 imu.cpp）：
 *   ANGLE_FROM_ACC  = 1  用加速度直接算 atan2(ax,az) / atan2(ay,az)
 *                          —— 绝对角度，不积分、不漂移，推荐
 *   ANGLE_FROM_ACC  = 0  用 Mahony 四元数出来的 pitch / roll
 *   ANGLE_Z_AXIS    = 1  左右角改用 atan2(az,ax)（板子竖着装时用这个）
 */
#define ANGLE_FROM_ACC        1
/* 上下 / 左右 各用哪个轴（换轴只改这两行） */
#define SRC_ACC       0     // 重力倾角：上下=atan2(ax,az) 左右=atan2(ay,az)
#define SRC_GYRO_X    1     // 陀螺 X 轴角速度积分（绕 X 转，即前后俯仰）
#define SRC_GYRO_Y    2     // 陀螺 Y 轴角速度积分（绕 Y 转，即左右歪）
#define SRC_GYRO_Z    3     // 陀螺 Z 轴角速度积分（绕 Z 转，即水平左右摆）

/* 和第六学期 STM32 参考一致（commu.c）：
 *   mouse_x(左右) = ∫(-gz)   —— 绕 Z 轴转
 *   mouse_y(上下) = ∫(-gx)   —— 绕 X 轴转
 * 加速度角只用来算 pitch/roll 做显示，不参与鼠标映射
 */
#define ANGLE_X_SRC   SRC_GYRO_Y     // 上下：陀螺 X 轴积分
#define ANGLE_Z_SRC   SRC_GYRO_Z     // 左右：陀螺 Z 轴积分（加速度测不到，只能用陀螺）

/* 说明：加速度只给两个独立倾角（X-Z、Y-Z 平面），
 *       "左右转手腕"这种绕 Z 的转动它完全测不到，只能用 gz 积分 */


#define INVERT_X              0         // 1=上下反向（角度方向宏）
#define INVERT_Z              1         // 1=左右反向（角度方向宏）

/* ---------------- 老模板的极性 ----------------
 * 旧模板录制时用的 INVERT_X / INVERT_Z。只要极性变了，程序会把旧模板
 * 乘上 ±1 换算成现在的极性用于匹配；flash 里的原始数据不动，PC 显示的轨迹也不变。
 * （轴用哪根不用写：你选轴时已经保证"上下通道还是上下通道"）
 */
#define TPL_INVERT_X          1
#define TPL_INVERT_Z          1

#define ANGLE_DEADZONE_DEG    2.5f      // （已停用，改成下面的软化曲线）

/* ---- 小角速度非线性（替代原来的死区） ----
 * 角速度 < KNEE_DPS 时，乘一个随速度变化的增益 g(ω)；
 * ω ≥ KNEE_DPS 时增益正好 = 1，且 g'(KNEE_DPS) = 0，
 * 所以曲线和线性段在 30°/s 处斜率和取值都连续，不会有台阶。
 *
 * g(ω) = 1 + C * (1 - ω/KNEE_DPS)^2      ω < KNEE_DPS
 *
 *   C > 0  慢速更灵敏（log 形状：0 附近斜率大，往 30 处收平）
 *   C < 0  慢速更钝（压漂移用），C 要在 (-1, 0] 之间
 */
#define KNEE_DPS              30.0f
#define KNEE_CURVE_C          -0.6f
#define KNEE_FLOOR_DPS        1.5f      // 额外噪声地板：|ω| 小于它就完全不动，0 = 关闭
#define PX_PER_DEG            30.0f      // 角度 -> 屏幕位移：每 1 度对应 8 像素

/* 快速转头保护：角速度超过这个值就当"我在调整姿势"，先把光标冻住，
 * 等转稳了再从新角度继续控制（不会甩光标，也不会跳）
 */
#define FAST_TURN_DPS         360.0f     // 超过 60°/s 开始冻结
#define FAST_TURN_RELEASE     0.1f      // 降到 60*0.4=24°/s 以下才解除（带回差，防抖）
#define MAX_SPEED_PX_S        3000.0f   // 速度上限 px/s
#define MAX_STEP_PER_REPORT   120       // 单次 HID 位移上限（int8 够用）
#define SMOOTH_ALPHA          0.35f     // 速度平滑系数，越小越稳越钝

// 灵敏度档位（motion_cycle_sens() 循环切换，默认绑在 中+右 之外的空回调里）
#define SENS_LEVELS           3
#define SENS_DEFAULT          0

// 滚轮模式：横向倾斜滚轮（motion_toggle_scroll() 切换）
/* 滚轮细腻度：HID 滚轮最小单位就是"一格"（Windows 默认一格 = 3 行），
 * 想要顺滑只能让格子来得更密 —— 所以这里的数值要小。
 */
#define SCROLL_DEG_PER_STEP   2.0f      // 转多少度滚一格（越小越灵敏/越密）
#define SCROLL_SMOOTH_ALPHA    0.35f     // 滚轮速度平滑系数
#define SCROLL_MAX_STEPS      1         // 每 10ms 最多出几格（1 = 每秒最多 100 格，最均匀）
#define SCROLL_HOLD_MS        80        // 滚轮模式下按住左右键，多久滚一格
#define SENS_HOLD_MS          120       // 灵敏度模式下按住左右键，多久调一档（5%）
#define SENS_HOLD_DELAY_MS    350       // 按住后先等多久再开始连续调
#define SCROLL_HOLD_DELAY_MS  300       // 按住后先等多久再开始连续滚

/* ---------------- 按键 ---------------- */
#define BTN_ACTIVE_LOW        1
#define BTN_DEBOUNCE_MS       15
#define BTN_PIN_LEFT          10
#define BTN_PIN_MIDDLE        11
#define BTN_PIN_RIGHT         12

/* ---------------- 手势时序 ---------------- */
#define GESTURE_CLICK_MS      220       // 单击确认等待 = 双击最大间隔
#define GESTURE_LONG_MS       600       // 长按判定
#define GESTURE_REPEAT_MS     120       // 长按后重复触发周期
#define COMBO_WINDOW_MS       80        // 组合键窗口

/* ---------------- RGB 指示灯 ---------------- */
#define RGB_TYPE              1         // 1=WS2812   0=三路 PWM 共阴
#define RGB_PIN               48
#define RGB_PIN_R             4
#define RGB_PIN_G             5
#define RGB_PIN_B             6
#define RGB_BRIGHTNESS        40        // 0~255，整体亮度
#define LED_REFRESH_MS        20        // 灯效刷新周期（也是任务表里的周期）
