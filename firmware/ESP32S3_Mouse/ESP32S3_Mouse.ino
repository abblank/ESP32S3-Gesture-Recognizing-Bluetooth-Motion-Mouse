/**
 * ESP32-S3 BLE 体感鼠标（飞鼠）+ 三键 + 手势状态机 + 自定义 HID 手势报告
 *
 * 本文件只负责组装，功能都在同目录的模块里：
 *
 *   config.h        所有可调参数：固件版本、引脚、方向宏、灵敏度、时序、灯亮度
 *   sys_tick.*      1ms 硬件节拍 + 任务表（周期写在 sys_tick.cpp）
 *   imu.*           MPU6050 -> 零偏 -> Mahony -> 两个控制角 angle_x / angle_z
 *   motion.*        角度 -> 速度 -> 位移（中键单击可暂停）
 *   buttons.*       按键去抖 + 手势状态机，只产出事件
 *   actions.*       手势 -> 功能，默认绑定全在 actions_init()
 *   dtw.*           手势录制骨架（中键长按录、双击识别）
 *   led.*           指示灯模板（灯效表在 led.cpp 顶部）
 *   hid_mouse.*     BLE HID：鼠标报告(1) + 厂商自定义报告(2)
 *
 * 加功能：actions.cpp 里写 xxx_callback -> actions_init() 里 buttons_bind
 *         需要新周期就在 sys_tick.cpp 的 task[] 加一行
 */

#include "config.h"
#include "sys_tick.h"
#include "imu.h"
#include "buttons.h"
#include "actions.h"
#include "led.h"
#include "hid_mouse.h"

void setup()
{
  sys_tick_init();                    // 先把 1ms 节拍跑起来
  Serial.begin(115200);
  wait_tick(200);                     // 等串口起来（不占用 delay）

  DBG("\n[BOOT] %s | FW=%s | TEST_MODE=%d\n", MOUSE_DEVICE_NAME, FW_VERSION, TEST_MODE);

  hid.begin();                        // BLE 在独立任务里初始化
  led_init();
  buttons_init();
  actions_init();                     // 手势绑定 + dtw 初始化

#if TEST_MODE == 0
  if (imu_init()) imu_cali_start();
  else            DBG("[BOOT] MPU 初始化失败，看上面的 I2C 诊断\n");
#else
  led_follow_link();                  // 测试模式没有 IMU，直接跟连接状态走
#endif
}

void loop()
{
  system_proc();                      // 节拍由硬件定时器给，循环只管跑任务
}
