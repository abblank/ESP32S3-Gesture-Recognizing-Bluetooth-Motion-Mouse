#pragma once
/* ============================================================
 * HID 输出层（从 ESP32_BLE_Mouse_S3 改出来的本工程副本）
 *
 * 和原库的区别：
 *   1) 鼠标报告改成 Report ID = 1（方便和下面的自定义报告共存）
 *   2) 新增 Report ID = 2 的「厂商自定义报告」，8 字节，用来把
 *      手势事件发给电脑端程序（hidapi / Python / C# 都能读）
 *
 * 自定义报告格式（Report ID = 2）：
 *   [0] 0xA5        固定魔数，电脑端用来确认是手势包
 *   [1] evt         事件号，见下面 HID_EVT_xxx
 *   [2..5] arg0~arg3  事件参数（比如手势编号、置信度、采样点数）
 *   [6] seq         序号，自增，丢包能看出来
 *   [7] 0xFF        保留
 *
 * 电脑端处理流程（建议）：
 *   监听 Report ID=2 的输入报告 -> 按 evt 分派 ->
 *   HID_EVT_PLAY_DONE 里的 arg0 就是识别出的手势编号 ->
 *   查表打开/关闭/最小化对应程序
 * ============================================================ */

#include <Arduino.h>
#include <string>

class BLECharacteristic;
class BLEHIDDevice;

/* 鼠标按键位（对应报告里 5 个 button bit） */
#define HID_LEFT     0x01
#define HID_RIGHT    0x02
#define HID_MIDDLE   0x04

/* 手势事件号 */
#define HID_EVT_NONE         0x00
#define HID_EVT_LEARN_START  0x01   // 开始学习手势
#define HID_EVT_LEARN_DONE   0x02   // 学习结束，arg0=模板号(1起), arg1=点数, arg2=已有模板位图
#define HID_EVT_PLAY_START   0x03   // 开始识别
#define HID_EVT_PLAY_DONE    0x04   // 识别完成，arg0=模板号(0=没认出来), arg1=距离, arg2=模板位图
#define HID_EVT_PAUSE        0x05   // 鼠标暂停
#define HID_EVT_RESUME       0x06   // 鼠标恢复
#define HID_EVT_BTN          0x07   // 按键边沿：arg0=按键位(1左2右4中) arg1=1按下/0松开 arg2=按键序号
#define HID_EVT_SLOT_DEL     0x08   // 某个模板被删除：arg0=槽位(1起) arg2=剩余模板位图
#define HID_EVT_SYNC         0x09   // 连上后开始同步：arg0=模板位图，随后会推送各槽轨迹
#define HID_EVT_SENS         0x0A   // 灵敏度变化：arg0=百分比(100=1.00x)

class MouseHid {
public:
  MouseHid(std::string deviceName, std::string deviceManufacturer, uint8_t batteryLevel = 100);

  void begin(void);                        // 起 BLE（内部开任务，不阻塞）
  bool isConnected(void);

  void move(int8_t x, int8_t y, int8_t wheel = 0, int8_t pan = 0);
  void press(uint8_t b);
  void release(uint8_t b);
  void releaseAll(void);
  void click(uint8_t b);
  bool isPressed(uint8_t b);

  void sendGesture(uint8_t evt, uint8_t arg0 = 0, uint8_t arg1 = 0,
                   uint8_t arg2 = 0, uint8_t arg3 = 0);

  /* 赛道数据（Report ID=3，32 字节）：
   *   [0]=0xA5 [1]=0x30 [2]=槽位 [3]=块序号 [4]=本块点数 [5..]=(x,z) 各 1 字节 */
  void sendTrajChunk(uint8_t slot, uint8_t seq, uint8_t count,
                     const uint8_t *payload, uint8_t len, uint8_t tag = 0x30);

  /* 电脑 -> 设备的命令（Report ID=4，8 字节）：
   *   [0]=0xA5 [1]=命令 [2]=槽位 [3..7] 保留
   *   1=学到指定槽位 2=删除该槽 3=清空 4=上传轨迹 */
  void setCommandHandler(void (*cb)(const uint8_t *data, size_t len));
  void setConnectHandler(void (*cb)(void));     // BLE 连上时回调（用来把模板同步给 PC）
  void setImportHandler(void (*cb)(const uint8_t *data, size_t len));  // 导入轨迹分包

  void setBatteryLevel(uint8_t level);

  uint8_t     batteryLevel;
  std::string deviceName;
  std::string deviceManufacturer;

private:
  struct ServerCb;
  struct CmdCb;
  static void taskServer(void *pv);

  BLEHIDDevice      *hidDev       = nullptr;
  BLECharacteristic *inputMouse   = nullptr;
  BLECharacteristic *inputGesture = nullptr;
  BLECharacteristic *inputTraj    = nullptr;
  BLECharacteristic *outputCmd    = nullptr;
  BLECharacteristic *featureCmd   = nullptr;
  CmdCb             *cmdCb        = nullptr;
  CmdCb             *impCb        = nullptr;
  void            (*cmdHandler)(const uint8_t *, size_t) = nullptr;
  void            (*impHandler)(const uint8_t *, size_t) = nullptr;
  ServerCb          *conn         = nullptr;
  uint8_t            btnState     = 0;
  uint8_t            seq          = 0;
};

extern MouseHid hid;   // 全局唯一实例，定义在 hid_mouse.cpp
