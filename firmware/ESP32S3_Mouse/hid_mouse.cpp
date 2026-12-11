#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLESecurity.h>
#include <BLE2902.h>
#include <BLEHIDDevice.h>
#include <HIDTypes.h>

#include <string.h>

#include "hid_mouse.h"
#include "config.h"

/* ============================================================
 * 报告描述符
 *   报告 1：标准鼠标（按键 5bit + X/Y/Wheel/Pan）
 *   报告 2：厂商自定义 8 字节（手势事件）
 *
 * 注意：多个报告必须显式写 REPORT_ID，且电脑端按 Report ID 分流；
 *       报告数据本身不带 ID（ID 在 Report Reference 描述符里）。
 * ============================================================ */
static const uint8_t _hidReportDescriptor[] = {
  // ---------------- 鼠标 ----------------
  USAGE_PAGE(1),       0x01,        // USAGE_PAGE (Generic Desktop)
  USAGE(1),            0x02,        // USAGE (Mouse)
  COLLECTION(1),       0x01,        // COLLECTION (Application)
  REPORT_ID(1),        0x01,        //   REPORT_ID (1)

  USAGE(1),            0x01,        //   USAGE (Pointer)
  COLLECTION(1),       0x00,        //   COLLECTION (Physical)
  // 按键 5 bit
  USAGE_PAGE(1),       0x09,        //     USAGE_PAGE (Button)
  USAGE_MINIMUM(1),    0x01,
  USAGE_MAXIMUM(1),    0x05,
  LOGICAL_MINIMUM(1),  0x00,
  LOGICAL_MAXIMUM(1),  0x01,
  REPORT_SIZE(1),      0x01,
  REPORT_COUNT(1),     0x05,
  HIDINPUT(1),         0x02,        //     INPUT (Data,Var,Abs)
  // 3 bit 填充
  REPORT_SIZE(1),      0x03,
  REPORT_COUNT(1),     0x01,
  HIDINPUT(1),         0x03,        //     INPUT (Const,Var,Abs)
  // X / Y / Wheel
  USAGE_PAGE(1),       0x01,
  USAGE(1),            0x30,        //     USAGE (X)
  USAGE(1),            0x31,        //     USAGE (Y)
  USAGE(1),            0x38,        //     USAGE (Wheel)
  LOGICAL_MINIMUM(1),  0x81,        //     -127
  LOGICAL_MAXIMUM(1),  0x7f,        //      127
  REPORT_SIZE(1),      0x08,
  REPORT_COUNT(1),     0x03,
  HIDINPUT(1),         0x06,        //     INPUT (Data,Var,Rel)
  // 横向滚轮 AC Pan
  USAGE_PAGE(1),       0x0c,
  USAGE(2),            0x38, 0x02,  //     USAGE (AC Pan)
  LOGICAL_MINIMUM(1),  0x81,
  LOGICAL_MAXIMUM(1),  0x7f,
  REPORT_SIZE(1),      0x08,
  REPORT_COUNT(1),     0x01,
  HIDINPUT(1),         0x06,
  END_COLLECTION(0),
  END_COLLECTION(0),

  // ---------------- 厂商自定义（手势事件） ----------------
  USAGE_PAGE(2),       0xFF, 0x00,  // USAGE_PAGE (Vendor Defined 0xFF00)
  USAGE(1),            0x01,
  COLLECTION(1),       0x01,        // COLLECTION (Application)
  REPORT_ID(1),        0x02,        //   REPORT_ID (2)
  USAGE(1),            0x02,
  LOGICAL_MINIMUM(1),  0x00,
  LOGICAL_MAXIMUM(2),  0xFF, 0x00,  //   0 ~ 255
  REPORT_SIZE(1),      0x08,
  REPORT_COUNT(1),     0x08,        //   8 字节
  HIDINPUT(1),         0x02,        //   INPUT (Data,Var,Abs)
  END_COLLECTION(0),

  // ---------------- 轨迹数据（32 字节，设备 -> PC） ----------------
  USAGE_PAGE(2),       0xFF, 0x00,
  USAGE(1),            0x03,
  COLLECTION(1),       0x01,
  REPORT_ID(1),        0x03,
  USAGE(1),            0x03,
  LOGICAL_MINIMUM(1),  0x00,
  LOGICAL_MAXIMUM(2),  0xFF, 0x00,
  REPORT_SIZE(1),      0x08,
  REPORT_COUNT(1),     0x20,        //   32 字节
  HIDINPUT(1),         0x02,
  END_COLLECTION(0),

  // ---------------- 命令（PC -> 设备，8 字节） ----------------
  USAGE_PAGE(2),       0xFF, 0x00,
  USAGE(1),            0x04,
  COLLECTION(1),       0x01,
  REPORT_ID(1),        0x04,
  USAGE(1),            0x04,
  LOGICAL_MINIMUM(1),  0x00,
  LOGICAL_MAXIMUM(2),  0xFF, 0x00,
  REPORT_SIZE(1),      0x08,
  REPORT_COUNT(1),     0x08,
  HIDOUTPUT(1),        0x02,
  END_COLLECTION(0),

  // ---------------- 命令（Feature 版，同一份内容） ----------------
  USAGE_PAGE(2),       0xFF, 0x00,
  USAGE(1),            0x05,
  COLLECTION(1),       0x01,
  REPORT_ID(1),        0x05,
  USAGE(1),            0x05,
  LOGICAL_MINIMUM(1),  0x00,
  LOGICAL_MAXIMUM(2),  0xFF, 0x00,
  REPORT_SIZE(1),      0x08,
  REPORT_COUNT(1),     0x08,
  FEATURE(1),          0x02,
  END_COLLECTION(0),
};

/* ============================================================
 * 连接状态回调
 * ============================================================ */
static void (*g_connectCb)(void) = nullptr;   // BLE 连上时的回调（模板同步）

struct MouseHid::ServerCb : public BLEServerCallbacks {
  bool connected = false;
  BLECharacteristic *mouse   = nullptr;
  BLECharacteristic *gesture = nullptr;
  BLECharacteristic *traj    = nullptr;

  static void setNotify(BLECharacteristic *c, bool on)
  {
    if (!c) return;
    BLE2902 *desc = (BLE2902 *)c->getDescriptorByUUID(BLEUUID((uint16_t)0x2902));
    if (desc) desc->setNotifications(on);
  }

  void onConnect(BLEServer *pServer) override
  {
    connected = true;
    setNotify(mouse, true);
    setNotify(gesture, true);
    setNotify(traj, true);          // 不加这句，轨迹报告收不到通知
    DBG("[BLE] 已连接\n");
    if (g_connectCb) g_connectCb();
  }

  void onDisconnect(BLEServer *pServer) override
  {
    connected = false;
    setNotify(mouse, false);
    setNotify(gesture, false);
    setNotify(traj, false);
    DBG("[BLE] 断开，重新广播\n");
    pServer->startAdvertising();
  }
};

/* ============================================================
 * 命令通道（PC -> 设备）
 * ============================================================ */
struct MouseHid::CmdCb : public BLECharacteristicCallbacks {
public:
  void (*fn)(const uint8_t *, size_t) = nullptr;

  void onWrite(BLECharacteristic *c) override
  {
    std::string v = c->getValue();
    if (v.size() >= 3)
      DBG("[HID] 收到命令包 %u 字节: %02X %02X %02X\n",
          (unsigned)v.size(), (uint8_t)v[0], (uint8_t)v[1], (uint8_t)v[2]);
    if (fn && v.size() >= 3) fn((const uint8_t *)v.data(), v.size());
  }
};

void MouseHid::setCommandHandler(void (*cb)(const uint8_t *data, size_t len))
{
  cmdHandler = cb;                 // BLE 任务还没起来也能先登记
  if (cmdCb) cmdCb->fn = cb;
}

void MouseHid::setConnectHandler(void (*cb)(void))
{
  g_connectCb = cb;
}

void MouseHid::setImportHandler(void (*cb)(const uint8_t *data, size_t len))
{
  impHandler = cb;
  if (impCb) impCb->fn = cb;
}

/* ============================================================
 * 实例
 * ============================================================ */
MouseHid hid(MOUSE_DEVICE_NAME, MOUSE_MANUFACTURER, MOUSE_BATTERY_LEVEL);

MouseHid::MouseHid(std::string name, std::string mfr, uint8_t level)
  : batteryLevel(level), deviceName(name), deviceManufacturer(mfr)
{
  conn = new ServerCb();
}

void MouseHid::begin(void)
{
  // BLE 初始化放在独立任务里，setup 不会被拖住
  xTaskCreate(taskServer, "hidServer", 20000, (void *)this, 5, NULL);
}

bool MouseHid::isConnected(void)
{
  return conn && conn->connected;
}

/* ---------------- 鼠标报告 ---------------- */
void MouseHid::move(int8_t x, int8_t y, int8_t wheel, int8_t pan)
{
  if (!isConnected() || !inputMouse) return;

  uint8_t m[5];
  m[0] = btnState;
  m[1] = (uint8_t)x;
  m[2] = (uint8_t)y;
  m[3] = (uint8_t)wheel;
  m[4] = (uint8_t)pan;
  inputMouse->setValue(m, 5);
  inputMouse->notify();
}

void MouseHid::press(uint8_t b)
{
  if (b == (btnState & b)) return;
  btnState |= b;
  move(0, 0, 0, 0);
}

void MouseHid::release(uint8_t b)
{
  if (!(btnState & b)) return;
  btnState &= ~b;
  move(0, 0, 0, 0);
}

void MouseHid::releaseAll(void)
{
  if (!btnState) return;
  btnState = 0;
  move(0, 0, 0, 0);
}

void MouseHid::click(uint8_t b)
{
  press(b);
  release(b);
}

bool MouseHid::isPressed(uint8_t b)
{
  return (btnState & b) != 0;
}

/* ---------------- 自定义报告：手势事件 ---------------- */
void MouseHid::sendGesture(uint8_t evt, uint8_t arg0, uint8_t arg1,
                           uint8_t arg2, uint8_t arg3)
{
#if HID_SERIAL_EVENTS
  // 机器可读的一行，电脑端也可以用串口当通道（默认关闭，省 CPU）
  Serial.printf("[HIDG] %u %u %u %u %u\n", evt, arg0, arg1, arg2, arg3);
#endif

  if (!isConnected() || !inputGesture) {
    DBG("[HID] 手势事件 evt=%d（BLE 未连接，只发了串口）\n", evt);
    return;
  }

  uint8_t g[8];
  g[0] = 0xA5;          // 魔数
  g[1] = evt;
  g[2] = arg0;
  g[3] = arg1;
  g[4] = arg2;
  g[5] = arg3;
  g[6] = seq++;         // 序号
  g[7] = 0xFF;          // 保留
  inputGesture->setValue(g, 8);
  inputGesture->notify();

  DBG("[HID] 手势事件 evt=%d arg=(%d,%d,%d,%d) seq=%d\n",
      evt, arg0, arg1, arg2, arg3, g[6]);
}

void MouseHid::sendTrajChunk(uint8_t slot, uint8_t seq, uint8_t count,
                              const uint8_t *payload, uint8_t len, uint8_t tag)
{
  if (!isConnected() || !inputTraj) return;

  uint8_t buf[32];
  memset(buf, 0, sizeof(buf));
  buf[0] = 0xA5;
  buf[1] = tag;
  buf[2] = slot;
  buf[3] = seq;
  buf[4] = count;
  if (len > 27) len = 27;
  memcpy(buf + 5, payload, len);

  inputTraj->setValue(buf, 32);
  inputTraj->notify();
}

void MouseHid::setBatteryLevel(uint8_t level)
{
  batteryLevel = level;
  if (hidDev) hidDev->setBatteryLevel(level);
}

/* ---------------- BLE 服务任务 ---------------- */
void MouseHid::taskServer(void *pv)
{
  MouseHid *self = (MouseHid *)pv;

  BLEDevice::init(self->deviceName);
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(self->conn);

  self->hidDev = new BLEHIDDevice(server);
  self->inputMouse   = self->hidDev->inputReport(1);   // 鼠标报告
  self->inputGesture = self->hidDev->inputReport(2);   // 手势事件
  self->inputTraj    = self->hidDev->inputReport(3);   // 轨迹分块
  self->outputCmd    = self->hidDev->outputReport(4);  // 命令（PC -> 设备）

  self->featureCmd  = self->hidDev->featureReport(5);  // Feature 版命令

  self->cmdCb = new CmdCb();
  self->cmdCb->fn = self->cmdHandler;
  self->outputCmd->setCallbacks(self->cmdCb);
  self->featureCmd->setCallbacks(self->cmdCb);
  self->conn->mouse   = self->inputMouse;
  self->conn->gesture = self->inputGesture;
  self->conn->traj    = self->inputTraj;

  self->hidDev->manufacturer()->setValue(self->deviceManufacturer);
  self->hidDev->pnp(0x02, 0xe502, 0xa111, 0x0210);
  self->hidDev->hidInfo(0x00, 0x02);

  BLESecurity *pSecurity = new BLESecurity();
  pSecurity->setAuthenticationMode(ESP_LE_AUTH_BOND);

  self->hidDev->reportMap((uint8_t *)_hidReportDescriptor, sizeof(_hidReportDescriptor));
  self->hidDev->startServices();

  // ---- 自定义 GATT 命令服务：Windows 对 BLE HID 写不进去，走这条 ----
  BLEService *cmdSvc = server->createService(BLEUUID((uint16_t)0xFFE0));
  BLECharacteristic *cmdChr = cmdSvc->createCharacteristic(
      (uint16_t)0xFFE1,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  cmdChr->setCallbacks(self->cmdCb);
  cmdSvc->start();

  // ---- 导入轨迹用的通道（16 字节一包，比命令包长） ----
  BLEService *impSvc = server->createService(BLEUUID((uint16_t)0xFFF0));
  BLECharacteristic *impChr = impSvc->createCharacteristic(
      (uint16_t)0xFFF1,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  self->impCb = new CmdCb();
  self->impCb->fn = self->impHandler;
  impChr->setCallbacks(self->impCb);
  impSvc->start();

  BLEAdvertising *adv = server->getAdvertising();
  adv->setAppearance(HID_MOUSE);
  adv->addServiceUUID(self->hidDev->hidService()->getUUID());
  adv->start();

  self->hidDev->setBatteryLevel(self->batteryLevel);
  DBG("[BLE] 广播中: %s\n", self->deviceName.c_str());

  vTaskDelay(portMAX_DELAY);
}
