# ESP32-S3 手势识别蓝牙体感鼠标

基于 ESP32-S3 的 BLE 体感鼠标（飞鼠）。MPU6050 采集六轴数据，经陀螺零偏校准与 Mahony 互补滤波解算姿态，把控制角的变化量映射为光标位移；三路按键接非阻塞手势状态机，中键作为功能键负责暂停、模式循环与识别；手势识别采用 DTW 模板匹配，识别结果通过自定义 HID 报告发给电脑，由上位机执行打开应用、打开网址、输入文字、发送按键、语音输入与窗口控制等动作。设备通过 BLE HID 免驱连接，无需专用接收器。

## 目录结构

```
firmware/ESP32S3_Mouse/   固件（Arduino）
  ESP32S3_Mouse.ino       只做组装，其余按功能拆分
  config.h                所有可调参数：引脚、方向、灵敏度、时序
  sys_tick.*              1ms 硬件节拍 + 任务表
  imu.*                   MPU6050 驱动、零偏校准、Mahony、控制角
  motion.*                角度 -> 位移映射、三种模式
  buttons.*               去抖 + 手势状态机，只产事件
  actions.*               手势 -> 功能，绑定表在 actions_init()
  dtw.*                   轨迹录制、模板存储（NVS）、DTW 匹配
  led.*                   状态灯模板
  hid_mouse.*             鼠标报告 + 三类自定义报告

pc/                       电脑端（Python）
  gui.py                  图形界面：8 个手势槽位、日志、灵敏度
  mouse_gesture.py        设备通信与动作执行
  gestures.json           手势编号 -> 动作 映射
  requirements.txt        依赖

hardware/pcb/             Gerber 文件（PCB 源工程未公开）
hardware/3d/              外壳模型（上壳、下壳、整体）
```

## 硬件

| 信号 | 引脚 |
| --- | --- |
| MPU6050 SDA / SCL | GPIO8 / GPIO9（I2C 400kHz，地址 0x68） |
| 左键 / 中键 / 右键 | GPIO10 / GPIO11 / GPIO12（内部上拉，低有效） |
| WS2812 DIN | GPIO48 |

- 主控：ESP32-S3 模组 N16R8（16MB Flash + 8MB OPI PSRAM）
- 惯性模块：MPU6050（GY-521），3.3V 供电，AD0 接地
- 按键另一端统一接 GND

## 固件编译

环境为 arduino-cli 加 ESP32 Arduino 核心 2.0.17（BLE 鼠标库依赖经典 BLE 接口，3.x 不兼容）。

```bash
arduino-cli core install esp32:esp32@2.0.17
arduino-cli lib install "Adafruit NeoPixel"
```

还需要 BLE 鼠标库：把 [ESP32-BLE-Mouse](https://github.com/T-vK/ESP32-BLE-Mouse) 的 ESP32-S3 分支（[mayermakes/ESP32-s3-BLE-Mouse](https://github.com/mayermakes/ESP32-s3-BLE-Mouse)）放进 Arduino 的 libraries 目录。

```bash
arduino-cli compile -b esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=huge_app firmware/ESP32S3_Mouse
arduino-cli upload  -b esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=huge_app -p COM3 firmware/ESP32S3_Mouse
```

## 电脑端

```bash
pip install -r pc/requirements.txt
python pc/gui.py
```

界面顶部选设备与串口，右侧 8 个槽位可命名、选动作、填参数，并用“学 / 轨 / 删”管理模板；手势识别结果会实时显示在左侧日志里。动作配置保存在 `gestures.json`。

## 交互

| 按键 | 手势 | 功能 |
| --- | --- | --- |
| 左键 / 右键 | 按下与松开 | 指针模式转发 HID；滚动模式改为滚轮；灵敏度模式改为加或减 |
| 中键 | 单击 | 暂停或恢复鼠标（中键不发给电脑） |
| 中键 | 长按 | 指针 / 滚动 / 灵敏度三种模式循环 |
| 中键 | 双击 | 采集 2 秒轨迹并与模板比对，识别手势 |
| 左键 + 右键 | 组合 | 重新校准陀螺零偏 |
| 左键 + 中键 | 组合 | 清空全部手势模板 |
| 中键 + 右键 | 组合 | 串口打印当前状态 |

手势模板共 8 条，每条 200 点（2 秒，10ms 一点），保存在 NVS 分区，断电与重新烧录（不整片擦除）都不会丢失。

## 说明

- 姿态解算只做俯仰与横滚的观测修正，偏航不可观测；控制光标用的是陀螺角速度积分得到的两个控制角，轴的选择与取反都在 `config.h` 里。
- 光标位移取的是角度变化量，所以倾斜保持不动时光标停住，转动手腕按转动量移动。
- 手势匹配先做 z 归一化（减均值、除以均方根），再加 ±20% 的 Sakoe-Chiba 带约束，起始角度与幅度不影响识别。
