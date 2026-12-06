/*
 * gps.h — GPS 环节的公共声明：引脚/波特率/频率常量 + 三个全局对象 + 初始化函数
 *
 * 数据流角色：本文件只“声明”不“实现”——声明 GPS 模块接在哪些引脚、串口多快、
 * 每秒输出几次定位，以及串口/解析器/VDOP 字段三个全局对象。实现都在 gps.cpp；
 * gps_tasks.cpp 的后台任务把串口数据喂给解析器，gps_cache.cpp 缓存解析结果，
 * 最后由 rc_ble_tasks.cpp 打包成 BLE 发给手机上的 RaceChrono 计时 App。
 *
 * 本文件用到的概念：
 * - #pragma once：头文件保护，防止同一头文件被 include 多次导致重复定义。
 * - UART(串口)：两根线(TX 发送/RX 接收)逐位传输字节的硬件通信方式；波特率
 *   (baud rate)=每秒传输的符号数，115200 波特率约每秒 11520 字节(每字节实际
 *   占 10 位：1 起始位+8 数据位+1 停止位)。
 * - GPIO(通用输入输出引脚)：芯片上可由程序控制的引脚；gpio_num_t 是 ESP-IDF
 *   (乐鑫官方底层库)定义的引脚编号类型。
 * - NMEA 0183：GPS 模块输出(也接受输入)的标准文本协议，每条语句以 '$' 开头、
 *   以 '*' 加两位十六进制校验和结尾，如 “$GNGGA,...*5A”(算法见 gps.cpp)。
 * - TinyGPSPlus：把 NMEA 文本解析成经纬度/速度等数据的三方库；TinyGPSCustom
 *   是它解析“非标准字段”的扩展口(本项目的 VDOP 就靠它)。
 * - VDOP(垂直精度因子)：卫星几何分布对“高度”误差的放大倍数，越小越准；
 *   取自 GNGSA 语句(全星座版 GSA 语句，取代只描述 GPS 的 GPGSA)第 17 字段。
 * - constexpr / static：constexpr=编译期常量(不许改)；static=仅本文件可见。
 */
#pragma once
#include <Arduino.h>
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>

// 【接线】GPS 模块是微雪(Waveshare)的 LC76G 模组，装在 ESP32-S3-RS485-CAN
// 主板的 SH1.0 4-pin 座上，走 UART(串口)通信。串口必须“交叉接线”：本机发送脚
// 接对方接收脚。逐脚接线表见 docs/wiring 或 README 的“接线”一节。
// LC76G GPS module (Waveshare LC76G GPS Module).
// UART1 on the ESP32-S3-RS485-CAN mainboard, wired over the SH1.0 4-pin port:
//   GPIO1 (SH1.0 pin TX)  -> LC76G UART RX  (we transmit commands to the module)
//   GPIO2 (SH1.0 pin RX)  -> LC76G UART TX  (we receive NMEA from the module)
// See docs/wiring or README "接线" for the pin-by-pin table.
// GPS 模块接线的两个引脚号(GPIO=通用输入输出引脚，芯片上可由程序控制的金属脚)：
static constexpr gpio_num_t GPS_TX_PIN = GPIO_NUM_1; // ESP32-S3 output -> LC76G RX
static constexpr gpio_num_t GPS_RX_PIN = GPIO_NUM_2; // ESP32-S3 input  <- LC76G TX

// 串口波特率(传输速度)设为 115200，“8N1”=每帧 8 个数据位、无校验位、1 个停止位。
// LC76G 出厂即按 115200 8N1 配置好，所以上电后不用先“切换波特率”再通信
// (老款 ASL 外挂模块基于 SkyTraq 方案，出厂 9600，每次上电都得先跳波特率)。
// The LC76G ships with its UART factory-configured at 115200 8N1, so unlike
// the old SkyTraq-based ASL bolt-on there is no baud-switch dance at startup.
static constexpr uint32_t GPS_BAUD_RATE = 115200;
// 波特率 115200 约等于每秒 11520 字节，对 10Hz 的 NMEA 数据流绰绰有余。

// LC76G maximum update rate is 10 Hz (the old bolt-on did 50 Hz).
static constexpr uint32_t GPS_UPDATE_RATE_HZ = 10;
// 定位输出频率 10Hz = 每秒 10 次定位，即每 100ms 出一组新经纬度/速度；
// 10Hz 已是 LC76G 的上限(老外挂模块曾可跑 50Hz)，赛道计时足够用。

// 下面三个全局对象定义在 gps.cpp。“extern”=此处只声明“它存在于别处”，
// 使所有包含本头的文件都能使用它们：
extern HardwareSerial g_gpsSerial;
// g_gpsSerial：ESP32-S3 的第 1 路硬件串口(UART1)，专门与 GPS 模块收发数据。
extern TinyGPSPlus g_gps;
// g_gps：NMEA 解析器(TinyGPSPlus 库对象)。gps_tasks.cpp 把串口字节逐个喂给它，
// gps_cache.cpp 再从它读取解析出的时间/位置/速度等数据。
// g_vdop：VDOP(垂直精度因子，衡量高度方向的误差放大倍数，越小越准)自定义
// 字段。它藏在 GNGSA 语句(GN=多星座通用前缀；GSA 语句列出参与定位的卫星和
// 精度因子)的第 17 个字段里，TinyGPSPlus 原生不解析，要用 TinyGPSCustom 指定
// “监听哪条语句的第几个字段”——绑定代码在 gps.cpp。
// Vertical DOP from the combined GNGSA sentence, field 17 (all-constellation
// receivers emit GNGSA instead of GPGSA).
extern TinyGPSCustom g_vdop;

/**
 * @brief 初始化 GPS：打开串口并向模块发送 $PAIR 配置命令(实现见 gps.cpp)。
 * @return 串口打开成功返回 true。
 */
bool initGps();

/**
 * @brief 把「五星座 + 10Hz」配置下发给 LC76G（模块已开始输出 NMEA 后调用）。
 *
 * 必须等模块启动完成再发：上电瞬间发虽然会收到 ACK，但速率不会真正改变
 * （2026-12-06 实测：ACK 成功、查询仍是 1000ms=1Hz）。gps_tasks 在收到
 * 第一个 NMEA 字节时调用一次。
 */
void gpsApplyModuleConfig();

// ============================================================================
// 模块接入自动识别（auto-detect）——"没接 GPS 也不影响固件正常运行"
// ============================================================================
// 原理：模块只要接上（SH1.0 插好、供电正常），哪怕在室内没定位，也会立刻
// 持续吐 NMEA 字节；反过来没接模块时串口永远不会收到任何字节。所以"串口
// 有没有来过字节"就能可靠分辨接没接，而不需要额外的检测引脚。
// 状态由 gps_tasks.cpp 的读取任务维护：读到字节 → gpsNoteUartActivity()；
// 每轮循环 → gpsPollModulePresence()（开机 10 秒仍无字节则打一条"未接入"
// 日志，之后不再重复刷屏）。其他模块用 gpsModuleConnected() 查询：
//   - alarm.cpp：未接入时不做"无定位"报警（未接入≠故障，不该黄屏响蜂鸣）。
//   - 接上就自动恢复：哪怕开机后热插拔，字节一来状态即翻转为已接入。

/**
 * @brief 读取任务每次从 GPS 串口读到 ≥1 字节时调用（实现见 gps.cpp）。
 *        首次调用会把接入状态翻转为 true 并打一条日志。
 */
void gpsNoteUartActivity();

/**
 * @brief 读取任务每轮循环调用一次（实现见 gps.cpp）：维护"开机 10 秒无
 *        字节 → 打一次未接入日志"的提示逻辑。
 */
void gpsPollModulePresence();

/**
 * @brief GPS 模块当前是否已接入（收到过 NMEA 字节）。实现见 gps.cpp。
 * @return 收到过至少 1 字节返回 true；从未收到返回 false。
 */
bool gpsModuleConnected();
