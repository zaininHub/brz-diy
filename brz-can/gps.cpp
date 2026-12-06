/*
 * gps.cpp — GPS 环节的配置执行者：初始化串口、向 LC76G 模块下发 $PAIR 配置命令
 *
 * 数据流角色：上电时 initGps() 打开 UART1(GPIO1 发送/GPIO2 接收，115200 波特
 * 率)，随后用 $PAIR 命令把模块配成“五星座、10Hz”输出。之后 gps_tasks.cpp 的
 * 后台任务从这个串口持续读 NMEA 语句喂给解析器 g_gps；解析结果由 gps_cache.cpp
 * 缓存，最终经 rc_ble_tasks.cpp 通过 BLE 发给手机上的 RaceChrono。
 *
 * 本文件用到的概念：
 * - UART(串口)：两线(TX 发/RX 收)逐位传输字节的硬件接口；波特率 115200=每秒
 *   约 11520 字节(每字节 10 位：起始位+8 数据位+停止位)。LC76G 出厂即 115200 8N1。
 * - NMEA 0183：GPS 行业标准文本协议。语句形如 “$PAIR050,100*2F\r\n”：'$' 起始；
 *   '*' 后跟两位十六进制校验和，其值='$'~'*' 之间所有字符的逐字节异或(XOR，
 *   相同出 0 不同出 1)；以回车+换行(\r\n)结尾。
 * - $PAIR 命令：移远(Quectel)模块的私有配置命令。$PAIR066 开关各卫星星座；
 *   $PAIR050,nnn 设置输出间隔毫秒数(100ms=10Hz，即每秒 10 次定位)。
 * - TinyGPSPlus / TinyGPSCustom：NMEA 解析库；TinyGPSCustom 用于摘取库原生
 *   不解析的字段(本项目：GNGSA 第 17 字段的 VDOP 垂直精度因子)。
 * - ESP_LOGI：乐鑫日志宏(INFO 级别)；TAG 是日志分类标签，便于按模块过滤。
 */
#include "gps.h"

#include <cstdio>
#include <esp_log.h>

// 日志标签：ESP-IDF 的日志系统按 TAG 分类，便于在串口监视器里过滤本模块日志。
static const char *TAG = "gps";

// 下面定义 gps.h 里声明的全局对象。构造参数 1=使用“第 1 路”硬件串口(UART1；
// UART0 一般被烧录/调试口占用，外设常用 UART1/UART2)。
HardwareSerial g_gpsSerial(1);
// NMEA 解析器：gps_tasks.cpp 把串口字节逐个喂给它，其他文件从它读取解析结果。
TinyGPSPlus g_gps;

// 把 g_vdop 绑定到解析器：监听 GNGSA 语句的第 17 个字段(字段从 1 数起)，
// 那里是 VDOP(垂直精度因子)。全星座模块的语句前缀是 “GN”(如 GNGSA)，而
// 不是只有 GPS 时的 “GP”(如 GPGSA)；TinyGPSPlus 原生认得 GNGGA/GNRMC，
// 但自定义字段的语句名必须与模块实际输出的一字不差才能匹配。
// VDOP lives in field 17 (1-based) of the GNGSA sentence.
// All-constellation Quectel modules use the "GN" talker instead of "GP";
// TinyGPSPlus natively accepts GNGGA/GNRMC, custom fields must match exactly.
TinyGPSCustom g_vdop(g_gps, "GNGSA", 17);

/**
 * @brief 计算 NMEA 命令体的校验和('$' 与 '*' 之间的那段文本)。
 *
 * 算法(NMEA 0183 标准规定)：把 body 中每个字符的编码值逐个做异或(XOR：
 * 两个二进制位相同得 0、不同得 1)，得到 1 字节校验和；接收方用同样算法
 * 复核，就能发现语句在传输中是否损坏。
 *
 * @param body 待校验的命令体，不含开头的 '$' 和结尾的 “*XX”，如 “PAIR050,100”。
 * @return 1 字节校验和(0~255)，发送时会格式化成两位十六进制数。
 */
/**
 * @brief Compute the NMEA checksum of a command body (text between '$' and '*').
 *
 * The checksum is the XOR of every character in the body.
 */
static uint8_t nmeaChecksum(const char* body) {
	uint8_t checksum = 0;
	// 校验和累加变量；uint8_t=8 位无符号整数(0~255)，正好装 1 字节校验和。
	while (*body != '\0') {
	// 逐字符扫描，直到 C 字符串的结尾标志 '\0'。
		checksum ^= static_cast<uint8_t>(*body++);
		// ^= 异或累加：把当前字符(*body)纳入校验和，body++ 移到下一个字符。
	}
	return checksum;
}

/**
 * @brief 给命令体补上 '$' 前缀和校验和后缀，把一条完整 $PAIR 命令发给 GPS 模块。
 *
 * @param body 命令体(不带 '$' 与 “*XX”)，如 “PAIR050,100”。校验和在运行时
 *        现算而不是手写死，避免手算出错，改命令后校验和也会自动跟着对。
 */
/**
 * @brief Send a $PAIR... configuration command with a computed checksum.
 *
 * The body is passed without the leading '$' and trailing "*XX", e.g.
 * "PAIR050,100". The checksum is computed at runtime so the commands stay
 * in sync with the source instead of relying on hand-computed constants.
 */
static void sendPairCommand(const char* body) {
	char command[64];
	// 64 字节的临时字符数组，用来拼装完整命令文本。
	snprintf(command, sizeof(command), "$%s*%02X\r\n", body, nmeaChecksum(body));
	// 拼成 “$PAIR050,100*2F\r\n” 这样的完整语句；%02X=校验和按两位大写十六进制输出。
	g_gpsSerial.write(command);
	// 把整条命令文本从串口写出去(发给 GPS 模块)。
	g_gpsSerial.flush();
	// flush：等发送缓冲区真正清空(发完)才返回，确保命令完整送达。
	ESP_LOGI(TAG, "GPS command: %s", command);
}

/**
 * @brief 初始化 LC76G GPS 模块(上电后由主流程调用一次)。
 *
 * 步骤：按 115200 8N1 打开 UART1(GPIO1 发送/GPIO2 接收，出厂波特率，无需
 * 切换)→ 用 $PAIR066 打开 GPS+GLONASS+Galileo+BeiDou+QZSS 五个星座 →
 * 用 $PAIR050,100 把输出间隔设为 100ms(=10Hz，每秒 10 次定位)。
 *
 * 模块断电会忘掉这两项配置，所以每次开机都要重发一遍。10Hz 下位置/速度
 * 语句(GGA/RMC)每 100ms 更新一次；辅助语句(GSA/GSV/VTG 等)仍为 1Hz——
 * 对 VDOP 足够，也不会塞满串口带宽。
 *
 * @return 串口打开成功返回 true(注意：配置命令只是发出，不等待模块应答)。
 */
/**
 * @brief Initialize the LC76G GPS module.
 *
 * - Opens UART1 at 115200 8N1 on GPIO1/2 (factory default baud, no switching).
 * - Enables GPS + GLONASS + Galileo + BeiDou + QZSS ($PAIR066).
 * - Sets the update rate to 10 Hz ($PAIR050,100).
 *
 * The LC76G forgets both settings when power is removed, so they are re-sent
 * on every boot. At 10 Hz the position/speed fields (GGA/RMC) update every
 * 100 ms; auxiliary sentences (GSA/GSV/VTG...) stay at 1 Hz, which is plenty
 * for the VDOP field and keeps the UART bandwidth comfortable.
 *
 * @return true when the serial port opened successfully.
 */

// ============================================================================
// 模块接入自动识别状态（规则见 gps.h 大段注释）
// volatile：状态由 gps_tasks 的任务写、报警等任务读，禁止寄存器缓存式优化。
// ============================================================================
static volatile bool s_moduleConnected = false; // 收到过 NMEA 字节即 true
static bool s_absenceLogged = false;            // "未接入"提示只打一次（仅本任务读写，无需 volatile）
static uint32_t s_firstPollMs = 0;              // 第一次 poll 的时刻，10s 倒计时从这里起算

void gpsNoteUartActivity() {
	if (!s_moduleConnected) {
		// 开机以来第一次收到 GPS 字节：翻转状态 + 打一条日志（终身一次量级）。
		s_moduleConnected = true;
		ESP_LOGI(TAG, "GPS module detected (NMEA data received)");
	}
}

void gpsPollModulePresence() {
	const uint32_t now = millis();
	// Arduino 的 millis()：上电以来经过的毫秒数（约 49 天后回绕，这里不涉及）。
	if (s_firstPollMs == 0) {
		s_firstPollMs = now; // 第一拍：记住起点，10 秒判定从现在开始数
		return;
	}
	if (!s_moduleConnected && !s_absenceLogged && now - s_firstPollMs >= 10000) {
		// 开机 10 秒仍一个字节都没有 → 模块没接。打一条就闭嘴，固件照常跑：
		// CAN 数据、蓝牙、报警全部不受影响（报警侧用 gpsModuleConnected() 屏蔽
		// "无定位"误报）。之后热插拔上模块，gpsNoteUartActivity() 会自动上线。
		s_absenceLogged = true;
		ESP_LOGW(TAG, "GPS module not detected (no NMEA for 10s) - running CAN-only");
	}
}

bool gpsModuleConnected() { return s_moduleConnected; }

bool initGps() {
	// RX 脚内部上拉：UART 空闲电平是高，LC76G 的 TX 空闲也是高——一致。
	// 模块没插时该脚悬空，悬空线会抖动、被 UART 误判出假起始位、收到噪声字节，
	// "模块接入检测"就会把噪声当成模块误报"已接入"；上拉把悬空稳在高电平，
	// 一个字节都收不到 → 10 秒后正确判定"未接入"。插上模块后上拉被模块 TX
	// 压制（输出阻抗远小于 45k），通信不受影响。
	pinMode(GPS_RX_PIN, INPUT_PULLUP);
	g_gpsSerial.begin(GPS_BAUD_RATE, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
	// 按波特率 115200、8N1 帧格式打开串口；参数依次：波特率、格式、RX 脚、TX 脚。
	delay(100);
	// 等 100 毫秒，给模块留出上电稳定的时间。

	ESP_LOGI(TAG, "LC76G UART ready (115200 baud), config applied when module talks");
	// 配置命令不在这里发：见 gpsApplyModuleConfig() 的说明。
	return true;
}

void gpsApplyModuleConfig() {
	// 为什么不在 initGps() 里发：2026-12-06 台架实测——上电 100ms 就发 $PAIR050,100，
	// 模块会回 ACK($PAIR001,050,1) 但内部仍是 1Hz(查询 $PAIR051 得到 1000)；
	// 等模块真正开始吐 NMEA(即已启动完成)后再发，才真正生效(查询得到 100)。
	// 所以由 gps_tasks 在收到第一个字节时调用本函数。

	// Constellations: GPS, GLONASS, Galileo, BeiDou, QZSS on; NavIC off.
	sendPairCommand("PAIR066,1,1,1,1,1,0");
	// 五个 1 依次打开 GPS/GLONASS/Galileo/BeiDou/QZSS，末尾的 0 关闭 NavIC(印度区域系统)。
	delay(50);

	// 100 ms update interval = 10 Hz.
	sendPairCommand("PAIR050,100");
	// 100=输出间隔 100 毫秒，即 10Hz(每秒 10 次定位)。
	delay(50);

	// 查询当前速率，验证是否真的生效(应答形如 $PAIR051,100*13 = 100ms)。
	sendPairCommand("PAIR051");
	ESP_LOGI(TAG, "LC76G config applied (5 constellations, %u Hz)", GPS_UPDATE_RATE_HZ);
}
