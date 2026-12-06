/*
 * gps_tasks.cpp — GPS 后台任务：死循环里读串口、喂解析器、刷新缓存
 *
 * 数据流角色：startGpsTasks() 创建任务后，readGpsTask() 永续循环：把
 * gps.cpp 初始化的串口 g_gpsSerial 到达的字节逐个喂给 TinyGPSPlus 解析器
 * g_gps；每解析完一条语句就调用 gps_cache.cpp 的 update() 刷新缓存，
 * 供 rc_ble_tasks.cpp 打包成 BLE 通知发给手机。
 *
 * 本文件用到的概念：
 * - FreeRTOS 任务：带独立栈的“线程”；任务函数不允许 return，所以主体是
 *   while(true) 死循环；vTaskDelay() 主动让出 CPU 一小段时间，让低优先级
 *   任务与空闲任务也有机会运行。
 * - xTaskCreatePinnedToCore：创建任务并固定到指定核。参数依次为：任务函数、
 *   任务名、栈字节数、任务参数、优先级、任务句柄、核编号。
 * - 栈(stack)：存放局部变量与函数调用现场的内存区域，过小会“栈溢出”死机。
 * - pdMS_TO_TICKS：把毫秒换算成调度节拍(tick)；vTaskDelay 以 tick 计时。
 * - Arduino 串口 API：available()=接收缓冲区里待读的字节数；read()=取走 1 字节。
 * - TinyGPSPlus 的 encode()：喂入 1 个字节；恰好凑完一条完整 NMEA 语句时
 *   返回 true(此时该语句的解析结果即可读取)。
 */
#include "gps_tasks.h"

#include <cstdlib>
#include <cstring>

#include "gps.h"
#include "rc_ble.h"
#include "gps_cache.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

// 日志标签，用法见 gps.cpp 开头说明。
static const char *TAG = "gps_task";

// 任务栈 4096 字节：栈存放局部变量和函数调用现场；NMEA 解析需要临时空间，
// 栈太小会“栈溢出”导致死机，太大则浪费本就稀缺的内存。
constexpr uint32_t GPS_TASK_STACK_SIZE = 4096;

// 前置声明：先告诉编译器“这个函数在下面定义”，startGpsTasks 才能引用它。
static void readGpsTask(void*);

/**
 * @brief 初始化 GPS 缓存并创建后台读取任务(程序启动时调用一次)。
 *
 * @param xCoreID 新任务固定运行的 CPU 核编号(ESP32-S3 为 0 或 1)。
 * @return 无(void)；若任务创建失败它不会运行，这里未检查创建返回值。
 */
void startGpsTasks(BaseType_t xCoreID) {
	initGpsCache();
	xTaskCreatePinnedToCore(readGpsTask, "GPS_Read", GPS_TASK_STACK_SIZE, NULL, PRIO_GPS_READ, NULL, xCoreID);
	// 参数依次：任务函数 / 任务名“GPS_Read”(调试用) / 栈 4096 字节 / 任务参数
	// (NULL=无) / 优先级 PRIO_GPS_READ(6) / 任务句柄(NULL=不需要) / 核 xCoreID。
	ESP_LOGI(TAG, "Start reading GPS");
}

/**
 * @brief GPS 读取任务主体：永续循环“读串口→喂解析器→每解析完一句就刷新缓存”。
 *
 * @param pvParameters 创建任务时传入的参数(这里恒为 NULL，忽略)。
 * @return 无(void)；FreeRTOS 任务不允许返回，所以主体是死循环。
 */
/**
 * @brief FreeRTOS task that continuously reads and parses NMEA data from the GPS bolt-on.
 */
void readGpsTask(void* pvParameters) {
	(void)pvParameters;
	// 显式声明“忽略该参数”，避免编译器警告。
	// 开机第一拍：给“模块接入检测”记 10 秒观察窗口的起点(实现见 gps.cpp)。
	gpsPollModulePresence();
	while (true) {
	// 任务主体：永不退出的循环(FreeRTOS 任务函数不允许 return)。
		bool sentenceCompleted = false;
		bool receivedAnyByte = false;
		// NMEA 原始行镜像（仅用于诊断日志：看清模块到底在发什么、每秒几条）
		static char s_line[128];
		static size_t s_lineLen = 0;
		static char s_lastSentence[128] = {0};
		// 最后一条 GSV（卫星视野清单）原文：GSV 的字段 3 = 视野内卫星总数，
		// 后面的四元组还带每颗卫星的载噪比(C/N0)——判断"天线到底能不能看见天空"全靠它。
		static char s_lastGsv[160] = {0};
		static uint32_t s_sentences = 0;
		
		while (g_gpsSerial.available() > 0) {
		// 只要有字节就一口气读完，把缓冲区里攒的数据全部处理掉。
			const char c = static_cast<char>(g_gpsSerial.read());
			if (c == '$') { s_lineLen = 0; }
			if (s_lineLen < sizeof(s_line) - 1) { s_line[s_lineLen++] = c; }
			if (g_gps.encode(c)) {
			// 逐字节喂给解析器；返回 true=恰好凑完一条完整 NMEA 语句。
				sentenceCompleted = true;
				s_sentences++;
				s_line[s_lineLen] = 0;
				memcpy(s_lastSentence, s_line, s_lineLen + 1);
				if (strstr(s_lastSentence, "GSV") != nullptr) {
					memcpy(s_lastGsv, s_lastSentence, s_lineLen + 1);
				}
				if (!strncmp(s_lastSentence, "$PAIR", 5)) {
					// 模块对 PAIR 指令的应答（PAIR001=ACK），单独打出来便于确认指令是否生效
					ESP_LOGI(TAG, "gps: module reply %s", s_lastSentence);
				}
			}
			receivedAnyByte = true;
		}
		if (sentenceCompleted) {
			g_gpsCacheStore.update();
			// 有语句解析完成才刷新缓存：把解析器里最新的定位数据搬进缓存。
		}
		// 模块接入检测①：本轮只要收到过字节就报告状态机(首次调用会把状态翻转
		// 为“已接入”并打一条日志，之后调用是空操作)。模块即插即用：开机后才
		// 插上也能自动识别。
		if (receivedAnyByte) {
			gpsNoteUartActivity();
		}
		// 模块接入检测②：开机 10 秒仍无任何字节 → 判定未接模块，打一条提示
		// 日志(只打一次)，固件继续按“仅 CAN”模式正常运行。
		gpsPollModulePresence();
		// 模块真正开始吐 NMEA 后，才下发「五星座 + 10Hz」配置——上电瞬间发会被吞掉。
		static bool s_cfgApplied = false;
		if (receivedAnyByte && !s_cfgApplied) {
			s_cfgApplied = true;
			gpsApplyModuleConfig();
		}
		// 每 10 秒打一次「卫星/定位」状态：区分「只是有字节」和「NMEA 真的能解析」。
		// sats=可见卫星数，fix=1 表示已有定位解，hdop=水平精度因子(×100)。
		static uint32_t s_lastStatusMs = 0;
		if (millis() - s_lastStatusMs >= 10000) {
			s_lastStatusMs = millis();
			// chars=收到字节数 / pass=校验和通过的语句数 / fail=校验失败的语句数
			// （pass>0 说明波特率与接线都对，只是还没锁星；pass==0 且 chars>0 说明数据是乱码）
			// 从最后一条 GSV 里数「视野内卫星数」（第 3 个逗号后的数字）
			unsigned int inView = 0;
			if (s_lastGsv[0] != 0) {
				int commas = 0;
				for (const char* p = s_lastGsv; *p != 0; ++p) {
					if (*p == ',' && ++commas == 3) {
						inView = static_cast<unsigned int>(strtoul(p + 1, nullptr, 10));
						break;
					}
				}
			}
			ESP_LOGI(TAG, "gps: sats=%u fix=%u hdop=%u inview=%u chars=%lu pass=%lu fail=%lu sent=%lu",
			         static_cast<unsigned>(g_gps.satellites.isValid() ? g_gps.satellites.value() : 0),
			         static_cast<unsigned>(g_gps.location.isValid() ? 1 : 0),
			         static_cast<unsigned>(g_gps.hdop.isValid() ? g_gps.hdop.value() : 0),
			         inView,
			         static_cast<unsigned long>(g_gps.charsProcessed()),
			         static_cast<unsigned long>(g_gps.passedChecksum()),
			         static_cast<unsigned long>(g_gps.failedChecksum()),
			         static_cast<unsigned long>(s_sentences));
			// 同时把最后一条 GSV 原文打出来：看不清天空时它会是空的或卫星数=0
			ESP_LOGI(TAG, "gps: last GSV = %s", s_lastGsv[0] != 0 ? s_lastGsv : "(none)");
		}

		vTaskDelay(pdMS_TO_TICKS(1));
		// 休眠约 1 毫秒再循环：既不空转烧 CPU，又能跟上 10Hz 的数据流。
	}
}
