/*!
	\file
	\brief Класс управления SIM68MD через UART.
	\authors Близнец Р.А. (r.bliznets@gmail.com)
	\version 1.5.1.0
	\date 16.11.2023
*/

#include "SIM68MD.h"
#include "CDateTimeSystem.h"
#include "CNvsSystem.h"
#include "CTrace.h"
#include "driver/gpio.h"
#include "esp_private/esp_gpio_reserve.h"
#include "esp_timer.h"
#include <cstring>
#include <sys/time.h>

// Task timeout setting for Watchdog Timer compatibility
#ifdef CONFIG_ESP_TASK_WDT
#if CONFIG_ESP_TASK_WDT_TIMEOUT_S > 1
#define TASK_MAX_BLOCK_TIME pdMS_TO_TICKS(1000)
#else
#define TASK_MAX_BLOCK_TIME pdMS_TO_TICKS((CONFIG_ESP_TASK_WDT_TIMEOUT_S - 1) * 1000 + 500)
#endif
#else
#define TASK_MAX_BLOCK_TIME portMAX_DELAY ///< Maximum task block time
#endif

// Tag for GPS event logging
static const char *TAG = "gps";
// Commands for controlling the SIM68MD module - both protocol variants
// (the actual variant is auto-detected at runtime, see SIM68MD::detectVersion)
static const char *cmd_on_pair = "$PAIR002*38\r\n"; // Power on command
static const char *cmd_hot_on_pair = "$PAIR004*3E\r\n";
static const char *cmd_off_pair = "$PAIR003*39\r\n";	  // Command to enter Standby mode
static const char *cmd_rtc_pair = "$PAIR650,0*25\r\n"; // Command to enter Backup mode
static const char *cmd_auto_saving_enable = "$PAIR490,1*2A\r\n$PAIR510,1*23\r\n";
static const char *cmd_reboot_pair = "$PAIR023*3B\r\n"; // Reboot of the whole chip (settings are lost)

static const char *cmd_on_mtk = "$PMTK101*32\r\n"; // Power on command
static const char *cmd_hot_on_mtk = "$PMTK101*32\r\n";
static const char *cmd_off_mtk = "$PMTK161,1*29\r\n";				   // Command to enter Standby mode
static const char *cmd_rtc_mtk = "$PMTK161,0*28\r\n";				   // Command to enter Backup mode
static const char *cmd_on1 = "$PMTK225,0*2B\r\n$PMTK225,8*23\r\n"; // Command to enter AlwaysLocate Standby mode
static const char *cmd_on2 = "$PMTK225,0*2B\r\n$PMTK225,9*22\r\n"; // Command to enter AlwaysLocate Backup mode
static const char *cmd_reboot_mtk = "$PMTK103*30\r\n";				   // Cold restart (no chip reboot command in PMTK)

// Active command set, selected once the protocol is known (Kconfig default until then)
#ifdef CONFIG_SIM68MD_PD_1
static const char *cmd_on = cmd_on_pair;
static const char *cmd_hot_on = cmd_hot_on_pair;
static const char *cmd_off = cmd_off_pair;
static const char *cmd_rtc = cmd_rtc_pair;
static const char *cmd_reboot = cmd_reboot_pair;
#else
static const char *cmd_on = cmd_on_mtk;
static const char *cmd_hot_on = cmd_hot_on_mtk;
static const char *cmd_off = cmd_off_mtk;
static const char *cmd_rtc = cmd_rtc_mtk;
static const char *cmd_reboot = cmd_reboot_mtk;
#endif

// Acknowledgement prefixes used to identify the module's protocol
static const char *ack_pair = "$PAIR001";
static const char *ack_mtk = "$PMTK001";

#define GPS_PD_DETECT_TIMEOUT_MS 250 ///< Timeout waiting for UART activity per step (ms)
#define GPS_PD_DETECT_MAX_MS 1000	 ///< Maximum total probe duration on a single baudrate (ms)
#define GPS_EINT_PULSE_MS 20		 ///< Wakeup pulse width on EINT0 / EINT_IN (>= 10 ms per spec)
#define GPS_RTC_WAKE_DELAY_MS 150	 ///< Boot/settling time after EINT0 pulse (exit from RTC/Backup)
#define GPS_SLEEP_WAKE_DELAY_MS 50	 ///< Wake/settling time after EINT_IN pulse (exit from Sleep)
#define GPS_MTK_WAKE_DELAY_MS 30	 ///< Settling time after UART wake preamble on PMTK modules
#define GPS_DEINIT_SETTLE_MS 15		 ///< Keep UART TX idle HIGH after sleep command before deleting driver
#define GPS_MIN_SLEEP_DWELL_MS 100	 ///< Minimum pause between deinitUart() and next initUart()
#define GPS_REBOOT_WAIT_MS 200		 ///< Settling time after software reboot command on persistent silence
#define NVS_GPS_PD_KEY "gpspd"		 ///< NVS key for the detected power-down protocol version
#define NVS_GPS_BAUD_KEY "gpsbaud"	 ///< NVS key for the working GPS UART baudrate

/// Стандартные скорости UART между 115200 и 9600 включительно.
static constexpr int kStandardBaudrates[] = {115200, 57600, 38400, 19200, 14400, 9600};
static constexpr size_t kStandardBaudCount = sizeof(kStandardBaudrates) / sizeof(kStandardBaudrates[0]);

static bool isStandardBaudrate(int baud)
{
	for (int b : kStandardBaudrates)
	{
		if (b == baud)
			return true;
	}
	return false;
}

bool SIM68MD::firstStart = false;
EGPSPDVersion SIM68MD::mPDVersion = EGPSPDVersion::Unknown;
bool SIM68MD::mPDConfirmed = false;

// Singleton pattern - single instance of the class
SIM68MD *SIM68MD::theSingleInstance = nullptr;

/// Преобразование UTC-даты/времени в Unix-время (time_t) без зависимости от TZ/mktime
/// (алгоритм Хиннанта days_from_civil с проверкой календарных диапазонов).
static bool utcToUnixTime(const std::tm &t, time_t &out)
{
	const int year = t.tm_year + 1900;
	const int month = t.tm_mon + 1;
	const int day = t.tm_mday;
	const int hour = t.tm_hour;
	const int min = t.tm_min;
	const int sec = t.tm_sec;

	if ((year < 1970) || (year > 2099) ||
		(month < 1) || (month > 12) ||
		(day < 1) || (day > 31) ||
		(hour < 0) || (hour > 23) ||
		(min < 0) || (min > 59) ||
		(sec < 0) || (sec > 60))
	{
		return false;
	}

	static const uint8_t days_in_month[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
	int max_day = days_in_month[month - 1];
	if ((month == 2) && (((year % 4 == 0) && (year % 100 != 0)) || (year % 400 == 0)))
	{
		max_day = 29;
	}
	if (day > max_day)
	{
		return false;
	}

	const int64_t y = year - (month <= 2 ? 1 : 0);
	const int64_t era = (y >= 0 ? y : y - 399) / 400;
	const uint64_t yoe = (uint64_t)(y - era * 400);
	const uint64_t doy = (153 * (uint64_t)(month + (month > 2 ? -3 : 9)) + 2) / 5 + (uint64_t)(day - 1);
	const uint64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
	const int64_t days = era * 146097 + (int64_t)doe - 719468;

	out = (time_t)(days * 86400LL + (int64_t)hour * 3600LL + (int64_t)min * 60LL + (int64_t)sec);
	return true;
}

/*!
	\brief Initialize single class instance
	\param cfg Pointer to GPS configuration
	\return Pointer to created instance
*/
SIM68MD *SIM68MD::init(SGPSConfig *cfg)
{
	if (theSingleInstance == nullptr)
	{
		// Create instance and initialize base task class
		SIM68MD *inst = new SIM68MD(cfg);
		if ((inst->mQueueSet == nullptr) || (inst->mReadySem == nullptr) || (inst->mStartSem == nullptr))
		{
			delete inst;
			return nullptr;
		}
		// Подписка на task watchdog: ожидание в цикле ограничено TASK_MAX_BLOCK_TIME
		inst->mWdtSubscribe = true;
		inst->CBaseTask::init(GPSTASK_NAME, GPSTASK_STACKSIZE, cfg->prior, GPSTASK_LENGTH, cfg->cpu);
		if (!inst->CBaseTask::isRun())
		{
			delete inst;
			return nullptr;
		}
		// Ждём, пока run() добавит пустую mTaskQueue в mQueueSet до публикации singleton
		xSemaphoreTake(inst->mReadySem, portMAX_DELAY);
		theSingleInstance = inst;
		xSemaphoreGive(inst->mStartSem);
	}
	return theSingleInstance;
}

/*!
	\brief Free resources and delete instance
*/
void SIM68MD::free()
{
	if (theSingleInstance != nullptr)
	{
		SIM68MD *inst = theSingleInstance;
		if (inst->CBaseTask::isRun())
		{
			STaskMessage msg = {};
			msg.msgID = MSG_END_TASK;
			inst->sendMessageFront(&msg, portMAX_DELAY);
			inst->waitForExit();
		}
		theSingleInstance = nullptr;
		delete inst;
	}
}

/*!
	\brief Class constructor
	\param cfg Pointer to GPS configuration
*/
SIM68MD::SIM68MD(SGPSConfig *cfg) : CBaseTask()
{
	// Copy configuration
	std::memcpy(&mConfig, cfg, sizeof(SGPSConfig));
	mBaudrate = mConfig.baudrate;
	mStoredBaudrate = 0;
	mBaudConfirmed = false;
	mBaudTryIndex = 0;

	uint32_t storedBaud = 0;
	if (CNvsSystem::restore(NVS_GPS_BAUD_KEY, storedBaud) != NVS_NONE)
	{
		if ((storedBaud == (uint32_t)mConfig.baudrate) || isStandardBaudrate((int)storedBaud))
		{
			mBaudrate = (int)storedBaud;
			mStoredBaudrate = (int)storedBaud;
			ESP_LOGI(TAG, "GPS baudrate restored from NVS: %d", mBaudrate);
		}
	}

	// Configure GPIO interrupt pins if specified
	if ((mConfig.pin_eint_in >= 0) && (mConfig.pin_eint0 >= 0))
	{
		gpio_config_t io_conf = {BIT64(mConfig.pin_eint_in) | BIT64(mConfig.pin_eint0), GPIO_MODE_OUTPUT, GPIO_PULLUP_ENABLE, GPIO_PULLDOWN_DISABLE, GPIO_INTR_DISABLE};
		gpio_config(&io_conf);
		gpio_set_level((gpio_num_t)mConfig.pin_eint_in, 1);
		gpio_set_level((gpio_num_t)mConfig.pin_eint0, 0);
	}
	else if (mConfig.onSleep != nullptr)
	{
		mConfig.onSleep(1, 0);
	}

	// Initialize data structures
	std::memset(&mData, 0, sizeof(SGPSData));
	std::memset(&mTime, 0, sizeof(std::tm));
	mQueueSet = xQueueCreateSet(GPSTASK_LENGTH + GPS_EVEN_BUF);
	mReadySem = xSemaphoreCreateBinary();
	mStartSem = xSemaphoreCreateBinary();

#if CONFIG_PM_ENABLE
	// Create power management lock
	esp_pm_lock_create(ESP_PM_APB_FREQ_MAX, 0, "gps", &mPMLock);
#endif
}

/*!
	\brief Class destructor
*/
SIM68MD::~SIM68MD()
{
	// Free queue and GPIO resources
	if (mQueueSet != nullptr)
		vQueueDelete(mQueueSet);
	if (mReadySem != nullptr)
		vSemaphoreDelete(mReadySem);
	if (mStartSem != nullptr)
		vSemaphoreDelete(mStartSem);
#if CONFIG_PM_ENABLE
	esp_pm_lock_delete(mPMLock);
#endif

	if ((mConfig.pin_eint_in >= 0) && (mConfig.pin_eint0 >= 0))
	{
		// Release the reservation made by gpio_config() in the constructor before reconfiguring
		// the pins. Since IDF 6.1 gpio_config() reserves every pin configured as an output and
		// never revokes it, so the call below (and any later user of these pins) would report
		// "conflict found for GPIO[n]".
		esp_gpio_revoke(BIT64(mConfig.pin_eint_in) | BIT64(mConfig.pin_eint0));
		gpio_config_t io_conf = {BIT64(mConfig.pin_eint_in) | BIT64(mConfig.pin_eint0), GPIO_MODE_DISABLE, GPIO_PULLUP_DISABLE, GPIO_PULLDOWN_DISABLE, GPIO_INTR_DISABLE};
		gpio_config(&io_conf);
	}
	else if (mConfig.onSleep != nullptr)
	{
		mConfig.onSleep(1, 0);
	}
}

void SIM68MD::setSleepPins(bool eint_in, bool eint0)
{
	if ((mConfig.pin_eint_in >= 0) && (mConfig.pin_eint0 >= 0))
	{
		gpio_set_level((gpio_num_t)mConfig.pin_eint_in, eint_in ? 1 : 0);
		gpio_set_level((gpio_num_t)mConfig.pin_eint0, eint0 ? 1 : 0);
	}
	else if (mConfig.onSleep != nullptr)
	{
		mConfig.onSleep(eint_in, eint0);
	}
}

void SIM68MD::removeUartQueueFromSet()
{
	if (m_uart_queue == nullptr)
		return;
	uart_disable_rx_intr(mConfig.port);
	uart_disable_pattern_det_intr(mConfig.port);

	STaskMessage pending[GPSTASK_LENGTH];
	size_t pendingCount = 0;
	uart_event_t ev;
	QueueSetMemberHandle_t member;
	while ((member = xQueueSelectFromSet(mQueueSet, 0)) != nullptr)
	{
		if (member == m_uart_queue)
		{
			xQueueReceive(m_uart_queue, &ev, 0);
		}
		else if (member == mTaskQueue)
		{
			if (pendingCount < GPSTASK_LENGTH)
			{
				if (xQueueReceive(mTaskQueue, &pending[pendingCount], 0) == pdTRUE)
					pendingCount++;
			}
			else
			{
				STaskMessage drop;
				xQueueReceive(mTaskQueue, &drop, 0);
			}
		}
	}
	while (xQueueReceive(m_uart_queue, &ev, 0) == pdTRUE)
	{
	}
	xQueueRemoveFromSet(m_uart_queue, mQueueSet);

	// Возвращаем отложенные сообщения задачи в исходном FIFO-порядке
	for (size_t i = pendingCount; i-- > 0;)
	{
		xQueueSendToFront(mTaskQueue, &pending[i], 0);
	}
}

/*!
	\brief Apply mPDVersion to the active command strings
*/
void SIM68MD::selectVersion()
{
	if (mPDVersion == EGPSPDVersion::PD1)
	{
		cmd_on = cmd_on_pair;
		cmd_hot_on = cmd_hot_on_pair;
		cmd_off = cmd_off_pair;
		cmd_rtc = cmd_rtc_pair;
		cmd_reboot = cmd_reboot_pair;
		ESP_LOGI(TAG, "GPS protocol: PAIR (PD1)");
	}
	else
	{
		cmd_on = cmd_on_mtk;
		cmd_hot_on = cmd_hot_on_mtk;
		cmd_off = cmd_off_mtk;
		cmd_rtc = cmd_rtc_mtk;
		cmd_reboot = cmd_reboot_mtk;
		ESP_LOGI(TAG, "GPS protocol: PMTK (PD2)");
	}
}

/*!
	\brief Auto-detect the module's power-down command protocol
	Probes the module with both $PAIR and $PMTK "power on" commands and
	identifies the protocol from whichever acknowledgement comes back.
	Falls back to the Kconfig default if the module stays silent.
*/
bool SIM68MD::probeBaudrate()
{
	uart_flush_input(mConfig.port);
	uart_pattern_queue_reset(mConfig.port, GPS_EVEN_BUF);
	xQueueReset(m_uart_queue);
	uart_write_bytes(mConfig.port, cmd_on_pair, strlen(cmd_on_pair));
	uart_write_bytes(mConfig.port, cmd_on_mtk, strlen(cmd_on_mtk));
	uart_wait_tx_done(mConfig.port, pdMS_TO_TICKS(50));

	bool gotResponse = false;
	uart_event_t event;
	const int64_t startTime = esp_timer_get_time();
	while ((mPDVersion == EGPSPDVersion::Unknown) &&
		   ((esp_timer_get_time() - startTime) < (int64_t)GPS_PD_DETECT_MAX_MS * 1000LL))
	{
		wdtReset();
		if (xQueueReceive(m_uart_queue, &event, pdMS_TO_TICKS(GPS_PD_DETECT_TIMEOUT_MS)) != pdTRUE)
		{
			break; // module stayed silent
		}
		if (event.type != UART_PATTERN_DET)
		{
			continue;
		}
		int pos = uart_pattern_pop_pos(mConfig.port);
		while (pos != -1)
		{
			if (pos < (GPS_NMEA_BUF - 2))
			{
				int read_len = uart_read_bytes(mConfig.port, mBuf, pos + 1, 0);
				if (read_len > 0)
				{
					mBuf[read_len] = '\0';
					ESP_LOGD(TAG, "detect: %s", mBuf);
					if (strncmp(mBuf, ack_pair, strlen(ack_pair)) == 0)
					{
						mPDVersion = EGPSPDVersion::PD1;
						gotResponse = true;
					}
					else if (strncmp(mBuf, ack_mtk, strlen(ack_mtk)) == 0)
					{
						mPDVersion = EGPSPDVersion::PD2;
						gotResponse = true;
					}
					else if (nmea_validate(mBuf, (size_t)read_len, 1) == 0)
					{
						gotResponse = true;
					}
				}
			}
			else
			{
				uart_flush_input(mConfig.port);
			}
			pos = uart_pattern_pop_pos(mConfig.port);
		}
	}
	return gotResponse;
}

/*!
	\brief Auto-detect the module's power-down command protocol
	Probes the module with both $PAIR and $PMTK "power on" commands and
	identifies the protocol from whichever acknowledgement comes back.
	If probing at 115200 gets no response, falls back to 9600.
	Falls back to the Kconfig default if the module stays silent.
*/
void SIM68MD::detectVersion()
{
	mPDVersion = EGPSPDVersion::Unknown;
	uint8_t stored;
	if (CNvsSystem::restore(NVS_GPS_PD_KEY, stored) != NVS_NONE)
	{
		if ((stored == (uint8_t)EGPSPDVersion::PD1) || (stored == (uint8_t)EGPSPDVersion::PD2))
		{
			mPDVersion = (EGPSPDVersion)stored;
			mPDConfirmed = true;
			ESP_LOGI(TAG, "GPS protocol restored from NVS");
			selectVersion();
			return;
		}
	}

	bool responded = probeBaudrate();
	if (!responded)
	{
		const int origBaud = mBaudrate;
		int candidates[kStandardBaudCount + 1];
		const size_t count = getFallbackBaudrates(candidates, kStandardBaudCount + 1, origBaud);
		for (size_t i = 0; i < count; i++)
		{
			const int candidate = candidates[i];
			wdtReset();
			ESP_LOGW(TAG, "GPS detect got no answer at %d, trying %d", mBaudrate, candidate);
			if (uart_set_baudrate(mConfig.port, candidate) == ESP_OK)
			{
				if (probeBaudrate())
				{
					mBaudrate = candidate;
					responded = true;
					ESP_LOGI(TAG, "GPS detected at %d", mBaudrate);
					break;
				}
			}
		}
		if (!responded)
		{
			uart_set_baudrate(mConfig.port, origBaud);
		}
	}
	if (responded)
	{
		confirmBaudrate();
	}

	if (mPDVersion == EGPSPDVersion::Unknown)
	{
#ifdef CONFIG_SIM68MD_PD_1
		mPDVersion = EGPSPDVersion::PD1;
#else
		mPDVersion = EGPSPDVersion::PD2;
#endif
		mPDConfirmed = false;
		ESP_LOGW(TAG, "GPS protocol autodetect got no answer, using Kconfig default");
	}
	else
	{
		mPDConfirmed = true;
		CNvsSystem::save(NVS_GPS_PD_KEY, (uint8_t)mPDVersion);
	}
	selectVersion();
}

/*!
	\brief Mark active baudrate as confirmed and save it to NVS if changed
*/
void SIM68MD::confirmBaudrate()
{
	mBaudConfirmed = true;
	mBaudTryIndex = 0;
	if ((mBaudrate > 0) && (mStoredBaudrate != mBaudrate))
	{
		if (CNvsSystem::save(NVS_GPS_BAUD_KEY, (uint32_t)mBaudrate) != NVS_NONE)
		{
			mStoredBaudrate = mBaudrate;
			ESP_LOGI(TAG, "GPS baudrate saved to NVS: %d", mBaudrate);
		}
	}
}

size_t SIM68MD::getFallbackBaudrates(int *out, size_t maxCount, int initialBaud) const
{
	size_t count = 0;
	auto addUnique = [&](int baud)
	{
		if ((baud <= 0) || (baud == initialBaud) || (count >= maxCount))
			return;
		for (size_t i = 0; i < count; i++)
		{
			if (out[i] == baud)
				return;
		}
		out[count++] = baud;
	};

	// Если стартовали со скорости из NVS — сначала пробуем скорость по умолчанию из конфига,
	// затем все стандартные скорости между 115200 и 9600.
	addUnique(mConfig.baudrate);
	for (int b : kStandardBaudrates)
	{
		addUnique(b);
	}
	return count;
}

int SIM68MD::nextFallbackBaudrate()
{
	const int initialBaud = (mStoredBaudrate != 0) ? mStoredBaudrate : mConfig.baudrate;
	int candidates[kStandardBaudCount + 1];
	const size_t count = getFallbackBaudrates(candidates, kStandardBaudCount + 1, initialBaud);
	if (mBaudTryIndex >= count)
		return 0;
	return candidates[mBaudTryIndex++];
}

/*!
	\brief Safely switch UART baudrate while running
*/
void SIM68MD::switchBaudrate(int baudrate)
{
	if ((mRun != EGPSMode::Run) || (m_uart_queue == nullptr))
		return;

	removeUartQueueFromSet();

	if (uart_set_baudrate(mConfig.port, baudrate) == ESP_OK)
	{
		mBaudrate = baudrate;
		ESP_LOGW(TAG, "GPS UART baudrate switched to %d", mBaudrate);
	}
	uart_flush_input(mConfig.port);
	xQueueReset(m_uart_queue);

	if (mConfig.pin_tx != -1)
	{
		uart_write_bytes(mConfig.port, cmd_on, strlen(cmd_on));
		if ((mSearchTime == 0) && (mPDVersion == EGPSPDVersion::PD2))
		{
			const char *al_cmd = (mConfig.pin_eint0 >= 0) ? cmd_on2 : cmd_on1;
			uart_write_bytes(mConfig.port, al_cmd, strlen(al_cmd));
		}
		esp_err_t tx_err = uart_wait_tx_done(mConfig.port, pdMS_TO_TICKS(50));
		if (tx_err != ESP_OK)
		{
			ESP_LOGW(TAG, "switchBaudrate uart_wait_tx_done failed: %s", esp_err_to_name(tx_err));
		}
	}

	uart_flush_input(mConfig.port);
	xQueueReset(m_uart_queue);
	xQueueAddToSet(m_uart_queue, mQueueSet);
	ESP_ERROR_CHECK(uart_enable_pattern_det_baud_intr(mConfig.port, '\n', 1, 5, 0, 0));
	ESP_ERROR_CHECK(uart_pattern_queue_reset(mConfig.port, GPS_EVEN_BUF));
	uart_enable_rx_intr(mConfig.port);
}

/*!
	\brief Initialize UART interface
*/
void SIM68MD::initUart()
{
	if (mRun != EGPSMode::Run)
	{
		// Если модуль только что получил команду сна, даём ему завершить переход
		// в сон до подачи импульса пробуждения (иначе импульс пройдёт «впустую» во время засыпания).
		if (mLastDeinitTime != 0)
		{
			const int64_t elapsedMs = (esp_timer_get_time() - mLastDeinitTime) / 1000LL;
			if ((elapsedMs >= 0) && (elapsedMs < GPS_MIN_SLEEP_DWELL_MS))
			{
				wdtReset();
				vTaskDelay(pdMS_TO_TICKS((uint32_t)(GPS_MIN_SLEEP_DWELL_MS - elapsedMs)));
			}
		}

		// Configure UART parameters
		uart_config_t uart_config = {};
		uart_config.baud_rate = mBaudrate;
		uart_config.data_bits = UART_DATA_8_BITS;
		uart_config.parity = UART_PARITY_DISABLE;
		uart_config.stop_bits = UART_STOP_BITS_1;
		uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
		uart_config.rx_flow_ctrl_thresh = 0;
		uart_config.source_clk = UART_SCLK_DEFAULT;
		int intr_alloc_flags = 0;

#if CONFIG_UART_ISR_IN_IRAM
		intr_alloc_flags = ESP_INTR_FLAG_IRAM;
#endif

#if CONFIG_PM_ENABLE
		esp_pm_lock_acquire(mPMLock);
#endif
		// Install UART driver
		ESP_ERROR_CHECK(uart_driver_install(mConfig.port, GPS_RX_BUF, GPS_TX_BUF, GPS_EVEN_BUF, &m_uart_queue, intr_alloc_flags));
		ESP_ERROR_CHECK(uart_param_config(mConfig.port, &uart_config));
		ESP_ERROR_CHECK(uart_set_pin(mConfig.port, mConfig.pin_tx, mConfig.pin_rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

		// Configure end-of-line detection
		ESP_ERROR_CHECK(uart_enable_pattern_det_baud_intr(mConfig.port, '\n', 1, 5, 0, 0));
		ESP_ERROR_CHECK(uart_pattern_queue_reset(mConfig.port, GPS_EVEN_BUF));
		ESP_ERROR_CHECK(uart_flush(mConfig.port));

		// Пробуждение модуля по выводам EINT0 (выход из RTC) и EINT_IN (выход из sleep).
		// Состояние Unknown - первый initUart() после сброса CPU: модуль не обесточивался
		// и может быть в любом режиме, поэтому выполняются обе последовательности.
		const EGPSMode prevMode = mRun.load(std::memory_order_acquire);
		const bool hasSleepPins = ((mConfig.pin_eint_in >= 0) && (mConfig.pin_eint0 >= 0)) || (mConfig.onSleep != nullptr);
		if (hasSleepPins)
		{
			if (prevMode == EGPSMode::Unknown)
			{
				// Гарантируем исходный неактивный уровень для чистого фронта EINT0
				setSleepPins(true, false);
				vTaskDelay(pdMS_TO_TICKS(5));
			}
			if ((prevMode == EGPSMode::RTC) || (prevMode == EGPSMode::Unknown))
			{
				// Выход из RTC: EINT0 вверх не менее 10 мс + время загрузки МК модуля
				setSleepPins(true, true);
				vTaskDelay(pdMS_TO_TICKS(GPS_EINT_PULSE_MS));
				setSleepPins(true, false);
				vTaskDelay(pdMS_TO_TICKS(GPS_RTC_WAKE_DELAY_MS));
				wdtReset();
			}
			if ((prevMode == EGPSMode::Sleep) || (prevMode == EGPSMode::Unknown))
			{
				// Выход из sleep: EINT_IN вниз не менее 10 мс + стабилизация UART перед командой старта
				setSleepPins(false, false);
				vTaskDelay(pdMS_TO_TICKS(GPS_EINT_PULSE_MS));
				setSleepPins(true, false);
				vTaskDelay(pdMS_TO_TICKS(GPS_SLEEP_WAKE_DELAY_MS));
				wdtReset();
			}
		}

		// Команда старта. Отправляется всегда: модуль выходит из sleep только по ней
		// (импульса на EINT_IN мало), а после сброса CPU он остаётся в том режиме,
		// в котором был до сброса.
		if (mConfig.pin_tx != -1)
		{
			if (!mPDConfirmed || (mPDVersion == EGPSPDVersion::Unknown))
			{
				// Определение протокола само отправляет команду старта обоих вариантов
				detectVersion();
			}
			if (mFailCount >= 2)
			{
				// Повторная тишина после полного пробуждения — принудительный программный сброс чипа
				mRestarted = true;
				mRestarts++;
				uart_write_bytes(mConfig.port, cmd_reboot, strlen(cmd_reboot));
				uart_wait_tx_done(mConfig.port, pdMS_TO_TICKS(50));
				ESP_LOGW(TAG, "GPS still silent (%u), send %s", (unsigned)mFailCount, cmd_reboot);
				vTaskDelay(pdMS_TO_TICKS(GPS_REBOOT_WAIT_MS));
				wdtReset();
			}
			if (mPDVersion == EGPSPDVersion::PD2)
			{
				// В режиме Standby ($PMTK161,0/1) первые байты по UART будят тактирование и теряются
				static const char *kWakePreamble = "\r\n";
				uart_write_bytes(mConfig.port, kWakePreamble, 2);
				uart_wait_tx_done(mConfig.port, pdMS_TO_TICKS(20));
				vTaskDelay(pdMS_TO_TICKS(GPS_MTK_WAKE_DELAY_MS));
			}
			uart_write_bytes(mConfig.port, cmd_on, strlen(cmd_on));
			ESP_LOGD(TAG, "send %s", cmd_on);
			esp_err_t tx_err = uart_wait_tx_done(mConfig.port, pdMS_TO_TICKS(50));
			if (tx_err != ESP_OK)
			{
				ESP_LOGW(TAG, "initUart cmd_on uart_wait_tx_done failed: %s", esp_err_to_name(tx_err));
			}
		}
		mRun = EGPSMode::Run;
		mNoFixStart = esp_timer_get_time();
		if (firstStart)
		{
			if (mConfig.pin_tx != -1)
			{
				uart_write_bytes(mConfig.port, cmd_hot_on, strlen(cmd_hot_on));
				ESP_LOGW(TAG, "send %s", cmd_hot_on);
			}
			firstStart = false;
		}
		// Опустошаем очередь UART до добавления в QueueSet (после detectVersion() и старта)
		uart_disable_rx_intr(mConfig.port);
		uart_disable_pattern_det_intr(mConfig.port);
		uart_flush_input(mConfig.port);
		xQueueReset(m_uart_queue);
		xQueueAddToSet(m_uart_queue, mQueueSet);
		ESP_ERROR_CHECK(uart_enable_pattern_det_baud_intr(mConfig.port, '\n', 1, 5, 0, 0));
		ESP_ERROR_CHECK(uart_pattern_queue_reset(mConfig.port, GPS_EVEN_BUF));
		uart_enable_rx_intr(mConfig.port);
		// Reset data and flags
		// mEventSend = false;
		ESP_LOGI(TAG, "Run");
	}
}

/*!
	\brief Перезапуск модуля при долгом отсутствии фиксации
	Модуль может выйти из провала питания в состояние, в котором NMEA идёт, а спутники
	не ловятся (SIM68D Hardware Design, 3.1.4: перед повторным включением VCC должно быть
	ниже 100 мВ не меньше 1 с). Пока модуль молчит, перезапуском занимается цикл
	MSG_GPS_FAILED - RTC - EINT0, здесь отсчёт не идёт.
*/
void SIM68MD::checkNoFix()
{
#if CONFIG_SIM68MD_NOFIX_RESTART > 0
	int64_t now = esp_timer_get_time();
	if ((mData.valid != 0) || mSilent)
	{
		mNoFixStart = now;
	}
	else if ((now - mNoFixStart) > (int64_t)CONFIG_SIM68MD_NOFIX_RESTART * 60 * 1000000)
	{
		mNoFixStart = now;
		mRestarts++;
		mRestarted = true;
		mBaudConfirmed = false;
		mBaudTryIndex = 0;
		if (mConfig.pin_tx != -1)
		{
			uart_write_bytes(mConfig.port, cmd_reboot, strlen(cmd_reboot));
			uart_wait_tx_done(mConfig.port, pdMS_TO_TICKS(50));
		}
		ESP_LOGW(TAG, "no fix %d min, send %s", CONFIG_SIM68MD_NOFIX_RESTART, cmd_reboot);
	}
#endif
}

/*!
	\brief Deinitialize UART
	\param rtc Flag for RTC mode transition
*/
void SIM68MD::deinitUart(bool rtc)
{
	if (mRun == EGPSMode::Run)
	{
		// Wait for transmission completion
		esp_err_t tx_err = uart_wait_tx_done(mConfig.port, pdMS_TO_TICKS(250));
		if (tx_err != ESP_OK)
		{
			ESP_LOGW(TAG, "deinitUart pre uart_wait_tx_done failed: %s", esp_err_to_name(tx_err));
		}
		if (rtc)
		{
			// Send RTC command
			if (mConfig.pin_tx != -1)
			{
				uart_write_bytes(mConfig.port, cmd_rtc, strlen(cmd_rtc));
				ESP_LOGD(TAG, "send %s", cmd_rtc);
			}
			mRun = EGPSMode::RTC;
			if (((mConfig.pin_eint_in >= 0) && (mConfig.pin_eint0 >= 0)) || (mConfig.onSleep != nullptr))
				ESP_LOGI(TAG, "RTC");
			else
				ESP_LOGW(TAG, "RTC without exit");
		}
		else
		{
			if (mConfig.pin_tx != -1)
			{
				// Send power off command
				uart_write_bytes(mConfig.port, cmd_off, strlen(cmd_off));
				ESP_LOGD(TAG, "send %s", cmd_off);
			}
			mRun = EGPSMode::Sleep;
			ESP_LOGI(TAG, "Sleep");
		}
		// Complete UART operation
		if (mConfig.pin_tx != -1)
		{
			tx_err = uart_wait_tx_done(mConfig.port, pdMS_TO_TICKS(150));
			if (tx_err != ESP_OK)
			{
				ESP_LOGW(TAG, "deinitUart post uart_wait_tx_done failed: %s", esp_err_to_name(tx_err));
			}
			// Удерживаем TX в высоком состоянии, пока модуль принимает команду сна
			vTaskDelay(pdMS_TO_TICKS(GPS_DEINIT_SETTLE_MS));
		}
		removeUartQueueFromSet();
		ESP_ERROR_CHECK(uart_driver_delete(mConfig.port));
		m_uart_queue = nullptr;
		if (mConfig.pin_tx != -1)
		{
			esp_gpio_revoke(BIT64(mConfig.pin_tx) | BIT64(mConfig.pin_rx));
		}
		else
		{
			esp_gpio_revoke(BIT64(mConfig.pin_rx));
		}
		mLastDeinitTime = esp_timer_get_time();
		vTaskDelay(pdMS_TO_TICKS(1));
#if CONFIG_PM_ENABLE
		esp_pm_lock_release(mPMLock);
#endif
	}
}

/*!
	\brief Main task processing loop
*/
void SIM68MD::run()
{
#ifndef CONFIG_FREERTOS_CHECK_STACKOVERFLOW_NONE
	UBaseType_t m1 = uxTaskGetStackHighWaterMark2(nullptr);
#endif
	STaskMessage msg;
	QueueSetMemberHandle_t xActivatedMember;
	int64_t count_time = 0;

	xQueueAddToSet(mTaskQueue, mQueueSet);
	xSemaphoreGive(mReadySem);
	xSemaphoreTake(mStartSem, portMAX_DELAY);

	vTaskDelay(pdMS_TO_TICKS(125));

	for (;;)
	{
		// Handle search timeouts
		if (mWaitTime != 0)
		{
			int64_t now = esp_timer_get_time();
			if ((now - mStart_time) > (int64_t)mWaitTime * 1000000LL)
			{
				mWaitTime = 0;
				if (mRun == EGPSMode::Run)
				{
					// Enter RTC mode when time expires
					if (((mConfig.pin_eint_in >= 0) && (mConfig.pin_eint0 >= 0)) || (mConfig.onSleep != nullptr))
						if (mData.valid > 0)
							deinitUart(false);
						else
							deinitUart(true);
					else
						deinitUart(false);
					// Страховочный таймер пробуждения: если сообщение onDataRx не дойдёт до владельца,
					// драйвер не останется в сне навсегда (штатный MSG_GPS_OFF/ON сразу его перезапишет).
					if (mSearchTime > 0)
					{
						mStart_time = esp_timer_get_time();
						mWaitTime = mSearchTime;
					}
					if (mConfig.onDataRx != nullptr)
						mConfig.onDataRx(&mData, mRun.load(std::memory_order_acquire));
				}
				else
				{
					if (mFailed)
					{
						// Данных не было - режим модуля неизвестен, будим полностью
						mFailed = false;
						mBaudConfirmed = false;
						mBaudTryIndex = 0;
						mBaudrate = (mStoredBaudrate != 0) ? mStoredBaudrate : mConfig.baudrate;
						mRun = EGPSMode::Unknown;
					}
					// Reactivate search
					initUart();
					if (mSearchTime > 0)
					{
						mStart_time = esp_timer_get_time();
						mWaitTime = mSearchTime;
					}
				}
			}
		}
		// Process events from queues
		// Сброс task watchdog: цикл использует xQueueSelectFromSet, а не getMessage
		wdtReset();
		if ((xActivatedMember = xQueueSelectFromSet(mQueueSet, TASK_MAX_BLOCK_TIME)) != nullptr)
		{
			// Process UART events
			if ((mRun == EGPSMode::Run) && (m_uart_queue != nullptr) && (xActivatedMember == m_uart_queue))
			{
				uart_event_t event;
				int pos, read_len;
				if (xQueueReceive(m_uart_queue, &event, 0) == pdTRUE)
				{
					switch (event.type)
					{
					case UART_DATA:
						break;
					case UART_FIFO_OVF:
						ESP_LOGW(TAG, "HW FIFO Overflow");
						uart_flush(mConfig.port);
						break;
					case UART_BUFFER_FULL:
						ESP_LOGW(TAG, "Ring Buffer Full");
						uart_flush(mConfig.port);
						break;
					case UART_BREAK:
						ESP_LOGD(TAG, "Rx Break");
						break;
					case UART_PARITY_ERR:
						ESP_LOGE(TAG, "Parity Error");
						break;
					case UART_FRAME_ERR:
						ESP_LOGE(TAG, "Frame Error");
						break;
					case UART_PATTERN_DET:
						// Process end-of-line pattern
						pos = uart_pattern_pop_pos(mConfig.port);
						while (pos != -1)
						{
							if (pos < (GPS_NMEA_BUF - 2))
							{
								read_len = uart_read_bytes(mConfig.port, mBuf, pos + 1, 0);
								if (read_len > 0)
								{
									mBuf[read_len] = '\0';
									if (mBuf[1] != 'P')
									{
										ESP_LOGD(TAG, "%s", mBuf);
										// Decode NMEA message
										if (gps_decode(mBuf, read_len))
										{
											mCount++;
											mFailCount = 0;
											if (!mBaudConfirmed)
												confirmBaudrate();
											if (mSilent)
											{
												// Модуль снова отвечает - сообщить с ближайшим RMC
												mSilent = false;
												mEventSend = true;
											}
										}
									}
									else
									{
										ESP_LOGD(TAG, "%s", mBuf);
									}
								}
								else
								{
									uart_flush_input(mConfig.port);
									ESP_LOGE(TAG, "uart_read_bytes error");
								}
							}
							else
							{
								uart_flush_input(mConfig.port);
								ESP_LOGW(TAG, "Pattern Queue Size too small %d", pos);
								break;
							}
							pos = uart_pattern_pop_pos(mConfig.port);
						}
						break;
					default:
						ESP_LOGW(TAG, "unknown uart event type: %d", event.type);
						break;
					}
				}
			}
			// Process task messages
			else if (xActivatedMember == mTaskQueue)
			{
				if (getMessage(&msg))
				{
					switch (msg.msgID)
					{
					case MSG_GPS_ON:
						// Activate GPS with specified search time
						if ((mRun != EGPSMode::Run) && mFailed)
						{
							mFailed = false;
							mBaudConfirmed = false;
							mBaudTryIndex = 0;
							mBaudrate = (mStoredBaudrate != 0) ? mStoredBaudrate : mConfig.baudrate;
							mRun = EGPSMode::Unknown;
						}
						initUart();
						mSearchTime = msg.paramID;
						if (mSearchTime > 0)
						{
							mStart_time = esp_timer_get_time();
							mWaitTime = 2 * mSearchTime;
						}
						else
						{
							mWaitTime = 0;
							if ((mPDVersion == EGPSPDVersion::PD2) && (mConfig.pin_tx != -1))
							{
								if (mConfig.pin_eint0 >= 0)
								{
									uart_write_bytes(mConfig.port, cmd_on2, strlen(cmd_on2));
									ESP_LOGD(TAG, "send %s", cmd_on2);
								}
								else
								{
									uart_write_bytes(mConfig.port, cmd_on1, strlen(cmd_on1));
									ESP_LOGD(TAG, "send %s", cmd_on1);
								}
								esp_err_t tx_err = uart_wait_tx_done(mConfig.port, pdMS_TO_TICKS(10));
								if (tx_err != ESP_OK)
								{
									ESP_LOGW(TAG, "cmd_on1/2 uart_wait_tx_done failed: %s", esp_err_to_name(tx_err));
								}
							}
						}
						break;
					case MSG_GPS_OFF:
						// Deactivate GPS
						deinitUart(msg.shortParam != 0);
						if (msg.paramID > 0)
						{
							mStart_time = esp_timer_get_time();
							mWaitTime = msg.paramID;
						}
						else
						{
							mWaitTime = 0;
						}
						break;
					case MSG_END_TASK:
						goto endTask;
					default:
						ESP_LOGW(TAG, "unknown message %d", msg.msgID);
						break;
					}
				}
			}
		}
#ifndef CONFIG_FREERTOS_CHECK_STACKOVERFLOW_NONE
		// Stack overflow control
		UBaseType_t m2 = uxTaskGetStackHighWaterMark2(nullptr);
		if (m2 != m1)
		{
			m1 = m2;
			TDEC("free gps stack", m2);
		}
#endif
		// Check GPS activity
		if (mRun == EGPSMode::Run)
		{
			int64_t now = esp_timer_get_time();
			if (count_time == 0)
			{
				count_time = now;
				mCount = 0;
			}
			else
			{
				if ((now - count_time) > (int64_t)CONFIG_SIM68MD_NMEA_TIMEOUT * 1000000LL)
				{
					count_time = now;
					if (mCount == 0)
					{
						const int altBaud = !mBaudConfirmed ? nextFallbackBaudrate() : 0;
						if (altBaud != 0)
						{
							// Модуль не ответил на текущей скорости — пробуем следующую стандартную (115200..9600)
							ESP_LOGW(TAG, "No NMEA at %d, trying %d", mBaudrate, altBaud);
							switchBaudrate(altBaud);
						}
						else
						{
							// Следующая инициализация должна разбудить модуль полностью
							mFailed = true;
							if (mFailCount < 255)
								mFailCount++;
							mBaudConfirmed = false;
							mBaudTryIndex = 0;
							mBaudrate = (mStoredBaudrate != 0) ? mStoredBaudrate : mConfig.baudrate;
							// Координаты без данных не подтверждаются: фиксация считается потерянной
							mSilent = true;
							mData.valid = 0;
							// Call handler when no data
							if (mConfig.onFailed != nullptr)
								mConfig.onFailed(this);
						}
					}
					else if (mCount > 0)
					{
						mCount = 0;
						mFailed = false;
					}
				}
			}
			checkNoFix();
		}
		else
		{
			count_time = 0;
		}
	}
endTask:
	// Complete operation
	deinitUart(true);
	while (getMessage(&msg))
	{
	}
	xQueueRemoveFromSet(mTaskQueue, mQueueSet);
}

/*!
	\brief Decode NMEA messages
	\param start Pointer to data buffer
	\param length Data length
	\return true - message processed successfully
*/
bool SIM68MD::gps_decode(char *start, size_t length)
{
	// std::string str(start,length);
	nmea_s *data = nmea_parse(start, length, 1);
	if (data == NULL)
	{
		return false;
	}
	else
	{
		if (data->errors != 0)
		{
			ESP_LOGW(TAG, "The sentence struct contains parse errors!");
			nmea_free(data);
			return false;
		}
		else
		{
			// Process different NMEA message types
			if (NMEA_GPGGA == data->type)
			{
				// Process location data
				nmea_gpgga_s *gpgga = (nmea_gpgga_s *)data;
				if (gpgga->position_fix == 0)
				{
					if (mDelayNonValid != 0)
					{
						mDelayNonValid--;
						nmea_free(data);
						return true;
					}
				}
				else
				{
					mDelayNonValid = GPS_INAVALID_DELAY;
				}
				std::memcpy(&mTime, &gpgga->time, sizeof(tm));
				if (mData.valid != gpgga->position_fix)
				{
					mData.valid = gpgga->position_fix;
					mEventSend = true;
					mFixChanged = true;
				}
				// Update satellite and altitude information
				if (mData.satellites != gpgga->n_satellites)
				{
					mData.satellites = gpgga->n_satellites;
				}
				if (mData.altitude != (float)gpgga->altitude)
				{
					mData.altitude = (float)gpgga->altitude;
				}
				// Update coordinates
				if (mData.longitude.degrees != gpgga->longitude.degrees)
				{
					mData.longitude.degrees = gpgga->longitude.degrees;
					mEventSend = true;
				}
				if (mData.longitude.minutes != (float)gpgga->longitude.minutes)
				{
					mData.longitude.minutes = (float)gpgga->longitude.minutes;
					mEventSend = true;
				}
				if (mData.longitude.cardinal != gpgga->longitude.cardinal)
				{
					mData.longitude.cardinal = gpgga->longitude.cardinal;
					mEventSend = true;
				}
				if (mData.latitude.degrees != gpgga->latitude.degrees)
				{
					mData.latitude.degrees = gpgga->latitude.degrees;
					mEventSend = true;
				}
				if (mData.latitude.minutes != (float)gpgga->latitude.minutes)
				{
					mData.latitude.minutes = (float)gpgga->latitude.minutes;
					mEventSend = true;
				}
				if (mData.latitude.cardinal != gpgga->latitude.cardinal)
				{
					mData.latitude.cardinal = gpgga->latitude.cardinal;
					mEventSend = true;
				}
			}
			else if (NMEA_GPGSA == data->type)
			{
				// Process accuracy data
				nmea_gpgsa_s *gpgsa = (nmea_gpgsa_s *)data;
				mData.hdop = gpgsa->hdop;
			}
			else if (NMEA_GPRMC == data->type)
			{
				// Process time data
				nmea_gprmc_s *pos = (nmea_gprmc_s *)data;
				if (pos->valid)
				{
					mTime = pos->date_time;
					time_t utc = 0;
					if (utcToUnixTime(mTime, utc))
					{
						mData.time = utc;
					}
					// Update speed and course (ground speed in knots -> km/h)
					mData.speed = (float)(pos->gndspd_knots * 1.852);
					mData.course = (float)pos->track_deg;
				}
				if (mEventSend)
				{
					if (mFixChanged)
					{
						if ((mData.valid == 0) || pos->valid)
							mFixChanged = false;
#if (CONFIG_SIM68MD_SYNC_TIME == 1)
						// Synchronize system time
						if ((mData.valid != 0) && pos->valid && (mData.time != 0))
						{
							// После перезапуска командой настройки модуля сброшены - автосохранение
							// включается заново, даже если часы уже верные
							if (CDateTimeSystem::setDateTime(mData.time) || mRestarted)
							{
								mRestarted = false;
								mStart_time = esp_timer_get_time();
								mWaitTime = mSearchTime;
								if ((mPDVersion != EGPSPDVersion::PD2) && (mConfig.pin_tx != -1))
								{
									uart_write_bytes(mConfig.port, cmd_auto_saving_enable, strlen(cmd_auto_saving_enable));
									esp_err_t tx_err = uart_wait_tx_done(mConfig.port, pdMS_TO_TICKS(10));
									if (tx_err != ESP_OK)
									{
										ESP_LOGW(TAG, "cmd_auto_saving_enable uart_wait_tx_done failed: %s", esp_err_to_name(tx_err));
									}
									ESP_LOGI(TAG, "send %s", cmd_auto_saving_enable);
								}
							}
						}
#endif
					}
					// Call user data handler
					if (mEventSend)
					{
						mEventSend = false;
						if (mConfig.onDataRx != nullptr)
							mConfig.onDataRx(&mData, mRun.load(std::memory_order_acquire));
					}
				}
			}
		}
		nmea_free(data);
		return true;
	}
}
