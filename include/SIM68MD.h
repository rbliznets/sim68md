/*!
	\file SIM68MD.h
	\brief Driver for controlling SIM68MD GPS module via UART interface.
	\authors Bliznets R.A. (r.bliznets@gmail.com)
	\version 1.5.1.0
	\date November 16, 2023
	\warning Requires ESP-IDF with FreeRTOS support and hardware UART
*/

#pragma once

#include "sdkconfig.h"
#include "CBaseTask.h"
#include "freertos/semphr.h"

#include "esp_pm.h"
#include "driver/uart.h"
#include <atomic>
#include <ctime>

#include "nmea_parser.h"

// UART configuration parameters
#define GPS_TX_BUF (128 + 16)		   ///< UART transmit buffer size (bytes)
#define GPS_NMEA_BUF 256			   ///< Maximum NMEA string length (bytes)
#define GPS_RX_BUF 1024				   ///< UART receive buffer size (bytes, covers full 1 Hz NMEA burst)
#define GPS_EVEN_BUF 20				   ///< UART event queue depth
#define GPS_INAVALID_DELAY 3		   ///< Wait in sec for valid data from GPS	   

// GPS task control commands
#define MSG_GPS_ON 10  ///< Activate GPS with search parameters
#define MSG_GPS_OFF 11 ///< Deactivate GPS with mode selection

// GPS processing task parameters
#define GPSTASK_NAME "gps"				   ///< Task identifier for debugging
#define GPSTASK_STACKSIZE (3 * 1024) 		///< Task stack size (bytes)
#define GPSTASK_LENGTH 10				   ///< Message queue capacity

/**
 * @brief GPS module operating modes
 */
enum class EGPSMode
{
	Unknown = 0, ///< Uninitialized state
	Run = 1,	 ///< Active mode with data transmission
	Sleep = 2,	 ///< Power saving mode 
	RTC = 3		 ///< Deep sleep with only real-time clock powered
};

/**
 * @brief GPS module power-down command protocol variant (auto-detected)
 */
enum class EGPSPDVersion
{
	Unknown = 0, ///< Not yet detected
	PD1 = 1,	 ///< $PAIR command set
	PD2 = 2		 ///< $PMTK command set
};

/**
 * @brief Geographic coordinates in NMEA format
 */
struct SPosition
{
	int16_t degrees; ///< Integer part of coordinate in degrees
	float minutes;	 ///< Fractional part in minutes (0.0′ - 59.9999′)
	char cardinal;	 ///< Direction: 'N', 'S', 'E' or 'W'
};

/**
 * @brief Data received from GPS module
 */
struct SGPSData
{
	uint8_t valid;		 ///< Positioning status (0-invalid)
	uint8_t satellites;	 ///< Number of captured satellites (0-12)
	time_t time;		 ///< Time in UNIX format (UTC)
	SPosition longitude; ///< Longitude (from -180° to +180°)
	SPosition latitude;	 ///< Latitude (from -90° to +90°)
	float altitude;		 ///< Altitude above sea level (meters)
	float speed;		 ///< Ground speed (km/h)
	float course;		 ///< Ground course/track (degrees, 0-360, true north)
	float hdop;			 ///< Horizontal positioning error
};

/**
 * @brief Callback function for processing new GPS data
 * @param[out] gps  Pointer to structure with updated data
 * @param[in]  mode Current module operating mode (from EGPSMode)
 */
typedef void onGPS(SGPSData *gps, EGPSMode mode);

class SIM68MD;

/**
 * @brief Callback function when GPS data is missing
 * @param[in] device Pointer to SIM68MD driver instance
 */
typedef void onGPSFailed(SIM68MD *device);

/**
 * @brief Callback function when GPS return from sleep/rts mode
 * @param[in] eint_in eint_in pin
 * @param[in] eint0 eint0 pin
 */
typedef void onGPSSleep(bool eint_in, bool eint0);

/**
 * @brief GPS module driver configuration
 */
struct SGPSConfig
{
	onGPS *onDataRx = nullptr;		 ///< New data handler (called in task context)
	onGPSFailed *onFailed = nullptr; ///< Communication error handler
	onGPSSleep *onSleep = nullptr;   ///< External sleep pins control (expander for example)

	uint8_t cpu = 1;   ///< CPU core number (0 or 1)
	uint8_t prior = 2; ///< Task priority (0-25, where 25 is highest)

	uart_port_t port = UART_NUM_1; ///< Used UART port
	int baudrate = 115200;		   ///< Communication speed (bits/sec)

	int8_t pin_tx = 17;		 ///< GPIO for TX (UART)
	int8_t pin_rx = 18;		 ///< GPIO for RX (UART)
	int8_t pin_eint_in = 39; ///< GPIO for power control (active LOW)
	int8_t pin_eint0 = 42;	 ///< GPIO for wake interrupt
};

/**
 * @brief Class for working with SIM68MD (Singleton pattern implementation)
 */
class SIM68MD : public CBaseTask
{
protected:
	/** @brief Single class instance (Singleton pattern) */
	static SIM68MD *theSingleInstance;

	/** @brief Flag to track if this is the first start of the module */
	static bool firstStart;
	/** @brief Power-down command protocol version, auto-detected on first initUart() */
	static EGPSPDVersion mPDVersion;
	/** @brief True once mPDVersion was confirmed by NVS or module ACK ($PAIR001/$PMTK001) */
	static bool mPDConfirmed;
	/** @brief Counter for invalid data delay */
	uint16_t mDelayNonValid = GPS_INAVALID_DELAY;

#if CONFIG_PM_ENABLE
	/** @brief CPU frequency reduction lock for UART operations */
	esp_pm_lock_handle_t mPMLock;
#endif

	/** @brief Configuration parameters for the GPS module */
	SGPSConfig mConfig;
	/** @brief Active UART baudrate (restored from NVS or probed across 115200..9600) */
	int mBaudrate = 115200;
	/** @brief Last UART baudrate persisted in NVS (0 if not stored yet) */
	int mStoredBaudrate = 0;
	/** @brief True once the module has answered on mBaudrate (ACK or valid NMEA) */
	bool mBaudConfirmed = false;
	/** @brief Index of next candidate baudrate to try in the current init attempt */
	uint8_t mBaudTryIndex = 0;
	/** @brief Current GPS data received from the module */
	SGPSData mData;
	/** @brief Time structure used during parsing operations */
	std::tm mTime;
	/** @brief Flag indicating if an event needs to be sent to subscribers */
	bool mEventSend = false;
	/** @brief Flag indicating if GPS fix status has changed */
	bool mFixChanged = false;
	/** @brief Модуль перестал выдавать NMEA - следующий initUart() будит его полностью */
	/*!
	  После пропажи данных режим модуля неизвестен: он мог сам уйти в короткий сон
	  после позиционирования (SIM68MD Hardware Design, 3.4), и тогда команда старта
	  без импульса на EINT_IN не выполняется. Поэтому повторная инициализация идёт
	  как из состояния Unknown - с импульсами на обоих выводах.
	*/
	bool mFailed = false;
	/** @brief Число подряд идущих сбоев тишины (0 сбрасывается первым разобранным NMEA) */
	uint8_t mFailCount = 0;
	/** @brief Время последнего завершения deinitUart() (esp_timer, мкс) для выдержки входа в сон */
	int64_t mLastDeinitTime = 0;
	/** @brief Модуль молчит: в режиме Run нет NMEA дольше CONFIG_SIM68MD_NMEA_TIMEOUT */
	/*!
	  В отличие от mFailed не сбрасывается при повторной инициализации и сне модуля -
	  только первым разобранным предложением NMEA.
	*/
	std::atomic<bool> mSilent{false};
	/** @brief Начало отсчёта работы без фиксации (esp_timer, мкс) */
	int64_t mNoFixStart = 0;
	/** @brief Число перезапусков модуля из-за долгого отсутствия фиксации */
	std::atomic<uint16_t> mRestarts{0};
	/** @brief Модуль перезапущен командой - его настройки сброшены */
	bool mRestarted = false;

	/** @brief Event queue set for managing multiple queues */
	QueueSetHandle_t mQueueSet = nullptr;
	/** @brief UART event queue handle */
	QueueHandle_t m_uart_queue = nullptr;
	/** @brief Сигнал готовности QueueSet в run() */
	SemaphoreHandle_t mReadySem = nullptr;
	/** @brief Разрешение продолжить run() после публикации singleton */
	SemaphoreHandle_t mStartSem = nullptr;
	/** @brief Buffer for storing raw NMEA data received from the GPS module */
	char mBuf[GPS_NMEA_BUF];

	/** @brief Current operating mode of the GPS module */
	std::atomic<EGPSMode> mRun{EGPSMode::Unknown};
	/** @brief Wait timer for timeout handling (in seconds) */
	uint32_t mWaitTime = 0;
	/** @brief Maximum satellite search time allowed */
	uint32_t mSearchTime = 0;
	/** @brief Start time for tracking search duration (esp_timer, мкс) */
	int64_t mStart_time = 0;

	/** @brief Counter for successful NMEA parsing operations */
	int16_t mCount = 0;

	/**
	 * @brief Initialize UART and activate GPS module
	 * Sets up UART communication parameters and activates the GPS module
	 */
	void initUart();

	/**
	 * @brief Auto-detect the module's power-down command protocol ($PAIR or $PMTK)
	 * Probes the module with both command variants and identifies the protocol
	 * from its acknowledgement. Falls back to the Kconfig default if the module
	 * stays silent. Called once, on the very first initUart().
	 */
	void detectVersion();

	/** @brief Apply mPDVersion to the active command strings */
	void selectVersion();

	/** @brief Set EINT_IN and EINT0 wakeup pins (direct GPIO or external callback) */
	void setSleepPins(bool eint_in, bool eint0);

	/** @brief Cleanly drain and remove m_uart_queue from mQueueSet without leaving stale tokens */
	void removeUartQueueFromSet();

	/**
	 * @brief Probe the module on the currently configured UART baudrate
	 * @return true if a protocol ACK ($PAIR001/$PMTK001) or valid NMEA sentence was received
	 */
	bool probeBaudrate();

	/**
	 * @brief Safely switch UART baudrate while in EGPSMode::Run (preserving QueueSet invariants)
	 * @param[in] baudrate Target UART baudrate (e.g. 9600)
	 */
	void switchBaudrate(int baudrate);

	/**
	 * @brief Mark current mBaudrate as confirmed and persist it to NVS if changed
	 */
	void confirmBaudrate();

	/**
	 * @brief Return next untried standard baudrate between 115200 and 9600, or 0 if exhausted
	 */
	int nextFallbackBaudrate();

	/**
	 * @brief Build ordered list of fallback baudrates (starting with default if NVS differed, then 115200..9600)
	 */
	size_t getFallbackBaudrates(int *out, size_t maxCount, int initialBaud) const;

	/**
	 * @brief Перезапуск модуля, если NMEA идёт, а фиксации нет CONFIG_SIM68MD_NOFIX_RESTART минут
	 * Вызывается раз в цикл задачи в режиме Run.
	 */
	void checkNoFix();

	/**
	 * @brief Deactivate UART with power saving mode selection
	 * @param[in] rtc true - switch to RTC mode, false - normal sleep
	 * Properly shuts down UART communication and puts GPS module in selected power saving mode
	 */
	void deinitUart(bool rtc = false);

	/**
	 * @brief Main task function (inherited from CBaseTask)
	 * Contains the main processing loop that handles GPS data and commands
	 */
	virtual void run() override;

	/**
	 * @brief Parse NMEA string and update GPS data
	 * @param[in] start  Pointer to string start
	 * @param[in] length String length (bytes)
	 * @return true - data successfully updated, false - parsing failed
	 * Processes NMEA sentences and updates the internal GPS data structure
	 */
	bool gps_decode(char *start, size_t length);

	/**
	 * @brief Private constructor (Singleton pattern)
	 * @param[in] cfg GPS configuration structure
	 * Creates and initializes a new GPS module instance
	 */
	explicit SIM68MD(SGPSConfig *cfg);

	/**
	 * @brief Destructor with resource release
	 * Properly cleans up all allocated resources and stops GPS operations
	 */
	virtual ~SIM68MD();

	/** @brief Allow access to base class sendCmd method */
	using CBaseTask::sendCmd;

public:
	/**
	 * @brief Get class instance
	 * @return Pointer to the singleton instance
	 * Returns the single instance of the SIM68MD class
	 */
	static SIM68MD *Instance() { return theSingleInstance; }

	/**
	 * @brief Initialize driver
	 * @param[in] cfg Module configuration
	 * @return Pointer to created instance
	 * Creates and initializes the GPS driver instance with the given configuration
	 */
	static SIM68MD *init(SGPSConfig *cfg);

	/**
	 * @brief Deinitialize driver
	 * Stops GPS operations and frees all allocated resources
	 */
	static void free();

	/**
	 * @brief Check driver activity
	 * @return true if driver is running, false otherwise
	 * Checks if the GPS driver instance exists and is active
	 */
	static inline bool isRun() { return (theSingleInstance != nullptr); }

	/**
	 * @brief Start GPS with search timeout
	 * @param[in] search_time Max satellite search time (0 - no limit)
	 * @return true - command accepted to queue, false - command failed
	 * Activates the GPS module with optional search time limit
	 */
	inline bool start(uint32_t search_time = 0)
	{
		return sendCmd(MSG_GPS_ON, 0, search_time, pdMS_TO_TICKS(50));
	}

	/**
	 * @brief Stop GPS with mode selection
	 * @param[in] rtc_mode true - deep sleep (RTC), false - normal
	 * @param[in] wake_after Time until auto-wake (0 - manual start)
	 * @return true - command accepted to queue, false - command failed
	 * Deactivates the GPS module and puts it in selected power saving mode
	 */
	inline bool stop(bool rtc_mode = false, uint32_t wake_after = 0)
	{
		return sendCmd(MSG_GPS_OFF, rtc_mode, wake_after, pdMS_TO_TICKS(50));
	}

	/**
	 * @brief Get current GPS state
	 * @return Current EGPSMode state
	 * Returns the current operating mode of the GPS module
	 */
	inline EGPSMode getState() { return mRun.load(std::memory_order_acquire); };

	/**
	 * @brief Модуль молчит
	 * @return true - в режиме Run не было NMEA дольше CONFIG_SIM68MD_NMEA_TIMEOUT и с тех пор
	 * ни одного разобранного предложения
	 */
	inline bool isSilent() { return mSilent.load(std::memory_order_acquire); }

	/**
	 * @brief Число перезапусков модуля из-за долгого отсутствия фиксации
	 * @return Счётчик с момента запуска драйвера
	 */
	inline uint16_t getRestarts() { return mRestarts.load(std::memory_order_acquire); }
};
