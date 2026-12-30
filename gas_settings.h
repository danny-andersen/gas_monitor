#define DEBUG 0 // SET TO 0 TO REMOVE TRACES

#if DEBUG
#define D_Serial Serial
#define D_SerialBegin(...) Serial.begin(__VA_ARGS__)
#define D_print(...) Serial.print(__VA_ARGS__)
#define D_write(...) Serial.write(__VA_ARGS__)
#define D_println(...) Serial.println(__VA_ARGS__)
#define D_printf(...) Serial.printf(__VA_ARGS__)
#define D_flush() Serial.flush()
#else
#define D_Serial 0
#define D_SerialBegin(...)
#define D_print(...)
#define D_write(...)
#define D_println(...)
#define D_printf(...)
#define D_flush()
#endif

#define BATTERY_VOLTAGE_PIN 0
#define SOUNDER_PIN 2
#define SENSOR_POWER_PIN 3
#define TEST_PIN GPIO_NUM_4
#define ADD_I2C 0x77
#define BUTTON_PIN_BITMASK(GPIO) (1ULL << GPIO) // 2 ^ GPIO_NUMBER in hex

#define BATTERY_FULL 3.85
#define LOW_BATTERY_VOLTAGE 3.40
#define VERY_LOW_BATTERY_VOLTAGE 3.30
#define CRITICALLY_LOW_BATTERY_VOLTAGE 3.20
#define uS_TO_S_FACTOR 1000000ULL   /* Conversion factor for micro seconds to seconds */
#define FULL_POWER_TIME_TO_SLEEP 10 /* Time ESP32 will go to sleep (in seconds) */
#define NORMAL_TIME_TO_SLEEP 30     /* Time ESP32 will go to sleep (in seconds) when under battery power */
#define WARNING_TIME_TO_SLEEP 3     /* Time ESP32 will go to sleep if in warning condition (in seconds) */
#define HIGH_TIME_TO_SLEEP 1        /* Time ESP32 will go to sleep if in high alarm condition (in seconds) */
#define CRITICAL_TIME_TO_SLEEP 1    /* Time ESP32 will go to sleep in critical alarm (in seconds) */

#define FLASH_LED true
#define CACHE_SIZE 32   // Number of results that are cached
#define RESULTS_LEN 100 // Number of chars in a result string that are cached
#define FILTER_SIZE 9
#define BATTERY_HISTORY_SIZE 5 // Number of previous battery voltages to get the median over

// Reducer response is x10 for 50ppm, x100 for 1000ppm
//  CO ~x2 for 10ppm (9ppm is safe limit for CO)
#define CO_WARNING_THRESHOLD 0.9
// CO 10x == 50ppm is safe 8 hour limit
#define CO_HIGH_THRESHOLD 0.7
// CO 12.5x ~= 70ppm is critical limit
#define CO_CRITICAL_THRESHOLD 0.5
// NH3 25ppm recommended max, 35ppm is 15 min max, 50ppm is critical
#define NH3_REDUCER_WARNING_THRESHOLD 0.8
#define NH3_REDUCER_HIGH_THRESHOLD 0.6
#define NH3_REDUCER_CRITICAL_THRESHOLD 0.4
#define NH3_NH3_WARNING_THRESHOLD 0.8
#define NH3_NH3_HIGH_THRESHOLD 0.6
#define NH3_NH3_CRITICAL_THRESHOLD 0.4
// NO2 max limit is 1ppm, 3ppm is high, 5 ppm is critical
// No2 ~x7 for 1
#define NO2_WARNING_THRESHOLD 5
// NO2 x20 for 3
#define NO2_HIGH_THRESHOLD 10
// NO2 x30 for 5
#define NO2_CRITICAL_THRESHOLD 20

GasBreakout gas(Wire, 0x19);
RunningMedian medianFilter(FILTER_SIZE);
RunningMedian medianBatteryFilter(BATTERY_HISTORY_SIZE);

const float alpha = 0.1; // Smoothing factor (adjust as needed)
float filteredGasR = 0;
bool stayAwake = false;
float batteryVoltage = 0.0;

RTC_NOINIT_ATTR struct
{
    // Temp circular buffer for results strings, to send to control station when half full
    char resultsCache[CACHE_SIZE][RESULTS_LEN];
    // When the sample was gathered, based on total active time
    // We are only interested in sending the delta between now and then - the controlstation will turn this into wall clock time
    unsigned long resultsTimestamp[CACHE_SIZE];
    // Number of results in buffer not sent
    uint8_t resultsCacheCnt;
    // crude way of determining if powered on -
    // lastCacheCnt should be (resultsCacheCnt - 1) or 7 or 0 if resultsCacheCnt = 0,
    // otherwise we have been powered on and so need to reset everything
    uint8_t lastCacheCnt;
    // Total time since last power on event, including sleep time
    unsigned long activeTimeMs;
    // Used to initialise filters after power on
    uint8_t powerOnCnt;
    // Last alarm status - to allow for some time deadbanding
    uint8_t lastNH3AlarmStatus;
    // Whether the current critical alarm has been acknowledged and so whether sounder should be on or off
    bool criticalAlarmAcked;
    // Used to create a median filter to filter out sporadic large values
    uint8_t filterCnt;
    float reducerRawValues[FILTER_SIZE];
    float nh3RawValues[FILTER_SIZE];
    float oxRawValues[FILTER_SIZE];
    // Totals used to create the current average to determine if a reading is above normal.
    // After a count of a 1000, the total and sample count is divided by 10 to give an historic average that is more sensitive to gradual trends in recent data
    float totalReducer;
    float totalNh3;
    float totalOx;
    float totalSampleCnt;
    // Average out last samples of battery voltage to ensure we dont shutdown too early if get a rogue result
    float batteryVoltageHistory[BATTERY_HISTORY_SIZE];
} cache;
