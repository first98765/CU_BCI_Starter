#define ADS_DRDY 4
#define ADS_RST 16
#define ADS_SCLK 14
#define ADS_MISO 19
#define ADS_MOSI 23
#define ADS_SS 15

// ------------------- SD Card Pin Configuration -------------------
#define SD_CS 5
#define SD_MOSI 23
#define SD_MISO 19
#define SD_CLK 18

// ------------------- Output Configuration Flags -------------------
#define ENABLE_SERIAL_OUTPUT 1                     // 1 = enabled, 0 = disabled
#define ENABLE_BLUETOOTH_OUTPUT 1                  // 1 = enabled, 0 = disabled
#define ENABLE_BLE_OUTPUT 1                        // 1 = enabled, 0 = disabled (for iPhone apps)
#define ENABLE_SD_OUTPUT 0                         // 1 = enabled, 0 = disabled (WARNING: SD shares GPIO19/23 with ADS1299 SPI — see main.cpp)
#define BLUETOOTH_DEVICE_NAME "BCI-EEG-Device-001" // Bluetooth device name
#define BLE_DEVICE_NAME "BCI-EEG-Device-001"       // BLE advertised name for iOS apps
#define BLE_OUTPUT_DECIMATION 5                    // send every Nth sample over BLE (5 = 100 pkt/s at 500 SPS, 50 pkt/s at 250 SPS)
#define BLE_LINES_PER_PACKET 2                     // pack multiple CSV rows into one BLE notification (max 2 — 3 lines exceeds MTU 185)
#define BLE_QUEUE_DEPTH 500                        // BLE lossless send buffer; fresh-data eviction prevents stale-sample replay after reconnects
#define BLE_NOTIFY_INTERVAL_MS 20                  // min ms between BLE notifications (20 ms = 50 pkt/s; balanced for 100 sps at decimation=5)
#define BLE_TX_POWER_LEVEL ESP_PWR_LVL_P3          // balanced power/range. Use ESP_PWR_LVL_P9 for max range.

// ------------------- Runtime Debug/Diagnostics -------------------
#define ADS_VERBOSE 0         // 1 = verbose ADS driver logs, 0 = lower CPU/serial overhead
#define ENABLE_ADS_REG_DUMP 0 // 1 = dump ADS registers at boot, 0 = skip

// ------------------- Performance Logging -------------------
#define ENABLE_PERF_LOG 0 // 1 = print [PERF] stats every second over Serial, 0 = disabled

// ------------------- ADS1299 Sample Rate -------------------
// ------------------- Device Identity -------------------
#define DEFAULT_DEVICE_ID 0 // 0 or 1; identifies this board in dual-device 16-ch setups

// ------------------- ADS1299 Sample Rate -------------------
#define ADS_SAMPLE_RATE 500        // 250 or 500 SPS
#define ADS_CONFIG1_250 0b11010110 // HR=1, DAISY_EN=1, CLK_EN=0, DR[2:0]=110 → 250 SPS
#define ADS_CONFIG1_500 0b11010101 // HR=1, DAISY_EN=1, CLK_EN=0, DR[2:0]=101 → 500 SPS
