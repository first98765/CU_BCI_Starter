#include "bci_starter.h"
#include <Preferences.h>
#include <string>
#if ENABLE_BLE_OUTPUT
#include "BLEDevice.h"
#include "BLEServer.h"
#include "BLEUtils.h"
#include "BLE2902.h"
#endif

ESPADS1299 ADS; // create an instance of ADS1299

typedef struct
{
    bool acquisitionEnabled;
    bool serialOutputEnabled;
    bool classicBtOutputEnabled;
    bool bleStreamEnabled;
    bool perfLogEnabled;
    uint16_t adsSampleRate;
    uint16_t bleDecimation;
    uint8_t bleLinesPerPacket;
    uint16_t bleNotifyIntervalMs;
    int8_t bleTxPowerDbm;
    uint8_t deviceId;
} DeviceConfig;

static Preferences devicePrefs;
static DeviceConfig deviceConfig;
static const char *kConfigNamespace = "bci_cfg";
static const uint8_t kConfigVersion = 2; // bumped: BLE buffer/decimation/pacing defaults changed

volatile bool adsReady = false; // Synchronization flag
static TaskHandle_t readAdsTaskHandle = nullptr;
static SemaphoreHandle_t adsMutex = nullptr;
// True only when ADS hardware is fully started and first conversion settled.
// The read task gates on this — NOT on deviceConfig.acquisitionEnabled — to
// prevent reads during the STOP→SDATAC→WREG→RDATAC→START transition.
static volatile bool adsAcquiring = false;
static volatile uint32_t sampleCounter = 0;

QueueHandle_t outputQueue;
QueueHandle_t sdQueue;
#if ENABLE_BLE_OUTPUT
QueueHandle_t bleQueue;

// BLE command queue — decouples onWrite callback from heavy processing
#define BLE_CMD_MAX_LEN 128
typedef struct
{
    uint8_t data[BLE_CMD_MAX_LEN];
    size_t len;
} BleCommandItem;
static QueueHandle_t bleCommandQueue = nullptr;
#endif

#if ENABLE_BLUETOOTH_OUTPUT
BluetoothSerial SerialBT;
#endif

#if ENABLE_BLE_OUTPUT
static BLEServer *bleServer = nullptr;
static BLECharacteristic *bleTxCharacteristic = nullptr;
static BLECharacteristic *bleRxCharacteristic = nullptr;
static volatile bool bleClientConnected = false;

static DeviceConfig makeDefaultDeviceConfig();
static void normalizeDeviceConfig(DeviceConfig *config);
static uint16_t normalizeAdsSampleRate(uint16_t requestedRate);
static void applyAdsSampleRateToHardware(uint16_t sampleRate);
static void loadDeviceConfigFromStorage();
static bool saveDeviceConfigToStorage();
static void applyDeviceConfig();
static void resetDeviceConfigToDefaults();
static void sendBleConfigLine(const char *message);
static void sendBleConfigStatus();
static void sendBleConfigHelp();
static void processBleConfigCommand(const uint8_t *rawData, size_t rawLen);
static void bleNotifyLine(const char *line, size_t len);
static void applyAcquisitionStateToHardware(bool enabled);

static void IRAM_ATTR onAdsDrdy()
{
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    if (readAdsTaskHandle != nullptr)
    {
        vTaskNotifyGiveFromISR(readAdsTaskHandle, &higherPriorityTaskWoken);
        if (higherPriorityTaskWoken == pdTRUE)
        {
            portYIELD_FROM_ISR();
        }
    }
}

class BLEServerCallbacksImpl : public BLEServerCallbacks
{
    void onConnect(BLEServer *pServer) override
    {
        (void)pServer;
        bleClientConnected = true;
        sendBleConfigLine("#CFG ready; send HELP or GET\n");
    }

    void onDisconnect(BLEServer *pServer) override
    {
        (void)pServer;
        bleClientConnected = false;
        BLEDevice::startAdvertising();
    }
};

class BLERxCallbacksImpl : public BLECharacteristicCallbacks
{
    void onWrite(BLECharacteristic *pCharacteristic) override
    {
        if (pCharacteristic == nullptr)
        {
            return;
        }

        size_t len = pCharacteristic->getLength();
        uint8_t *data = pCharacteristic->getData();
        if (data == nullptr || len == 0)
        {
            return;
        }

        // Queue the raw bytes for the command-processor task;
        // keeps this BLE-stack callback fast and non-blocking.
        if (bleCommandQueue != nullptr)
        {
            BleCommandItem item;
            item.len = (len > BLE_CMD_MAX_LEN) ? BLE_CMD_MAX_LEN : len;
            memcpy(item.data, data, item.len);
            xQueueSend(bleCommandQueue, &item, pdMS_TO_TICKS(50));
        }
    }
};

static DeviceConfig makeDefaultDeviceConfig()
{
    DeviceConfig defaults = {
        true,
        ENABLE_SERIAL_OUTPUT != 0,
        ENABLE_BLUETOOTH_OUTPUT != 0,
        true,
        ENABLE_PERF_LOG != 0,
        ADS_SAMPLE_RATE,
        BLE_OUTPUT_DECIMATION,
        BLE_LINES_PER_PACKET,
        BLE_NOTIFY_INTERVAL_MS,
        BLE_TX_POWER_LEVEL == ESP_PWR_LVL_N12 ? -12 : BLE_TX_POWER_LEVEL == ESP_PWR_LVL_N9 ? -9
                                                  : BLE_TX_POWER_LEVEL == ESP_PWR_LVL_N6   ? -6
                                                  : BLE_TX_POWER_LEVEL == ESP_PWR_LVL_N3   ? -3
                                                  : BLE_TX_POWER_LEVEL == ESP_PWR_LVL_N0   ? 0
                                                  : BLE_TX_POWER_LEVEL == ESP_PWR_LVL_P3   ? 3
                                                  : BLE_TX_POWER_LEVEL == ESP_PWR_LVL_P6   ? 6
                                                                                           : 9,
        DEFAULT_DEVICE_ID};
    normalizeDeviceConfig(&defaults);
    return defaults;
}

static bool parseBoolValue(const String &value, bool *parsedValue)
{
    if (parsedValue == nullptr)
    {
        return false;
    }

    String lowered = value;
    lowered.trim();
    lowered.toLowerCase();
    if (lowered == "1" || lowered == "true" || lowered == "on" || lowered == "yes")
    {
        *parsedValue = true;
        return true;
    }
    if (lowered == "0" || lowered == "false" || lowered == "off" || lowered == "no")
    {
        *parsedValue = false;
        return true;
    }
    return false;
}

static bool parseIntValue(const String &value, long *parsedValue)
{
    if (parsedValue == nullptr)
    {
        return false;
    }

    char *endPtr = nullptr;
    long result = strtol(value.c_str(), &endPtr, 10);
    if (endPtr == value.c_str() || (endPtr != nullptr && *endPtr != '\0'))
    {
        return false;
    }

    *parsedValue = result;
    return true;
}

static int8_t normalizeBleTxPowerDbm(int requestedDbm)
{
    static const int8_t kAllowedPowerLevels[] = {-12, -9, -6, -3, 0, 3, 6, 9};
    int8_t closest = kAllowedPowerLevels[0];
    int bestDistance = abs(requestedDbm - closest);

    for (size_t index = 1; index < (sizeof(kAllowedPowerLevels) / sizeof(kAllowedPowerLevels[0])); ++index)
    {
        int distance = abs(requestedDbm - kAllowedPowerLevels[index]);
        if (distance < bestDistance)
        {
            closest = kAllowedPowerLevels[index];
            bestDistance = distance;
        }
    }

    return closest;
}

static esp_power_level_t bleTxPowerLevelFromDbm(int8_t dbm)
{
    switch (normalizeBleTxPowerDbm(dbm))
    {
    case -12:
        return ESP_PWR_LVL_N12;
    case -9:
        return ESP_PWR_LVL_N9;
    case -6:
        return ESP_PWR_LVL_N6;
    case -3:
        return ESP_PWR_LVL_N3;
    case 0:
        return ESP_PWR_LVL_N0;
    case 3:
        return ESP_PWR_LVL_P3;
    case 6:
        return ESP_PWR_LVL_P6;
    default:
        return ESP_PWR_LVL_P9;
    }
}

static uint16_t normalizeAdsSampleRate(uint16_t requestedRate)
{
    return (requestedRate == 250) ? 250 : 500;
}

static void applyAdsSampleRateToHardware(uint16_t sampleRate)
{
    if (adsMutex == nullptr || xSemaphoreTake(adsMutex, pdMS_TO_TICKS(100)) != pdTRUE)
    {
        Serial.println("[WARN] ADS mutex timeout while changing sample rate.");
        return;
    }

    uint8_t config1Value = (normalizeAdsSampleRate(sampleRate) == 250) ? ADS_CONFIG1_250 : ADS_CONFIG1_500;

    ADS.STOP();
    ADS.SDATAC();
    ADS.WREG(CONFIG1, config1Value);

    xSemaphoreGive(adsMutex);
}

static void applyAcquisitionStateToHardware(bool enabled)
{
    if (adsMutex == nullptr || xSemaphoreTake(adsMutex, pdMS_TO_TICKS(100)) != pdTRUE)
    {
        Serial.println("[WARN] ADS mutex timeout while changing run state.");
        return;
    }

    if (enabled)
    {
        ADS.RDATAC();
        ADS.START();
        xSemaphoreGive(adsMutex);
        // Do NOT use xTaskNotifyGive here.  The DRDY ISR will
        // wake the read task once the first *real* conversion is
        // ready, preventing stale-data reads.
        return;
    }

    ADS.STOP();
    ADS.SDATAC();
    xSemaphoreGive(adsMutex);
}

static void normalizeDeviceConfig(DeviceConfig *config)
{
    if (config == nullptr)
    {
        return;
    }

#if !ENABLE_SERIAL_OUTPUT
    config->serialOutputEnabled = false;
#endif
#if !ENABLE_BLUETOOTH_OUTPUT
    config->classicBtOutputEnabled = false;
#endif
#if !ENABLE_BLE_OUTPUT
    config->bleStreamEnabled = false;
#endif

    config->adsSampleRate = normalizeAdsSampleRate(config->adsSampleRate);

    if (config->bleDecimation < 1)
    {
        config->bleDecimation = 1;
    }
    if (config->bleDecimation > 100)
    {
        config->bleDecimation = 100;
    }

    if (config->bleLinesPerPacket < 1)
    {
        config->bleLinesPerPacket = 1;
    }
    // Hard cap at 2: 3 lines × ~98 bytes worst-case = 294 bytes > BLE MTU-3 (182 bytes).
    // Sending more than the negotiated MTU causes silent ATT truncation and data corruption.
    if (config->bleLinesPerPacket > 2)
    {
        config->bleLinesPerPacket = 2;
    }

    if (config->bleNotifyIntervalMs < 7)
    {
        config->bleNotifyIntervalMs = 7;
    }
    if (config->bleNotifyIntervalMs > 200)
    {
        config->bleNotifyIntervalMs = 200;
    }

    config->bleTxPowerDbm = normalizeBleTxPowerDbm(config->bleTxPowerDbm);
}

static void loadDeviceConfigFromStorage()
{
    deviceConfig = makeDefaultDeviceConfig();

    if (!devicePrefs.begin(kConfigNamespace, true))
    {
        Serial.println("[WARN] Unable to open config storage; using defaults.");
        return;
    }

    uint8_t version = devicePrefs.getUChar("ver", 0);
    if (version == kConfigVersion)
    {
        deviceConfig.serialOutputEnabled = devicePrefs.getBool("ser_en", deviceConfig.serialOutputEnabled);
        deviceConfig.classicBtOutputEnabled = devicePrefs.getBool("bt_en", deviceConfig.classicBtOutputEnabled);
        deviceConfig.bleStreamEnabled = devicePrefs.getBool("ble_en", deviceConfig.bleStreamEnabled);
        deviceConfig.perfLogEnabled = devicePrefs.getBool("perf_en", deviceConfig.perfLogEnabled);
        uint16_t storedSps = devicePrefs.getUShort("ads_sps", deviceConfig.adsSampleRate);
        if (storedSps != (uint16_t)ADS_SAMPLE_RATE)
        {
            Serial.printf("[WARN] NVS ads_sps=%u differs from compile-time ADS_SAMPLE_RATE=%d; using compile-time value.\n",
                          (unsigned)storedSps, ADS_SAMPLE_RATE);
        }
        // Always use compile-time ADS_SAMPLE_RATE — NVS must not silently
        // override the sample rate after a firmware reflash.
        deviceConfig.adsSampleRate = (uint16_t)ADS_SAMPLE_RATE;
        deviceConfig.bleDecimation = devicePrefs.getUShort("ble_dec", deviceConfig.bleDecimation);
        deviceConfig.bleLinesPerPacket = devicePrefs.getUChar("ble_lin", deviceConfig.bleLinesPerPacket);
        deviceConfig.bleNotifyIntervalMs = devicePrefs.getUShort("ble_int", deviceConfig.bleNotifyIntervalMs);
        deviceConfig.bleTxPowerDbm = devicePrefs.getChar("ble_pwr", deviceConfig.bleTxPowerDbm);
        deviceConfig.deviceId = devicePrefs.getUChar("dev_id", deviceConfig.deviceId);
    }
    devicePrefs.end();

    normalizeDeviceConfig(&deviceConfig);
    // Acquisition should always default to started after reboot.
    deviceConfig.acquisitionEnabled = true;
}

static bool saveDeviceConfigToStorage()
{
    normalizeDeviceConfig(&deviceConfig);
    if (!devicePrefs.begin(kConfigNamespace, false))
    {
        Serial.println("[ERROR] Unable to open config storage for write.");
        return false;
    }

    bool ok = true;
    ok = ok && devicePrefs.putUChar("ver", kConfigVersion) > 0;
    ok = ok && devicePrefs.putBool("ser_en", deviceConfig.serialOutputEnabled);
    ok = ok && devicePrefs.putBool("bt_en", deviceConfig.classicBtOutputEnabled);
    ok = ok && devicePrefs.putBool("ble_en", deviceConfig.bleStreamEnabled);
    ok = ok && devicePrefs.putBool("perf_en", deviceConfig.perfLogEnabled);
    ok = ok && devicePrefs.putUShort("ads_sps", deviceConfig.adsSampleRate) > 0;
    ok = ok && devicePrefs.putUShort("ble_dec", deviceConfig.bleDecimation) > 0;
    ok = ok && devicePrefs.putUChar("ble_lin", deviceConfig.bleLinesPerPacket) > 0;
    ok = ok && devicePrefs.putUShort("ble_int", deviceConfig.bleNotifyIntervalMs) > 0;
    ok = ok && devicePrefs.putChar("ble_pwr", deviceConfig.bleTxPowerDbm) > 0;
    ok = ok && devicePrefs.putUChar("dev_id", deviceConfig.deviceId) > 0;
    devicePrefs.end();
    return ok;
}

static void applyDeviceConfig()
{
    normalizeDeviceConfig(&deviceConfig);

    if (adsReady && adsMutex != nullptr)
    {
        // Immediately pause the read task so it cannot touch the ADS
        // while we reconfigure the hardware.
        adsAcquiring = false;

        if (xSemaphoreTake(adsMutex, pdMS_TO_TICKS(200)) == pdTRUE)
        {
            ADS.STOP();
            delayMicroseconds(10); // ADS1299 needs >=4 tCLK after STOP

            ADS.SDATAC();
            // SDATAC already has ~12 µs internal delay

            uint8_t config1Value = (normalizeAdsSampleRate(deviceConfig.adsSampleRate) == 250)
                                       ? ADS_CONFIG1_250
                                       : ADS_CONFIG1_500;
            ADS.WREG(CONFIG1, config1Value);
            delayMicroseconds(10); // ADS1299 needs >=4 tCLK after WREG

            if (deviceConfig.acquisitionEnabled)
            {
                ADS.RDATAC();
                delayMicroseconds(10); // Extra settle after RDATAC
                ADS.START();

                // Wait for ADS to produce valid conversions.
                // 500 SPS → 2 ms/sample, 250 SPS → 4 ms/sample.
                // 50 ms gives ~12-25 conversions to stabilize.
                delay(50);

                // Flush stale data from the ADS output register.
                // The first few conversions after START may hold old values.
                for (int flush = 0; flush < 2; flush++)
                {
                    int waitCount = 0;
                    while (digitalRead(ADS_DRDY) != LOW && waitCount < 100)
                    {
                        delayMicroseconds(100);
                        waitCount++;
                    }
                    if (digitalRead(ADS_DRDY) == LOW)
                    {
                        ADS.updateChannelData();
                    }
                }
            }

            xSemaphoreGive(adsMutex);

            if (deviceConfig.acquisitionEnabled)
            {
                // Now safe: ADS is running and has valid data.
                adsAcquiring = true;
            }
            else
            {
                if (outputQueue != nullptr)
                {
                    xQueueReset(outputQueue);
                }
                if (sdQueue != nullptr)
                {
                    xQueueReset(sdQueue);
                }
#if ENABLE_BLE_OUTPUT
                if (bleQueue != nullptr)
                {
                    xQueueReset(bleQueue);
                }
#endif
            }
        }
        else
        {
            Serial.println("[WARN] ADS mutex timeout in applyDeviceConfig");
        }
    }

#if ENABLE_BLE_OUTPUT
    if (bleQueue != nullptr && !deviceConfig.bleStreamEnabled)
    {
        xQueueReset(bleQueue);
    }
    if (bleServer != nullptr)
    {
        BLEDevice::setPower(bleTxPowerLevelFromDbm(deviceConfig.bleTxPowerDbm));
    }
#endif
}

static void resetDeviceConfigToDefaults()
{
    deviceConfig = makeDefaultDeviceConfig();
    applyDeviceConfig();
    saveDeviceConfigToStorage();
}

void initDeviceConfig()
{
    loadDeviceConfigFromStorage();
    applyDeviceConfig();

    Serial.printf("[INFO] Config loaded: dev_id=%u run=%u serial=%u bt=%u ble=%u perf=%u ads_sps=%u decim=%u lines=%u notify_ms=%u pwr_dbm=%d\n",
                  (unsigned)deviceConfig.deviceId,
                  deviceConfig.acquisitionEnabled ? 1U : 0U,
                  deviceConfig.serialOutputEnabled ? 1U : 0U,
                  deviceConfig.classicBtOutputEnabled ? 1U : 0U,
                  deviceConfig.bleStreamEnabled ? 1U : 0U,
                  deviceConfig.perfLogEnabled ? 1U : 0U,
                  (unsigned)deviceConfig.adsSampleRate,
                  (unsigned)deviceConfig.bleDecimation,
                  (unsigned)deviceConfig.bleLinesPerPacket,
                  (unsigned)deviceConfig.bleNotifyIntervalMs,
                  (int)deviceConfig.bleTxPowerDbm);
}

static void sendBleConfigLine(const char *message)
{
    if (message == nullptr)
    {
        return;
    }

    // Mirror config responses to Serial for easier debugging in monitor.
    Serial.print(message);
    bleNotifyLine(message, strlen(message));
}

static void sendBleConfigStatus()
{
    char statusLine[160];
    snprintf(statusLine, sizeof(statusLine),
             "#CFG dev_id=%u run=%u serial=%u bt=%u ble=%u perf=%u ads_sps=%u decim=%u lines=%u notify_ms=%u tx_dbm=%d\n",
             (unsigned)deviceConfig.deviceId,
             deviceConfig.acquisitionEnabled ? 1U : 0U,
             deviceConfig.serialOutputEnabled ? 1U : 0U,
             deviceConfig.classicBtOutputEnabled ? 1U : 0U,
             deviceConfig.bleStreamEnabled ? 1U : 0U,
             deviceConfig.perfLogEnabled ? 1U : 0U,
             (unsigned)deviceConfig.adsSampleRate,
             (unsigned)deviceConfig.bleDecimation,
             (unsigned)deviceConfig.bleLinesPerPacket,
             (unsigned)deviceConfig.bleNotifyIntervalMs,
             (int)deviceConfig.bleTxPowerDbm);
    sendBleConfigLine(statusLine);
}

static void sendBleConfigHelp()
{
    sendBleConfigLine("#CFG cmds: GET, HELP, RESTART, RESET, START, STOP, SYNC, SET key=value\n");
    sendBleConfigLine("#CFG keys: device_id acquisition serial_output bt_output ble_stream perf_log ads_sample_rate ble_decimation ble_lines ble_notify_ms ble_tx_power_dbm\n");
}

static void processBleConfigCommand(const uint8_t *rawData, size_t rawLen)
{
    if (rawData == nullptr || rawLen == 0)
    {
        return;
    }

    String payload;
    payload.reserve(rawLen + 1);

    for (size_t i = 0; i < rawLen; ++i)
    {
        char c = (char)rawData[i];

        // Normalize common line endings.
        if (c == '\r')
        {
            c = '\n';
        }

        // Drop nulls and non-printable framing bytes from some BLE apps.
        if (c == '\0')
        {
            continue;
        }
        if ((unsigned char)c < 0x20 && c != '\n' && c != '\t')
        {
            continue;
        }

        payload += c;
    }

    payload.trim();
    if (payload.length() == 0)
    {
        sendBleConfigLine("#CFG ERR empty command\n");
        return;
    }

    int start = 0;
    while (start < payload.length())
    {
        int end = payload.indexOf('\n', start);
        if (end < 0)
        {
            end = payload.length();
        }

        String command = payload.substring(start, end);
        start = end + 1;

        command.trim();
        if (command.length() == 0)
        {
            continue;
        }

        // Accept quoted commands such as "GET" from generic BLE terminal apps.
        if (command.length() >= 2 && command.charAt(0) == '"' && command.charAt(command.length() - 1) == '"')
        {
            command = command.substring(1, command.length() - 1);
            command.trim();
        }

        if (command.equalsIgnoreCase("GET") || command.equalsIgnoreCase("STATUS"))
        {
            sendBleConfigStatus();
            continue;
        }

        if (command.equalsIgnoreCase("HELP"))
        {
            sendBleConfigHelp();
            continue;
        }

        if (command.equalsIgnoreCase("START"))
        {
            deviceConfig.acquisitionEnabled = true;
            applyDeviceConfig();
            if (!saveDeviceConfigToStorage())
            {
                sendBleConfigLine("#CFG ERR failed to save config\n");
                continue;
            }
            sendBleConfigLine("#CFG OK acquisition started\n");
            sendBleConfigStatus();
            continue;
        }

        if (command.equalsIgnoreCase("STOP"))
        {
            deviceConfig.acquisitionEnabled = false;
            applyDeviceConfig();
            if (!saveDeviceConfigToStorage())
            {
                sendBleConfigLine("#CFG ERR failed to save config\n");
                continue;
            }
            sendBleConfigLine("#CFG OK acquisition stopped\n");
            sendBleConfigStatus();
            continue;
        }

        if (command.equalsIgnoreCase("RESTART"))
        {
            sendBleConfigLine("#CFG OK restarting\n");
            delay(150);
            ESP.restart();
            return;
        }

        if (command.equalsIgnoreCase("RESET"))
        {
            resetDeviceConfigToDefaults();
            sendBleConfigLine("#CFG OK reset to defaults; restarting\n");
            delay(150);
            ESP.restart();
            return;
        }

        if (command.equalsIgnoreCase("SYNC"))
        {
            sampleCounter = 0;
            sendBleConfigLine("#SYNC OK\n");
            continue;
        }

        if (!command.startsWith("SET "))
        {
            sendBleConfigLine("#CFG ERR unknown command\n");
            continue;
        }

        String assignment = command.substring(4);
        int separator = assignment.indexOf('=');
        if (separator < 0)
        {
            sendBleConfigLine("#CFG ERR use SET key=value\n");
            continue;
        }

        String key = assignment.substring(0, separator);
        String value = assignment.substring(separator + 1);
        key.trim();
        value.trim();
        key.toLowerCase();

        DeviceConfig updatedConfig = deviceConfig;
        long parsedInt = 0;

        if (key == "acquisition")
        {
            if (!parseBoolValue(value, &updatedConfig.acquisitionEnabled))
            {
                sendBleConfigLine("#CFG ERR acquisition expects 0/1\n");
                continue;
            }
        }
        else if (key == "serial_output")
        {
#if ENABLE_SERIAL_OUTPUT
            if (!parseBoolValue(value, &updatedConfig.serialOutputEnabled))
            {
                sendBleConfigLine("#CFG ERR serial_output expects 0/1\n");
                continue;
            }
#else
            sendBleConfigLine("#CFG ERR serial output not compiled in\n");
            continue;
#endif
        }
        else if (key == "bt_output")
        {
#if ENABLE_BLUETOOTH_OUTPUT
            if (!parseBoolValue(value, &updatedConfig.classicBtOutputEnabled))
            {
                sendBleConfigLine("#CFG ERR bt_output expects 0/1\n");
                continue;
            }
#else
            sendBleConfigLine("#CFG ERR Bluetooth Classic not compiled in\n");
            continue;
#endif
        }
        else if (key == "ble_stream")
        {
            if (!parseBoolValue(value, &updatedConfig.bleStreamEnabled))
            {
                sendBleConfigLine("#CFG ERR ble_stream expects 0/1\n");
                continue;
            }
        }
        else if (key == "perf_log")
        {
            if (!parseBoolValue(value, &updatedConfig.perfLogEnabled))
            {
                sendBleConfigLine("#CFG ERR perf_log expects 0/1\n");
                continue;
            }
        }
        else if (key == "ads_sample_rate")
        {
            if (!parseIntValue(value, &parsedInt) || (parsedInt != 250 && parsedInt != 500))
            {
                sendBleConfigLine("#CFG ERR ads_sample_rate only supports 250 or 500\n");
                continue;
            }
            updatedConfig.adsSampleRate = (uint16_t)parsedInt;
        }
        else if (key == "ble_decimation")
        {
            if (!parseIntValue(value, &parsedInt) || parsedInt < 1 || parsedInt > 100)
            {
                sendBleConfigLine("#CFG ERR ble_decimation range 1..100\n");
                continue;
            }
            updatedConfig.bleDecimation = (uint16_t)parsedInt;
        }
        else if (key == "ble_lines")
        {
            if (!parseIntValue(value, &parsedInt) || parsedInt < 1 || parsedInt > 2)
            {
                sendBleConfigLine("#CFG ERR ble_lines range 1..2 (3 lines exceeds BLE MTU)\n");
                continue;
            }
            updatedConfig.bleLinesPerPacket = (uint8_t)parsedInt;
        }
        else if (key == "ble_notify_ms")
        {
            if (!parseIntValue(value, &parsedInt) || parsedInt < 7 || parsedInt > 200)
            {
                sendBleConfigLine("#CFG ERR ble_notify_ms range 7..200\n");
                continue;
            }
            updatedConfig.bleNotifyIntervalMs = (uint16_t)parsedInt;
        }
        else if (key == "ble_tx_power_dbm")
        {
            if (!parseIntValue(value, &parsedInt))
            {
                sendBleConfigLine("#CFG ERR ble_tx_power_dbm expects integer\n");
                continue;
            }
            updatedConfig.bleTxPowerDbm = normalizeBleTxPowerDbm((int)parsedInt);
        }
        else if (key == "device_id")
        {
            if (!parseIntValue(value, &parsedInt) || parsedInt < 0 || parsedInt > 255)
            {
                sendBleConfigLine("#CFG ERR device_id range 0..255\n");
                continue;
            }
            updatedConfig.deviceId = (uint8_t)parsedInt;
        }
        else
        {
            sendBleConfigLine("#CFG ERR unknown key\n");
            continue;
        }

        deviceConfig = updatedConfig;
        applyDeviceConfig();
        if (!saveDeviceConfigToStorage())
        {
            sendBleConfigLine("#CFG ERR failed to save config\n");
            continue;
        }

        sendBleConfigLine("#CFG OK saved\n");
        sendBleConfigStatus();
    }
}

static void initBLE()
{
    // NUS-like UART over BLE UUIDs (widely supported by mobile apps)
    static const char *serviceUuid = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
    static const char *txCharUuid = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";
    static const char *rxCharUuid = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";

    // Append device_id to BLE name so dual boards are distinguishable during scan
    char bleName[64];
    snprintf(bleName, sizeof(bleName), "%s-%u", BLE_DEVICE_NAME, (unsigned)deviceConfig.deviceId);
    BLEDevice::init(bleName);
    BLEDevice::setMTU(185);
    BLEDevice::setPower(bleTxPowerLevelFromDbm(deviceConfig.bleTxPowerDbm));
    bleServer = BLEDevice::createServer();
    bleServer->setCallbacks(new BLEServerCallbacksImpl());

    BLEService *service = bleServer->createService(serviceUuid);
    bleTxCharacteristic = service->createCharacteristic(
        txCharUuid,
        BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
    bleTxCharacteristic->addDescriptor(new BLE2902());
    bleTxCharacteristic->setValue("waiting-for-eeg\n");

    // RX characteristic improves compatibility with UART-style BLE apps.
    bleRxCharacteristic = service->createCharacteristic(
        rxCharUuid,
        BLECharacteristic::PROPERTY_WRITE_NR | BLECharacteristic::PROPERTY_WRITE);
    bleRxCharacteristic->setCallbacks(new BLERxCallbacksImpl());

    service->start();
    BLEAdvertising *advertising = BLEDevice::getAdvertising();
    BLEAdvertisementData advData;
    advData.setFlags(0x06); // General Discoverable + BR/EDR not supported
    advData.setCompleteServices(BLEUUID(serviceUuid));
    advertising->setAdvertisementData(advData);

    BLEAdvertisementData scanRespData;
    scanRespData.setName(bleName);
    scanRespData.setShortName("BCI-EEG");
    advertising->setScanResponseData(scanRespData);

    advertising->setScanResponse(true);
    advertising->setMinInterval(0x20);  // 20 ms
    advertising->setMaxInterval(0x40);  // 40 ms
    advertising->setMinPreferred(0x06); // 7.5 ms minimum preferred connection interval
    advertising->setMaxPreferred(0x12); // 22.5 ms maximum preferred connection interval (was setMinPreferred — copy-paste bug)
    BLEDevice::startAdvertising();

    Serial.printf("[INFO] BLE advertising as \"%s\" (device_id=%u)\n", bleName, (unsigned)deviceConfig.deviceId);
    Serial.println("[INFO] BLE MTU target set to 185 for longer notification payloads");
    Serial.printf("[INFO] BLE TX power level set to %d dBm\n", (int)deviceConfig.bleTxPowerDbm);
    Serial.println("[INFO] BLE config channel ready on RX characteristic; send HELP or GET.");
    Serial.println("[INFO] BLE TX characteristic supports READ and NOTIFY for mobile app compatibility");

    // Command queue + processor task — keeps the onWrite BLE callback
    // non-blocking so the BLE stack never drops incoming writes.
    bleCommandQueue = xQueueCreate(8, sizeof(BleCommandItem));
    if (bleCommandQueue == nullptr)
    {
        Serial.println("[ERROR] Failed to create BLE command queue");
    }
}

// Dedicated task that drains bleCommandQueue and processes config commands.
// Runs on Core 1 so it can safely do NVS writes, mutex waits, and BLE TX.
static void bleCommandProcessorTask(void *parameter)
{
    BleCommandItem item;
    for (;;)
    {
        if (xQueueReceive(bleCommandQueue, &item, portMAX_DELAY) == pdPASS)
        {
            processBleConfigCommand(item.data, item.len);
        }
    }
}

static void bleNotifyLine(const char *line, size_t len)
{
    if (!bleTxCharacteristic || !bleClientConnected || !line || len == 0)
    {
        return;
    }

    // BLE MTU is negotiated to 185 bytes; ATT notification overhead = 3 bytes.
    // Maximum notification payload = 182 bytes.  The old 128-byte buffer caused
    // silent truncation of every 2-line packet (~168 bytes), corrupting the
    // second CSV row mid-field and producing distorted waveforms on the receiver.
    static const size_t kBleMaxPayload = 182; // MTU(185) - ATT_HDR(3)
    uint8_t packet[182];
    size_t packetLen = (len < kBleMaxPayload) ? len : kBleMaxPayload;
    memcpy(packet, line, packetLen);
    bleTxCharacteristic->setValue(packet, packetLen);
    bleTxCharacteristic->notify();
}
#endif

typedef struct
{
    unsigned long timestamp;
    uint32_t sampleNum;
    int ch[8];
} ADSData;

// Optional counters for diagnostics
static volatile unsigned long droppedOutputSamples = 0;
static volatile unsigned long droppedSdSamples = 0;
static volatile unsigned long acquiredSamples = 0;
static volatile unsigned long outputSentSamples = 0;
static volatile unsigned long bleNotifiedSamples = 0;
#if ENABLE_BLE_OUTPUT
static volatile unsigned long bleDroppedSamples = 0;
#endif

void initADS()
{
    if (adsMutex == nullptr)
    {
        adsMutex = xSemaphoreCreateMutex();
        if (adsMutex == nullptr)
        {
            Serial.println("[ERROR] Failed to create ADS mutex");
            return;
        }
    }

    pinMode(ADS_DRDY, INPUT);
    ADS.initialize(ADS_DRDY, ADS_RST, 2, false);
    ADS.verbose = (ADS_VERBOSE != 0);
    ADS.RESET();
    delay(50);
    ADS.STOP();
    ADS.SDATAC();

    deviceConfig.adsSampleRate = normalizeAdsSampleRate(deviceConfig.adsSampleRate);
    applyAdsSampleRateToHardware(deviceConfig.adsSampleRate);
    ADS.WREG(CONFIG2, 0b11000000);
    ADS.WREG(CONFIG3, 0b11101100);
    ADS.WREG(CONFIG4, 0x00);

    // All channels enabled, normal input, gain 4x
    for (int i = 1; i <= 8; i++)
    {
        ADS.WREG(CH1SET + i - 1, 0b01100000);
    }

    ADS.RREGS(0x00, 0x17);

    byte id = ADS.getDeviceID();
    Serial.printf("[INFO] Device ID = 0x%02X\n", id);

    // Always verify CONFIG1 was written correctly (critical for sample rate).
    {
        byte actualConfig1 = ADS.RREG(CONFIG1);
        uint8_t expectedConfig1 = (normalizeAdsSampleRate(deviceConfig.adsSampleRate) == 250)
                                      ? ADS_CONFIG1_250
                                      : ADS_CONFIG1_500;
        Serial.printf("[INFO] CONFIG1: expected=0x%02X actual=0x%02X (ads_sps=%u)\n",
                      expectedConfig1, actualConfig1, (unsigned)deviceConfig.adsSampleRate);
        if (actualConfig1 != expectedConfig1)
        {
            Serial.println("[ERROR] CONFIG1 mismatch! Retrying write...");
            ADS.WREG(CONFIG1, expectedConfig1);
            actualConfig1 = ADS.RREG(CONFIG1);
            Serial.printf("[INFO] CONFIG1 after retry: 0x%02X\n", actualConfig1);
        }
    }

#if ENABLE_ADS_REG_DUMP
    // Optional register readback for bring-up/debug only.
    Serial.println("[DEBUG] Register readback:");
    for (int reg = 0; reg <= 0x17; reg++)
    {
        byte val = ADS.RREG(reg);
        if ((reg == CONFIG1) || (reg == CH1SET) || (reg == 0x00))
        {
            Serial.printf("  REG[0x%02X] = 0x%02X\n", reg, val);
        }
    }
#endif

    ADS.RDATAC();
    ADS.START();

    // CRITICAL: Wait for ADS to stabilize before FreeRTOS tasks start
    delay(500);
    adsReady = true;
    adsAcquiring = true;
    Serial.println("[INFO] ADS1299 initialized and streaming.");
}

void initBluetooth()
{
#if ENABLE_BLUETOOTH_OUTPUT
    Serial.println("[DEBUG] Initializing Bluetooth...");
    bool btOk = SerialBT.begin(BLUETOOTH_DEVICE_NAME);
    delay(2000); // Give Bluetooth more time to initialize

    Serial.printf("[INFO] Bluetooth Classic init: %s\n", btOk ? "OK" : "FAILED");
    Serial.println("[INFO] Bluetooth device name: " BLUETOOTH_DEVICE_NAME);
    Serial.println("[INFO] macOS/Android can discover Classic SPP in Bluetooth settings.");
    Serial.println("[INFO] iPhone does not show Classic SPP in Settings; use BLE mode in a BLE app.");

    // Note: SerialBT.isReady() may not be reliable in all ESP32 Arduino versions
    // The device should be discoverable regardless
#endif

#if ENABLE_BLE_OUTPUT
    initBLE();
#endif
}

void writeSD(void *parameter)
{
    ADSData data;
    char line[128];

    for (;;)
    {
        if (xQueueReceive(sdQueue, &data, portMAX_DELAY))
        {
            int len = snprintf(line, sizeof(line), "%u,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
                               (unsigned)deviceConfig.deviceId,
                               (unsigned long)data.sampleNum,
                               data.timestamp,
                               data.ch[0], data.ch[1], data.ch[2], data.ch[3],
                               data.ch[4], data.ch[5], data.ch[6], data.ch[7]);

#if ENABLE_SD_OUTPUT
            if (len > 0)
            {
                appendFile(line);
            }
#endif

            vTaskDelay(5); // give other tasks priority
        }
    }
}

void setupFreeRTOS()
{
    outputQueue = xQueueCreate(200, sizeof(ADSData));
#if ENABLE_SD_OUTPUT
    sdQueue = xQueueCreate(300, sizeof(ADSData));
#else
    sdQueue = NULL;
#endif
#if ENABLE_BLE_OUTPUT
    // Large queue so BLE can lag behind (e.g. brief reconnects) without dropping.
    bleQueue = xQueueCreate(BLE_QUEUE_DEPTH, sizeof(ADSData));
    if (bleQueue == NULL)
    {
        Serial.println("[ERROR] Failed to create BLE queue");
    }
#endif
    if (outputQueue == NULL
#if ENABLE_SD_OUTPUT
        || sdQueue == NULL
#endif
    )
    {
        Serial.println("Error creating queue");
        return;
    }

    xTaskCreatePinnedToCore(
        readADSTask, "ReadADS", 4096, NULL, 3, &readAdsTaskHandle, 0); // Core 0, highest priority
    xTaskCreatePinnedToCore(
        writeSerial, "writeSerial", 8192, NULL, 2, NULL, 1); // Core 1
#if ENABLE_SD_OUTPUT
    xTaskCreatePinnedToCore(
        writeSD, "writeSD", 8192, NULL, 1, NULL, 1); // Core 1, lowest
#endif
#if ENABLE_BLE_OUTPUT
    xTaskCreatePinnedToCore(
        writeBLE, "writeBLE", 4096, NULL, 1, NULL, 1); // Core 1, same as writeSD
    xTaskCreatePinnedToCore(
        bleCommandProcessorTask, "bleCmdProc", 4096, NULL, 2, NULL, 1); // Core 1, above data tasks
#endif

    attachInterrupt(digitalPinToInterrupt(ADS_DRDY), onAdsDrdy, FALLING);
}

#if ENABLE_BLE_OUTPUT
// Dedicated BLE task: drains bleQueue at a paced rate so the GATT TX buffer
// never overflows. BLE_NOTIFY_INTERVAL_MS keeps throughput below the BLE 4.x
// safe limit (~40 pkt/s) without dropping any queued samples.
void writeBLE(void *parameter)
{
    ADSData data;
    char line[128];
    // Must not exceed bleNotifyLine's kBleMaxPayload (182 bytes = MTU 185 - ATT 3).
    // The existing overflow guard inside the pack loop will stop adding lines before
    // this buffer is exceeded, so two lines of ~98 bytes worst-case (196 bytes) will
    // correctly fall back to one line per notification.
    char packet[182];

    for (;;)
    {
        // Block until a sample is available (no CPU waste when idle).
        if (xQueueReceive(bleQueue, &data, portMAX_DELAY) == pdPASS)
        {
            if (bleClientConnected)
            {
                size_t packetLen = 0;
                unsigned int packedLines = 0;

                while (packedLines < deviceConfig.bleLinesPerPacket)
                {
                    int len = snprintf(line, sizeof(line), "%u,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
                                       (unsigned)deviceConfig.deviceId,
                                       (unsigned long)data.sampleNum,
                                       data.timestamp,
                                       data.ch[0], data.ch[1], data.ch[2], data.ch[3],
                                       data.ch[4], data.ch[5], data.ch[6], data.ch[7]);
                    if (len <= 0 || (packetLen + (size_t)len) > sizeof(packet))
                    {
                        break;
                    }

                    memcpy(packet + packetLen, line, (size_t)len);
                    packetLen += (size_t)len;
                    packedLines++;

                    if (packedLines >= deviceConfig.bleLinesPerPacket)
                    {
                        break;
                    }

                    if (xQueueReceive(bleQueue, &data, pdMS_TO_TICKS(2)) != pdPASS)
                    {
                        break;
                    }
                }

                if (packetLen > 0)
                {
                    bleNotifyLine(packet, packetLen);
                    bleNotifiedSamples += packedLines;
                    // Adaptive pacing: respect the configured interval only when the
                    // queue is nearly empty.  If the queue is backing up (>50 items =
                    // ~500 ms headroom at 100 sps), skip the delay so we drain faster
                    // and keep data fresh without dropping samples in readADSTask.
                    if (uxQueueMessagesWaiting(bleQueue) < 50)
                    {
                        vTaskDelay(pdMS_TO_TICKS(deviceConfig.bleNotifyIntervalMs));
                    }
                }
            }
            // If not connected, sample is consumed (discarded) — queue won't fill.
        }
    }
}
#endif

// Check for incoming serial commands (e.g. SYNC from PC monitor)
static void checkSerialCommands()
{
    static char serialCmdBuf[64];
    static size_t serialCmdLen = 0;

    while (Serial.available())
    {
        char c = Serial.read();
        if (c == '\n' || c == '\r')
        {
            if (serialCmdLen > 0)
            {
                serialCmdBuf[serialCmdLen] = '\0';
                String cmd(serialCmdBuf);
                cmd.trim();

                if (cmd.equalsIgnoreCase("SYNC"))
                {
                    sampleCounter = 0;
                    Serial.println("#SYNC OK");
                }

                serialCmdLen = 0;
            }
        }
        else if (serialCmdLen < sizeof(serialCmdBuf) - 1)
        {
            serialCmdBuf[serialCmdLen++] = c;
        }
    }
}

// Task to handle serial and Bluetooth output
void writeSerial(void *parameter)
{
    ADSData data;
    char line[128];
    unsigned long lastPerfMs = millis();

    for (;;)
    {
        checkSerialCommands();

        if (xQueueReceive(outputQueue, &data, pdMS_TO_TICKS(10)))
        {
            int len = snprintf(line, sizeof(line), "%u,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
                               (unsigned)deviceConfig.deviceId,
                               (unsigned long)data.sampleNum,
                               data.timestamp,
                               data.ch[0], data.ch[1], data.ch[2], data.ch[3],
                               data.ch[4], data.ch[5], data.ch[6], data.ch[7]);

            if (len > 0)
            {
                outputSentSamples++;
#if ENABLE_SERIAL_OUTPUT
                if (deviceConfig.serialOutputEnabled)
                {
                    Serial.print(line);
                }
#endif

#if ENABLE_BLUETOOTH_OUTPUT
                if (deviceConfig.classicBtOutputEnabled && SerialBT.hasClient())
                {
                    SerialBT.print(line);
                }
#endif

                // BLE output is handled by the dedicated writeBLE task (see above).
            }
        }

#if ENABLE_SERIAL_OUTPUT
        unsigned long now = millis();
        if (deviceConfig.perfLogEnabled && (now - lastPerfMs >= 1000))
        {
            UBaseType_t outDepth = outputQueue ? uxQueueMessagesWaiting(outputQueue) : 0;
            UBaseType_t sdDepth = sdQueue ? uxQueueMessagesWaiting(sdQueue) : 0;
#if ENABLE_BLE_OUTPUT
            UBaseType_t bleDepth = bleQueue ? uxQueueMessagesWaiting(bleQueue) : 0;
            Serial.printf(
                "[PERF] acq=%lu out=%lu ble=%lu drop_out=%lu drop_sd=%lu drop_ble=%lu q_out=%u q_sd=%u q_ble=%u\n",
                acquiredSamples, outputSentSamples, bleNotifiedSamples,
                droppedOutputSamples, droppedSdSamples, bleDroppedSamples,
                (unsigned)outDepth, (unsigned)sdDepth, (unsigned)bleDepth);
#else
            Serial.printf(
                "[PERF] acq=%lu out=%lu drop_out=%lu drop_sd=%lu q_out=%u q_sd=%u\n",
                acquiredSamples, outputSentSamples,
                droppedOutputSamples, droppedSdSamples,
                (unsigned)outDepth, (unsigned)sdDepth);
#endif
            lastPerfMs = now;
        }
#endif
    }
}

#if ENABLE_BLE_OUTPUT
// Spike rejection: return the median of three int values using a 3-compare
// sorting network (branchless, no heap allocation, O(1)).
// A single SPI-glitch outlier is always the extreme value in a 3-element set,
// so the median reliably picks the correct signal value and discards the spike.
static inline int median3(int a, int b, int c)
{
    if (a > b)
    {
        int t = a;
        a = b;
        b = t;
    }
    if (b > c)
    {
        int t = b;
        b = c;
        c = t;
    }
    if (a > b)
    {
        int t = a;
        a = b;
        b = t;
    }
    return b;
}
#endif

void readADSTask(void *parameter)
{
    ADSData data;
    unsigned long zeroStreak = 0;

    // Wait for ADS to be ready
    while (!adsReady)
    {
        vTaskDelay(10);
    }

    ulTaskNotifyTake(pdTRUE, 0);
    bool wasAcquiring = false;

    for (;;)
    {
        if (!adsAcquiring)
        {
            // Drain stale DRDY notifications while paused.
            ulTaskNotifyTake(pdTRUE, 0);
            wasAcquiring = false;
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        // Transition: just resumed after STOP→START.
        // Drain every accumulated notification so the first real
        // ulTaskNotifyTake below blocks until a *fresh* DRDY.
        if (!wasAcquiring)
        {
            wasAcquiring = true;
            while (ulTaskNotifyTake(pdTRUE, 0) > 0)
            {
            }
            Serial.println("[INFO] ADS acquisition resumed; stale notifications drained.");
            continue;
        }

        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000)) == 0)
        {
            Serial.println("[WARN] ADS DRDY timeout; check wiring or ADS init.");
            continue;
        }

        // Verify the DRDY pin is actually LOW (real data ready).
        if (digitalRead(ADS_DRDY) != LOW)
        {
            continue;
        }

        if (adsMutex == nullptr || xSemaphoreTake(adsMutex, pdMS_TO_TICKS(20)) != pdTRUE)
        {
            Serial.println("[WARN] ADS mutex busy in read task");
            continue;
        }

        ADS.updateChannelData();

        bool allZero = true;
        for (int i = 0; i < 8; i++)
        {
            if (ADS.channelData[i] != 0)
            {
                allZero = false;
                break;
            }
        }
        if (allZero)
        {
            zeroStreak++;
            if (zeroStreak == 500)
            {
                Serial.println("[ERROR] 500 consecutive all-zero reads — SPI bus likely broken. Reinitializing...");
                ADS.spiADS.begin(ADS_SCLK, ADS_MISO, ADS_MOSI, ADS_SS);
                ADS.RDATAC();
                ADS.START();
                zeroStreak = 0;
            }
        }
        else
        {
            zeroStreak = 0;
        }

        data.timestamp = millis();
        data.sampleNum = sampleCounter++;
        for (int8_t i = 0; i < 8; i++)
        {
            data.ch[i] = ADS.channelData[i];
        }
        xSemaphoreGive(adsMutex);
        acquiredSamples++;

        if (xQueueSend(outputQueue, &data, 0) != pdPASS)
        {
            droppedOutputSamples++;
        }
#if ENABLE_SD_OUTPUT
        if (xQueueSend(sdQueue, &data, 0) != pdPASS)
        {
            droppedSdSamples++;
        }
#endif
#if ENABLE_BLE_OUTPUT
        {
            // Rolling 3-sample window for median spike rejection.
            // Every raw ADS sample is pushed into the window so the median
            // always reflects the 3 most recent conversions at 500 SPS (~6 ms).
            // A BLE-radio-induced SPI glitch (single-sample outlier) is always
            // the extreme value in a 3-element sorted set — median() discards it.
            static ADSData bleRawWin[3];       // ring buffer, newest = win[2]
            static uint8_t bleRawWinCount = 0; // 0..3; clamped to 3
            static unsigned int bleAcqDecimator = 0;

            if (!bleClientConnected || !deviceConfig.bleStreamEnabled)
            {
                bleAcqDecimator = 0;
                bleRawWinCount = 0; // flush stale window on disconnect
            }
            else
            {
                // Always shift window forward with the new raw sample.
                if (bleRawWinCount < 3)
                {
                    bleRawWin[bleRawWinCount] = data;
                    bleRawWinCount++;
                }
                else
                {
                    bleRawWin[0] = bleRawWin[1];
                    bleRawWin[1] = bleRawWin[2];
                    bleRawWin[2] = data;
                }

                if (++bleAcqDecimator >= (unsigned)deviceConfig.bleDecimation)
                {
                    bleAcqDecimator = 0;
                    if (bleQueue != NULL)
                    {
                        // Build the output sample: timestamp/sampleNum from the
                        // latest raw reading; channel values from the 3-sample median.
                        ADSData outData = data;
                        if (bleRawWinCount >= 3)
                        {
                            for (int ch = 0; ch < 8; ch++)
                            {
                                outData.ch[ch] = median3(
                                    bleRawWin[0].ch[ch],
                                    bleRawWin[1].ch[ch],
                                    bleRawWin[2].ch[ch]);
                            }
                        }

                        // Prefer fresh data: evict oldest if queue is full.
                        if (uxQueueSpacesAvailable(bleQueue) == 0)
                        {
                            ADSData discarded;
                            xQueueReceive(bleQueue, &discarded, 0);
                            bleDroppedSamples++;
                        }
                        xQueueSend(bleQueue, &outData, 0);
                    }
                }
            }
        }
#endif
    }
}