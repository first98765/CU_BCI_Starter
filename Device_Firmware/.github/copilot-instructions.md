# BCI EEG Signal Acquisition System - Development Guide

## Project Overview

This is a Brain-Computer Interface (BCI) system that acquires EEG signals from an ADS1299 analog-to-digital converter (ADC) via SPI on an ESP32 microcontroller. The system uses FreeRTOS for concurrent task management, running one task for data acquisition and another for output streaming.

## Architecture & Data Flow

### Core Components

- **ADS1299**: 8-channel EEG acquisition IC, communicates via SPI at 2MHz, 250 SPS sample rate
- **ESP32**: Main processor with dual-core architecture
  - Core 0: Data acquisition task (`readADSTask`)
  - Core 1: Output transmission task (`writeSerial`)
- **Output Channels**: Serial (115200/1000000 baud), Bluetooth (configurable name), SD Card (optional)

### Data Pipeline

```
ADS1299 (DRDY pin LOW) → readADSTask (Core 0)
  ↓ (via SPI updateChannelData)
data.ch[0-7], timestamp
  ↓ (xQueueSend to dataQueue)
writeSerial Task (Core 1)
  ↓
Serial/Bluetooth/SD (based on config flags)
```

The queue decouples acquisition from output, allowing independent timing control.

## Configuration Flags

All output options are controlled via compile-time flags in [../lib/BCIStarter/define.h](../lib/BCIStarter/define.h):

```cpp
#define ENABLE_SERIAL_OUTPUT 1        // Serial@1000000 baud (checked first)
#define ENABLE_BLUETOOTH_OUTPUT 1     // Bluetooth Classic (only if client connected)
#define ENABLE_SD_OUTPUT 0            // SDCard (not yet fully implemented)
#define BLUETOOTH_DEVICE_NAME "ESP32-BCI"
```

**Important**: These are preprocessor directives, so changing them requires rebuilding. To toggle at runtime, modify `writeSerial()` function to check global variables instead.

## Critical Files & Their Responsibilities

| File                                                                   | Purpose               | Key Functions                                                     |
| ---------------------------------------------------------------------- | --------------------- | ----------------------------------------------------------------- |
| [../src/main.cpp](../src/main.cpp)                                     | Entry point           | `setup()` - initializes ADS, Bluetooth, FreeRTOS                  |
| [../lib/BCIStarter/bcI_starter.cpp](../lib/BCIStarter/bcI_starter.cpp) | Core logic            | `readADSTask()` - acquires data; `writeSerial()` - streams output |
| [../lib/BCIStarter/bci_starter.h](../lib/BCIStarter/bci_starter.h)     | API declarations      | Function prototypes, Bluetooth extern                             |
| [../lib/BCIStarter/define.h](../lib/BCIStarter/define.h)               | **Configuration hub** | Pin definitions, feature flags                                    |
| [../lib/ESPADS1299/ESPADS1299.cpp](../lib/ESPADS1299/ESPADS1299.cpp)   | Hardware abstraction  | SPI transactions, register configuration                          |

## Key Patterns & Conventions

### 1. Output Control Pattern

The `writeSerial()` task uses conditional compilation:

```cpp
#if ENABLE_SERIAL_OUTPUT
    Serial.println(line);
#endif

#if ENABLE_BLUETOOTH_OUTPUT
    if (SerialBT.hasClient())  // Only transmit when BT client connected
        SerialBT.println(line);
#endif
```

Always check `hasClient()` before Bluetooth transmission to avoid blocking.

### 2. Data Structure

```cpp
typedef struct {
    unsigned long timestamp;  // millis() at acquisition
    int ch[8];               // 8 channels, 24-bit ADC → 32-bit int
} ADSData;
```

All EEG data moves through the queue using this structure.

### 3. FreeRTOS Task Creation

```cpp
xTaskCreatePinnedToCore(
    readADSTask,    // function pointer
    "ReadADS",      // debug name
    4096,           // stack size (words)
    NULL,           // parameters
    1,              // priority
    NULL,           // task handle
    0               // core affinity (0 = Core 0)
);
```

Core 0 (acquisition) has lower stack (4KB); Core 1 (output) has higher (8KB) due to String operations.

## Build & Configuration

### PlatformIO Setup

```ini
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
monitor_speed = 1000000
lib_deps =
    BluetoothSerial  # ESP32 built-in library
```

### To Enable/Disable Features

1. **Serial Output Only**: In `define.h`, set `ENABLE_BLUETOOTH_OUTPUT 0`
2. **Bluetooth Only**: Set `ENABLE_SERIAL_OUTPUT 0`
3. **Both Active**: Ensure both flags = 1 (will output to both simultaneously)

### Build Command

```bash
platformio run -e esp32dev
```

## Common Modifications

### Adding a Third Output Channel

Modify `writeSerial()` to add a new conditional block:

```cpp
#if ENABLE_MY_OUTPUT
    if (/* connection check */)
        MyOutput.send(line);
#endif
```

Add flag to `define.h`: `#define ENABLE_MY_OUTPUT 0`

### Changing Sample Rate

Edit `initADS()` in `bcI_starter.cpp`:

```cpp
ADS.WREG(CONFIG1, 0b11010101);  // Bits 5-3 control sample rate
// 0b111 = 250 SPS (current)
// 0b110 = 500 SPS
// 0b101 = 1 kSPS (requires more power)
```

### Adjusting Bluetooth Name

In `define.h`:

```cpp
#define BLUETOOTH_DEVICE_NAME "MyBCI-System"
```

## Debugging Tips

### Serial Monitor

```bash
platformio device monitor -b 1000000
```

Shows `[INFO]` and `[ERROR]` prefixed messages during startup.

### Data Validation

- Expected format: `timestamp,ch0,ch1,...,ch7`
- ADS1299 outputs 24-bit signed: range ±8,388,608 (stored as int32)
- Check DRDY pin (GPIO 4) toggling at 250 Hz

### Bluetooth Troubleshooting

- Device appears as "ESP32-BCI" in Bluetooth settings
- Serial app must initiate connection first
- `hasClient()` returns false until app connects; data buffered in queue until then

## Testing Workflow

1. **Compile**: `platformio run`
2. **Upload**: `platformio run -t upload`
3. **Monitor Serial**: Watch for `[INFO] Bluetooth initialized: ESP32-BCI`
4. **Test Serial**: Verify data stream on Serial Monitor
5. **Test Bluetooth**: Connect with mobile BT serial app, watch data appear
6. **Scope Check**: Probe DRDY (GPIO 4) for 250 Hz square wave when data flows

## Future Enhancements

- [ ] Runtime config via Bluetooth commands (e.g., "ENABLE_SD=1")
- [ ] Circular buffer for SD writes (currently commented out)
- [ ] Multi-gain per-channel configuration
- [ ] Firmware OTA update via Bluetooth
- [ ] Rate limiting for Bluetooth to avoid congestion

## Performance Notes

- **Queue Size**: 100 samples at 250 SPS ≈ 400ms buffer
- **Core 0 (Acq)**: ~2-3ms per cycle; minimal blocking on DRDY poll
- **Core 1 (Output)**: ~5-8ms per cycle; Serial faster than BT, BT blocks on full buffer

At 250 SPS, no data loss expected. Monitor `uxTaskGetStackHighWaterMark()` if adding heavy processing.
