#include <Arduino.h>
#include "ESPADS1299.h"
#include "SDCard.h"
#include "define.h"
#if ENABLE_BLUETOOTH_OUTPUT
#include "BluetoothSerial.h"
extern BluetoothSerial SerialBT;
#endif

extern ESPADS1299 ADS; // ADS1299 instance

void initDeviceConfig();

void initADS();

void initBluetooth();

void writeSD(void *parameter);

void setupFreeRTOS();

void readADSTask(void *parameter);

void writeSerial(void *parameter);

#if ENABLE_BLE_OUTPUT
void writeBLE(void *parameter);
#endif