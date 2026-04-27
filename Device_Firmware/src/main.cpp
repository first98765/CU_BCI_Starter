#include "bci_starter.h"

void setup()
{
  Serial.begin(1000000);
  delay(1000);
  Serial.println("\n\n[INFO] Starting BCI system...");

  initDeviceConfig();

  // Start init ADS1299
  initADS();
  // Start Init Bluetooth
  initBluetooth();

  // Re-issue ADS streaming commands after BT init.
  // BLE/Bluetooth initialization may disturb SPI timing or ADS state.
  ADS.RDATAC();
  ADS.START();

#if ENABLE_SD_OUTPUT
  // WARNING: SD card uses HSPI with GPIO19 (MISO) and GPIO23 (MOSI) which are
  // also used by ADS1299 on VSPI. Enabling SD will break ADS SPI reads unless
  // SD pins are remapped to non-conflicting GPIOs in define.h.
  initSDCard();
#endif

  // Start Init FreeRTOS
  setupFreeRTOS();

  Serial.println("[INFO] Setup complete. FreeRTOS running.");
}

void loop()
{
  // All work done in FreeRTOS tasks
}
