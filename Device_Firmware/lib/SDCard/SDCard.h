#ifndef SDCARD_H
#define SDCARD_H

#include <Arduino.h>
#include "../BCIStarter/define.h"

void initSDCard();
bool appendFile(const char *message);
String generateFilename();

#endif // SDCARD_H