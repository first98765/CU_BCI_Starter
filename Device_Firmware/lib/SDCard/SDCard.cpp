#include "SDCard.h"
#include <Arduino.h>
#include "FS.h"
#include "SD.h"
#include "SPI.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

SPIClass spiSD(HSPI);
File dataFile;
String currentFilename;

static SemaphoreHandle_t sdMutex = NULL;
static bool sdMounted = false;
static bool sdAppendErrorReported = false;

void initSDCard()
{
    if (sdMutex == NULL)
    {
        sdMutex = xSemaphoreCreateMutex();
    }

    spiSD.begin(SD_CLK, SD_MISO, SD_MOSI, SD_CS);
    if (!SD.begin(SD_CS, spiSD))
    {
        Serial.println("[WARN] SD Card mount failed! Releasing SPI pins.");
        spiSD.end(); // Release shared MISO/MOSI so ADS1299 SPI is not blocked
        sdMounted = false;
        return;
    }
    else
    {
        Serial.println("SD Card initialized.");

        // Generate new file name
        currentFilename = generateFilename();

        // Mutex protect
        if (xSemaphoreTake(sdMutex, portMAX_DELAY))
        {
            dataFile = SD.open(currentFilename, FILE_WRITE);
            if (dataFile)
            {
                dataFile.println("time_ms,ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8");
                dataFile.close();
                Serial.println("Logging to " + currentFilename);
                sdMounted = true;
                sdAppendErrorReported = false;
            }
            else
            {
                Serial.println("Failed to create new file!");
                sdMounted = false;
            }
            xSemaphoreGive(sdMutex);
        }
    }
}

bool appendFile(const char *message)
{
    bool ok = false;
    if (sdMutex == NULL || !sdMounted)
        return false;

    if (xSemaphoreTake(sdMutex, portMAX_DELAY))
    {
        File f = SD.open(currentFilename, FILE_APPEND);
        if (!f)
        {
            if (!sdAppendErrorReported)
            {
                Serial.println("Failed to open file for appending");
                sdAppendErrorReported = true;
            }
        }
        else
        {
            f.print(message);
            f.flush();
            f.close();
            ok = true;
            sdAppendErrorReported = false;
        }
        xSemaphoreGive(sdMutex);
    }
    return ok;
}

String generateFilename()
{
    int index = 0;
    String name;
    do
    {
        name = "/eeg_log" + String(index) + ".csv";
        index++;
    } while (SD.exists(name));
    return name;
}