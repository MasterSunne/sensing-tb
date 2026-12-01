/**
 * @file tb.cpp
 * @brief Cookstove Data Acquisition (DAQ) Firmware - 2 Hz State Machine
 *
 * Hardware Architecture:
 *  1. Adafruit Temp/Humidity Sensor (AHT20)                        -> I2C Bus
 *  2. Analog CO Sensor (ULPSM-CO 968-001) -> 16-bit ADC (ADS1115)  -> Shared I2C Bus
 *  3. Particulate Matter Sensor (PM2008M - M)                      -> Hardware UART
 *  4. Dual-Channel Thermocouple Daughter Board                     -> SPI (MAX31856)
 *     - Channel 1: Firebox Temperature
 *     - Channel 2: Water Pot Temperature
 *  5. Host PC / Gateway                                            -> USB Serial (JSONL Stream)
 *   
 ** AI was used to create the initial template for this document
 */

/*
TO-DO:
Testing plan:
    Connect the sensors one at a time to the Arduino, then test them

- BitBang SPI for Thermocouple board
- Pull data from Thermocouple board
- Collect data from  ADC
- Connect CO sensor to ADC and read values
- Set up UART for PM2.5, successfully pull data

*/

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>

// Sensor Libraries (Install via PlatformIO / Arduino Library Manager)
#include <Adafruit_ADS1X15.h>    // 16-bit I2C ADC (ADS1115)
#include <Adafruit_MAX31856.h>   // Thermocouple-to-Digital Daughter Board


// ============================================================================
// 1. PIN & HARDWARE CONFIGURATION MACROS
// ============================================================================

// --- Shared I2C Bus (Temp/Humidity Sensor + 16-bit CO ADC) ---
#define PIN_I2C_SDA             21
#define PIN_I2C_SCL             22
#define I2C_CLOCK_HZ            100000UL  // 100 kHz standard mode for bus reliability

// I2C Device Addresses
#define ADDR_TEMP_HUM_SENSOR    0x38      // Default Adafruit AHT20 address
#define ADDR_CO_ADC_16BIT       0x48      // Default ADS1115 address (ADDR pin to GND)
#define CO_ADC_CHANNEL          0         // ADS1115 analog input channel (AIN0)

// --- UART Bus (PM2.5 Sensor) ---
#define PM25_UART_BAUD          9600    // 9600 for the PM2008M-M
#define PM25_SERIAL_PORT        Serial1 // Hardware UART instance
#define PM2008_WARMUP_MS        8000UL

// --- SPI Bus (Thermocouple Daughter Board) ---
#define SOFT_SPI_SCK             48
#define SOFT_SPI_MISO            46     // SDO
#define SOFT_SPI_MOSI            47     // SDI

// Chip Select (CS) Pins for SPI Peripherals
#define PIN_TC_FIREBOX_CS       5         // Thermocouple 1: Firebox temp CS
#define PIN_TC_WATER_CS         4         // Thermocouple 2: Water temp CS

// Set only the sensor under test to 1 and the others to 0 to exclude disabled
// sensors from initialization and acquisition.
#define TEMP_HUM_TEST_ENABLE    0
#define CO_TEST_ENABLE          0
#define PM25_TEST_ENABLE        1
#define TC_FIREBOX_TEST_ENABLE  0
#define TC_WATER_TEST_ENABLE    0

// --- Acquisition Timing & Data Output ---
#define USB_SERIAL_BAUD         115200    // Baud rate for Python serial readout
#define SAMPLE_RATE_HZ          2         // Target acquisition frequency (2 Hz)
#define SAMPLE_PERIOD_MS        (1000UL / SAMPLE_RATE_HZ) // 500 ms per cycle
#define JSONL_FILE_PATH         "/cookstove_daq.jsonl"


// ============================================================================
// 2. STATE MACHINE & DATA STRUCTURES
// ============================================================================

/**
 * @brief Acquisition state machine states.
 * Each sensor state reads one peripheral and appends its JSON fields to the
 * active JSONL record before transitioning to the next state.
 */
enum DaqState {
    STATE_IDLE_WAIT = 0,            // Wait for next 500 ms (2 Hz) sample tick
    STATE_OPEN_JSON_RECORD,         // Write opening '{' + timestamp
    STATE_READ_SAVE_TEMP_HUM,       // Read I2C Temp/Humidity -> save to JSONL
    STATE_READ_SAVE_CO_ADC,         // Read I2C 16-bit CO ADC -> save to JSONL
    STATE_READ_SAVE_PM25,           // Read UART PM2.5 sensor -> save to JSONL
    STATE_READ_SAVE_THERMOCOUPLES,  // Read Firebox & Water TCs -> save to JSONL
    STATE_FINALIZE_RECORD           // Close '}\n' and stream over USB Serial
};

// Global state tracker and timing variables
static DaqState currentState = STATE_IDLE_WAIT;
static unsigned long lastSampleTickMs = 0;

// Hardware driver instances
Adafruit_ADS1115 ads1115;
Adafruit_MAX31856 tcFirebox(PIN_TC_FIREBOX_CS, SOFT_SPI_MOSI, SOFT_SPI_MISO, SOFT_SPI_SCK);
Adafruit_MAX31856 tcWater(PIN_TC_WATER_CS, SOFT_SPI_MOSI, SOFT_SPI_MISO, SOFT_SPI_SCK);

// USB buffer for the active JSONL line
char usbJsonBuffer[512];
size_t usbBufferIdx = 0;

struct Pm2008Reading {
    uint32_t pm1;
    uint32_t pm25;
    uint32_t pm10;
    uint8_t alarm;
};

static uint32_t pm2008StartupMs = 0;

enum Pm2008ReadCode : uint8_t {
    PM2008_READ_OK,
    PM2008_NO_DATA,
    PM2008_NO_FRAME_HEADER,
    PM2008_BAD_HEADER,
    PM2008_INCOMPLETE_FRAME,
    PM2008_BAD_CHECKSUM,
    PM2008_OUT_OF_RANGE
};

uint32_t pm2008Be32(const uint8_t* data) {
    return ((uint32_t)data[0] << 24) |
           ((uint32_t)data[1] << 16) |
           ((uint32_t)data[2] << 8) |
           (uint32_t)data[3];
}

const char* pm2008ReadCodeText(Pm2008ReadCode code) {
    switch (code) {
        case PM2008_NO_DATA: return "no UART data";
        case PM2008_NO_FRAME_HEADER: return "no frame header";
        case PM2008_BAD_HEADER: return "unexpected frame header";
        case PM2008_INCOMPLETE_FRAME: return "incomplete frame";
        case PM2008_BAD_CHECKSUM: return "checksum mismatch";
        case PM2008_OUT_OF_RANGE: return "concentration out of range";
        default: return "unknown";
    }
}

void printPm2008Hex(const uint8_t* bytes, size_t length) {
    for (size_t i = 0; i < length; i++) {
        if (i > 0) {
            Serial.print(' ');
        }
        if (bytes[i] < 0x10) {
            Serial.print('0');
        }
        Serial.print(bytes[i], HEX);
    }
}

Pm2008ReadCode pm2008Read(Pm2008Reading& reading, uint16_t& bytesRead,
                          uint8_t* rxDump, size_t rxDumpCapacity,
                          size_t& rxDumpLength) {
    uint8_t frame[56];
    size_t frameIdx = 0;
    bool sawStartByte = false;
    bool checksumFailed = false;
    bool valueOutOfRange = false;

    const uint32_t start = millis();
    bytesRead = 0;
    rxDumpLength = 0;
    while (millis() - start < 180) {
        if (!PM25_SERIAL_PORT.available()) {
            delay(1);
            continue;
        }

        const uint8_t byte = PM25_SERIAL_PORT.read();
        bytesRead++;
        if (rxDumpLength < rxDumpCapacity) {
            rxDump[rxDumpLength++] = byte;
        }

        if (frameIdx == 0) {
            if (byte == 0x16) {
                frame[0] = byte;
                frameIdx = 1;
                sawStartByte = true;
            }
            continue;
        }

        frame[frameIdx++] = byte;

        if (frameIdx == 2 && frame[1] != 0x35) {
            frameIdx = frame[1] == 0x16 ? 1 : 0;
            if (frameIdx == 1) {
                frame[0] = 0x16;
                sawStartByte = true;
            }
            continue;
        }
        if (frameIdx == 3 && frame[2] != 0x0B) {
            frameIdx = byte == 0x16 ? 1 : 0;
            if (frameIdx == 1) {
                frame[0] = 0x16;
                sawStartByte = true;
            }
            continue;
        }

        if (frameIdx < sizeof(frame)) {
            continue;
        }

        uint16_t checksumSum = 0;
        for (size_t i = 0; i < sizeof(frame) - 1; i++) {
            checksumSum = (checksumSum + frame[i]) & 0xFF;
        }
        const uint8_t expectedCs = (uint8_t)(0x100 - checksumSum);
        const bool checksumValid = (frame[sizeof(frame) - 1] == expectedCs);

        frameIdx = 0;
        if (!checksumValid) {
            checksumFailed = true;
            continue;
        }

        reading.pm1 = pm2008Be32(&frame[3]);
        reading.pm25 = pm2008Be32(&frame[7]);
        reading.pm10 = pm2008Be32(&frame[11]);
        reading.alarm = frame[51];
        if (reading.pm1 <= 5000 && reading.pm25 <= 5000 &&
            reading.pm10 <= 5000) {
            return PM2008_READ_OK;
        }
        valueOutOfRange = true;
    }

    if (valueOutOfRange) {
        return PM2008_OUT_OF_RANGE;
    }
    if (checksumFailed) {
        return PM2008_BAD_CHECKSUM;
    }
    if (frameIdx > 0) {
        return PM2008_INCOMPLETE_FRAME;
    }
    if (sawStartByte) {
        return PM2008_BAD_HEADER;
    }
    return bytesRead == 0 ? PM2008_NO_DATA : PM2008_NO_FRAME_HEADER;
}

bool aht20ReadStatus(uint8_t& status) {
    Wire.clearWireTimeoutFlag();
    if (Wire.requestFrom((uint8_t)ADDR_TEMP_HUM_SENSOR, (uint8_t)1) != 1 ||
        Wire.getWireTimeoutFlag()) {
        return false;
    }
    const int value = Wire.read();
    if (value < 0) {
        return false;
    }
    status = (uint8_t)value;
    return true;
}

bool aht20WaitReady(uint8_t& status, uint8_t& failureStage) {
    const uint32_t start = millis();
    bool statusReadFailed = false;
    do {
        if (!aht20ReadStatus(status)) {
            statusReadFailed = true;
            delay(10);
            continue;
        }
        if ((status & 0x80) == 0) {
            return true;
        }
        delay(10);
    } while (millis() - start < 200);
    failureStage = statusReadFailed ? 2 : 3;
    return false;
}

bool initializeAht20() {
    delay(20);

    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(ADDR_TEMP_HUM_SENSOR);
    Wire.write((uint8_t)0xBA);
    if (Wire.endTransmission() != 0 || Wire.getWireTimeoutFlag()) {
        return false;
    }
    delay(20);

    uint8_t status = 0;
    uint8_t failureStage = 0;
    if (!aht20WaitReady(status, failureStage)) {
        return false;
    }

    if ((status & 0x08) == 0) {
        const uint8_t calibrate[] = {0xE1, 0x08, 0x00};
        Wire.clearWireTimeoutFlag();
        Wire.beginTransmission(ADDR_TEMP_HUM_SENSOR);
        Wire.write(calibrate, sizeof(calibrate));
        if (Wire.endTransmission() != 0 || Wire.getWireTimeoutFlag() ||
            !aht20WaitReady(status, failureStage)) {
            return false;
        }
    }
    return (status & 0x08) != 0;
}

bool readAht20(float& temperatureC, float& humidityPct, uint8_t& failureStage) {
    failureStage = 0;
    const uint8_t trigger[] = {0xAC, 0x33, 0x00};
    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(ADDR_TEMP_HUM_SENSOR);
    Wire.write(trigger, sizeof(trigger));
    if (Wire.endTransmission() != 0 || Wire.getWireTimeoutFlag()) {
        failureStage = 1;
        return false;
    }

    delay(80);
    uint8_t status = 0;
    if (!aht20WaitReady(status, failureStage)) {
        return false;
    }

    uint8_t data[6];
    Wire.clearWireTimeoutFlag();
    if (Wire.requestFrom((uint8_t)ADDR_TEMP_HUM_SENSOR, (uint8_t)sizeof(data)) != sizeof(data) ||
        Wire.getWireTimeoutFlag()) {
        failureStage = 4;
        return false;
    }
    for (uint8_t i = 0; i < sizeof(data); i++) {
        const int value = Wire.read();
        if (value < 0) {
            failureStage = 4;
            return false;
        }
        data[i] = (uint8_t)value;
    }

    const uint32_t rawHumidity =
        ((uint32_t)data[1] << 16 | (uint32_t)data[2] << 8 | data[3]) >> 4;
    const uint32_t rawTemperature =
        ((uint32_t)(data[3] & 0x0F) << 16) |
        ((uint32_t)data[4] << 8) |
        data[5];

    humidityPct = (float)rawHumidity * 100.0f / 0x100000;
    temperatureC = (float)rawTemperature * 200.0f / 0x100000 - 50.0f;
    return true;
}


// ============================================================================
// 3. JSONL FORMATTING & OUTPUT HELPERS
// ============================================================================

/**
 * @brief Appends raw text to the USB JSONL buffer.
 */
void writeJsonChunk(const char* text) {
    size_t len = strlen(text);
    if (usbBufferIdx + len < sizeof(usbJsonBuffer) - 1) {
        memcpy(&usbJsonBuffer[usbBufferIdx], text, len);
        usbBufferIdx += len;
        usbJsonBuffer[usbBufferIdx] = '\0';
    }
}

/**
 * @brief Formats and saves a floating-point sensor field (or "null" on sensor error).
 */
void saveJsonFloatField(const char* key, float value, uint8_t decimals, bool isValid, bool leadingComma = true) {
    char chunk[64];
    char valStr[24];

    if (isValid && !isnan(value) && !isinf(value)) {
        dtostrf(value, 1, decimals, valStr);
    } else {
        strcpy(valStr, "null");
    }

    snprintf(chunk, sizeof(chunk), "%s\"%s\":%s", leadingComma ? "," : "", key, valStr);
    writeJsonChunk(chunk);
}

/**
 * @brief Formats and saves a signed integer sensor field (or "null" on sensor error).
 */
void saveJsonIntField(const char* key, int32_t value, bool isValid, bool leadingComma = true) {
    char chunk[64];
    if (isValid) {
        snprintf(chunk, sizeof(chunk), "%s\"%s\":%ld", leadingComma ? "," : "", key, (long)value);
    } else {
        snprintf(chunk, sizeof(chunk), "%s\"%s\":null", leadingComma ? "," : "", key);
    }
    writeJsonChunk(chunk);
}


// ============================================================================
// 4. SENSOR INITIALIZATION
// ============================================================================

void initPeripherals() {
    // Configure pin 53 to stop unexpected interrupts.
    pinMode(53, OUTPUT);

    // 1. Initialize USB Serial for host Python readout
    Serial.begin(USB_SERIAL_BAUD);
    while (!Serial && millis() < 2000) {
        ; // Wait briefly for native USB CDC enumeration
    }

    // 2. Initialize shared I2C bus (Temp/Humidity + 16-bit CO ADC)
    // Using no arguments keeps initialization compatible with all TwoWire implementations.
    Wire.begin();
    Wire.setClock(I2C_CLOCK_HZ);
    Wire.setWireTimeout(25000, true);

#if TEMP_HUM_TEST_ENABLE
    if (!initializeAht20()) {
        Serial.println("{\"status\":\"warn\",\"msg\":\"AHT20 Temp/Hum not detected on I2C\"}");
    }
#endif

    // Configure ADS1115 gain: GAIN_ONE = +/- 4.096V range (0.125 mV per bit)
#if CO_TEST_ENABLE
    ads1115.setGain(GAIN_ONE);
    if (!ads1115.begin(ADDR_CO_ADC_16BIT, &Wire)) {
        Serial.println("{\"status\":\"warn\",\"msg\":\"ADS1115 16-bit ADC not detected on I2C\"}");
    }
#endif

    // 3. Initialize UART for PM2.5 sensor (PM2008M-M)
#if PM25_TEST_ENABLE
    PM25_SERIAL_PORT.begin(PM25_UART_BAUD, SERIAL_8N1);
    pm2008StartupMs = millis();
    delay(100);

    // const uint32_t flushStart = millis();
    // while (PM25_SERIAL_PORT.available() && millis() - flushStart < 100) {
    //     PM25_SERIAL_PORT.read();
    // }

    const uint8_t openMeasurementCommand[] = {
        0x11, 0x03, 0x0C, 0x02, 0x1E, 0xC0
    };
    PM25_SERIAL_PORT.write(openMeasurementCommand, sizeof(openMeasurementCommand));
    PM25_SERIAL_PORT.flush();

    const uint8_t expectedAck[] = {0x16, 0x02, 0x0C, 0x02, 0xDA};
    uint8_t ackBytes[8];
    size_t ackBytesRead = 0;
    size_t ackMatched = 0;
    const uint32_t ackStart = millis();
    while (millis() - ackStart < 100 && ackMatched < sizeof(expectedAck)) {
        if (PM25_SERIAL_PORT.available() == 0) {
            delay(1);
            continue;
        }

        const uint8_t byte = PM25_SERIAL_PORT.read();
        if (ackBytesRead < sizeof(ackBytes)) {
            ackBytes[ackBytesRead++] = byte;
        }
        if (byte == expectedAck[ackMatched]) {
            ackMatched++;
        } else {
            ackMatched = byte == expectedAck[0] ? 1 : 0;
        }
    }

    if (ackMatched == sizeof(expectedAck)) {
        Serial.println("{\"status\":\"info\",\"msg\":\"PM2008 startup ACK received\"}");
    } else {
        Serial.print("{\"status\":\"warn\",\"msg\":\"PM2008 startup ACK missing\",\"rx_hex\":\"");
        printPm2008Hex(ackBytes, ackBytesRead);
        Serial.println("\"}");
    }
#endif

    // 4. Initialize SPI bus for the Thermocouple Daughter Board
#if TC_FIREBOX_TEST_ENABLE || TC_WATER_TEST_ENABLE
    SPI.begin();

    // Ensure all SPI CS lines start HIGH (deselected) before initializing devices
    pinMode(PIN_TC_FIREBOX_CS, OUTPUT);
    digitalWrite(PIN_TC_FIREBOX_CS, HIGH);
    pinMode(PIN_TC_WATER_CS, OUTPUT);
    digitalWrite(PIN_TC_WATER_CS, HIGH);
#endif

#if TC_FIREBOX_TEST_ENABLE
    if (!tcFirebox.begin()) {
        Serial.println("{\"status\":\"warn\",\"msg\":\"Firebox MAX31856 not detected on SPI\"}");
    } else {
        tcFirebox.setThermocoupleType(MAX31856_TCTYPE_K);
        tcFirebox.setConversionMode(MAX31856_CONTINUOUS);
    }
#endif
#if TC_WATER_TEST_ENABLE
    if (!tcWater.begin()) {
        Serial.println("{\"status\":\"warn\",\"msg\":\"Water MAX31856 not detected on SPI\"}");
    } else {
        tcWater.setThermocoupleType(MAX31856_TCTYPE_K);
        tcWater.setConversionMode(MAX31856_CONTINUOUS);
    }
#endif
}


// ============================================================================
// 5. ARDUINO SETUP & MAIN 2 HZ STATE MACHINE LOOP
// ============================================================================

void setup() {
    initPeripherals();
    lastSampleTickMs = millis();
    currentState = STATE_IDLE_WAIT;
}

void loop() {
    switch (currentState) {

        // --------------------------------------------------------------------
        // STATE 0: Pace the loop to exactly 2 Hz (every 500 ms)
        // --------------------------------------------------------------------
        case STATE_IDLE_WAIT: {
            unsigned long now = millis();
            if (now - lastSampleTickMs >= SAMPLE_PERIOD_MS) {
                lastSampleTickMs += SAMPLE_PERIOD_MS;
                currentState = STATE_OPEN_JSON_RECORD;
            }
            break;
        }

        // --------------------------------------------------------------------
        // STATE 1: Begin a new JSONL record with the system timestamp
        // --------------------------------------------------------------------
        case STATE_OPEN_JSON_RECORD: {
            usbBufferIdx = 0;
            usbJsonBuffer[0] = '\0';

            char header[48];
            snprintf(header, sizeof(header), "{\"ts_ms\":%lu", lastSampleTickMs);
            writeJsonChunk(header);

            currentState = STATE_READ_SAVE_TEMP_HUM;
            break;
        }

        // --------------------------------------------------------------------
        // STATE 2: Read Adafruit Temp/Humidity over I2C -> Save to JSONL
        // --------------------------------------------------------------------
        case STATE_READ_SAVE_TEMP_HUM: {
#if TEMP_HUM_TEST_ENABLE
            float ambientTempC = NAN;
            float relativeHumPct = NAN;
            uint8_t failureStage = 0;
            bool readingsValid = readAht20(ambientTempC, relativeHumPct, failureStage);
            static bool ahtReadWarningActive = false;
            if (!readingsValid && !ahtReadWarningActive) {
                char warning[72];
                snprintf(warning, sizeof(warning),
                         "{\"status\":\"warn\",\"msg\":\"AHT20 read failed at stage %u\"}",
                         failureStage);
                Serial.println(warning);
                ahtReadWarningActive = true;
            } else if (readingsValid && ahtReadWarningActive) {
                Serial.println("{\"status\":\"warn\",\"msg\":\"AHT20 I2C reads recovered\"}");
                ahtReadWarningActive = false;
            }

            bool tempValid = readingsValid && !isnan(ambientTempC);
            bool humValid = readingsValid && !isnan(relativeHumPct);

            saveJsonFloatField("amb_temp_c", ambientTempC, 2, tempValid);
            saveJsonFloatField("amb_rh_pct", relativeHumPct, 2, humValid);
#endif

            currentState = STATE_READ_SAVE_CO_ADC;
            break;
        }

        // --------------------------------------------------------------------
        // STATE 3: Read Analog CO Sensor via 16-bit I2C ADC -> Save to JSONL
        // --------------------------------------------------------------------
        case STATE_READ_SAVE_CO_ADC: {
#if CO_TEST_ENABLE
            // Read raw 16-bit signed count and convert to millivolts
            int16_t rawCounts = ads1115.readADC_SingleEnded(CO_ADC_CHANNEL);
            float voltageMv   = ads1115.computeVolts(rawCounts) * 1000.0f;

            // Basic sanity check: disconnected/shorted rail bounds
            bool adcValid = (rawCounts >= -10 && rawCounts <= 32767);

            saveJsonIntField("co_raw", rawCounts, adcValid);
            saveJsonFloatField("co_mv", voltageMv, 3, adcValid);
#endif

            currentState = STATE_READ_SAVE_PM25;
            break;
        }

        // --------------------------------------------------------------------
        // STATE 4: Read PM2.5 Sensor over UART -> Save to JSONL
        // --------------------------------------------------------------------
        case STATE_READ_SAVE_PM25: {
#if PM25_TEST_ENABLE
            static uint8_t pmTickDivider = 0;
            static Pm2008Reading cachedPmData = {0, 0, 0, 0};
            static bool cachedPmValid = false;
            static Pm2008ReadCode lastWarnCode = PM2008_READ_OK;

            const bool warmupComplete =
                (uint32_t)(millis() - pm2008StartupMs) >= PM2008_WARMUP_MS;
            if (warmupComplete && pmTickDivider == 0) {
                // Drain stale bytes before querying
                while (PM25_SERIAL_PORT.available() > 0) {
                    PM25_SERIAL_PORT.read();
                }
                const uint8_t readCommand[] = {0x11, 0x02, 0x0B, 0x07, 0xDB};
                PM25_SERIAL_PORT.write(readCommand, sizeof(readCommand));

                Pm2008Reading pmData = {0, 0, 0, 0};
                uint16_t pmBytesRead = 0;
                uint8_t rxDump[176];
                size_t rxDumpLength = 0;
                const Pm2008ReadCode pmReadCode =
                    pm2008Read(pmData, pmBytesRead, rxDump, sizeof(rxDump),
                               rxDumpLength);
                cachedPmValid = (pmReadCode == PM2008_READ_OK);
                if (cachedPmValid) {
                    cachedPmData = pmData;
                }
                if (!cachedPmValid && pmReadCode != lastWarnCode) {
                    Serial.print("{\"status\":\"warn\",\"msg\":\"PM2008 ");
                    Serial.print(pm2008ReadCodeText(pmReadCode));
                    Serial.print(" (");
                    Serial.print((unsigned int)pmBytesRead);
                    Serial.print(" bytes)\",\"rx_hex\":\"");
                    printPm2008Hex(rxDump, rxDumpLength);
                    Serial.println("\"}");
                    lastWarnCode = pmReadCode;
                } else if (cachedPmValid && lastWarnCode != PM2008_READ_OK) {
                    Serial.println("{\"status\":\"warn\",\"msg\":\"PM2008 UART readings recovered\"}");
                    lastWarnCode = PM2008_READ_OK;
                }
            }
            if (warmupComplete) {
                pmTickDivider = (pmTickDivider + 1) % 2; // Query once every 1,000 ms
            }
            saveJsonIntField("pm1_0_ugm3", (int32_t)cachedPmData.pm1, cachedPmValid);
            saveJsonIntField("pm25_ugm3", (int32_t)cachedPmData.pm25, cachedPmValid);
            saveJsonIntField("pm10_ugm3", (int32_t)cachedPmData.pm10, cachedPmValid);
            saveJsonIntField("pm_alarm", cachedPmData.alarm, cachedPmValid);
#endif

            currentState = STATE_READ_SAVE_THERMOCOUPLES;
            break;
        }

        // --------------------------------------------------------------------
        // STATE 5: Read Firebox & Water Thermocouples -> Save to JSONL
        // --------------------------------------------------------------------
        case STATE_READ_SAVE_THERMOCOUPLES: {
#if TC_FIREBOX_TEST_ENABLE
            double fireboxTempC = tcFirebox.readThermocoupleTemperature();
            bool fireboxValid = tcFirebox.readFault() == 0 &&
                                !isnan(fireboxTempC) && !isinf(fireboxTempC);
            saveJsonFloatField("tc_firebox_c", (float)fireboxTempC, 2, fireboxValid);
#endif

#if TC_WATER_TEST_ENABLE
            double waterTempC = tcWater.readThermocoupleTemperature();
            bool waterValid = tcWater.readFault() == 0 &&
                              !isnan(waterTempC) && !isinf(waterTempC);
            saveJsonFloatField("tc_water_c",   (float)waterTempC,   2, waterValid);
#endif

            currentState = STATE_FINALIZE_RECORD;
            break;
        }

        // --------------------------------------------------------------------
        // STATE 6: Close JSON object and send over USB Serial
        // --------------------------------------------------------------------
        case STATE_FINALIZE_RECORD: {
            writeJsonChunk("}\n");

            // Output the completed JSONL line over Serial USB for the Python script
            Serial.print(usbJsonBuffer);

            currentState = STATE_IDLE_WAIT;
            break;
        }
    }
}
/*
Feature Details:
Valid Single-Line JSONL Output: Each 2 Hz pass produces one complete, self-contained JSON line 
(e.g., {"ts_ms":500,"amb_temp_c":23.41,"amb_rh_pct":41.20,"co_raw":4120,"co_mv":515.000,"pm1_0_ugm3":9,"pm25_ugm3":14,"pm10_ugm3":18,"pm_alarm":0,"tc_firebox_c":412.50,"tc_water_c":68.75}), 
writing each sensor's fields to the file in its dedicated state before advancing.

Fault-Tolerant Null Handling: If a thermocouple disconnects or a bus read fails, 
saveJsonFloatField / saveJsonIntField writes null rather than NaN, 
keeping the .jsonl file and downstream Python JSON parser from breaking mid-test.
*/