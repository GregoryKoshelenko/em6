// Lesson 67 (module 6): mini project "RTOS Data Logger".
// FreeRTOS, 5 tasks:
//   Sensor  - reads BME280 (SPI) and DS1307 (I2C) when Manager asks
//   UART    - receives commands: status, log on, log off, flush (+ erase, dump)
//   Display - draws the latest sample on the SSD1306 (I2C)
//   Manager - system logic: 1 s cycle, decides what to log, Light Sleep
//   Flash   - collects records in a RAM buffer of one flash sector (4096 B)
//             and writes it to the own partition "logdata" only when it is full
// Queue between tasks, Mutex on the shared I2C bus (RTC + OLED).
// In Wokwi the BME280 is a custom chip (bme280.chip.c), Wokwi has no built-in one.
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "esp_partition.h"
#include "esp_sleep.h"
#include "driver/uart.h"

// ---------- settings ----------
#define LOG_PERIOD_MIN     1      // N: one record to flash every N minutes
#define FAST_LOG_DEMO      0      // 1 = one record every second (only to fill flash quickly in the simulator)
#define USE_LIGHT_SLEEP    1      // 0 = plain vTaskDelay instead of Light Sleep
#define AWAKE_AFTER_UART_MS 10000 // stay awake after UART activity so a whole command can be typed

#if FAST_LOG_DEMO
#define LOG_PERIOD_S 1UL
#else
#define LOG_PERIOD_S (LOG_PERIOD_MIN * 60UL)
#endif

struct Config {
    // I2C
    static constexpr uint8_t  SDA_PIN   = 8;
    static constexpr uint8_t  SCL_PIN   = 9;
    static constexpr uint32_t I2C_HZ    = 400000;
    static constexpr uint8_t  OLED_ADDR = 0x3C;
    static constexpr uint8_t  RTC_ADDR  = 0x68;
    // SPI (BME280)
    static constexpr uint8_t  SPI_SCK   = 12;
    static constexpr uint8_t  SPI_MOSI  = 11;   // -> BME280 SDI
    static constexpr uint8_t  SPI_MISO  = 13;   // <- BME280 SDO
    static constexpr uint8_t  BME_CS    = 10;   // -> BME280 CSB
    static constexpr uint32_t SPI_HZ    = 1000000;
    // Display
    static constexpr uint8_t  WIDTH     = 128;
    static constexpr uint8_t  HEIGHT    = 64;
    // Timing
    static constexpr uint32_t CYCLE_MS  = 1000;  // wake up every second
    // Flash
    static constexpr uint32_t SECTOR    = 4096;
};

// ---------- log ----------
#define LOGI(fmt, ...) Serial.printf("[%8lu][I][app] " fmt "\n", (unsigned long)millis(), ##__VA_ARGS__)
#define LOGE(fmt, ...) Serial.printf("[%8lu][E][app] " fmt "\n", (unsigned long)millis(), ##__VA_ARGS__)

// Types are declared before any function (the .ino preprocessor puts prototypes above the first function).
struct DateTime {
    uint8_t  sec, min, hour;
    uint8_t  day, month;
    uint16_t year;
};

struct Climate {
    float tempC;
    float humidity;     // %RH
    float pressureHpa;
    bool  valid;
};

struct Bme280Calib {
    uint16_t T1; int16_t T2, T3;
    uint16_t P1; int16_t P2, P3, P4, P5, P6, P7, P8, P9;
    uint8_t  H1; int16_t H2; uint8_t H3; int16_t H4, H5; int8_t H6;
};

// One sample: Sensor -> Manager -> Display.
struct Sample {
    DateTime time;
    uint32_t epoch;     // seconds since 1970-01-01 (from the DS1307)
    Climate  climate;
    bool     rtcOk;
};

// Binary log record in flash: 10 bytes, little endian, no padding.
struct __attribute__((packed)) LogRecord {
    uint32_t timestamp;   // DS1307 time, unix seconds
    int16_t  temp100;     // °C x 100
    uint16_t hum100;      // %RH x 100
    uint16_t pressMmHg;   // mm Hg
};

enum class FlashOp : uint8_t { Record, Flush, Erase, Dump };
struct FlashMsg {
    FlashOp   op;
    LogRecord rec;
};

enum class Cmd : uint8_t { Status, LogOn, LogOff, Flush, Erase, Dump };

// What the display shows besides the sample.
struct DisplayMsg {
    Sample   s;
    bool     logging;
    bool     flashFull;
    uint16_t sectorsUsed, sectorsTotal;
    uint16_t bufRecords;
};

static Adafruit_SSD1306 oled(Config::WIDTH, Config::HEIGHT, &Wire, -1);

// ======================= BME280 over SPI =======================
// SPI frame: CS low -> address byte (bit 7: 1 = read, 0 = write) -> data -> CS high.
class Bme280 {
public:
    static constexpr uint8_t REG_ID = 0xD0, REG_RESET = 0xE0, REG_CTRL_HUM = 0xF2,
                             REG_CTRL_MEAS = 0xF4, REG_CONFIG = 0xF5, REG_DATA = 0xF7,
                             REG_CALIB_TP = 0x88, REG_CALIB_H = 0xE1, CHIP_ID = 0x60;

    void readRegs(uint8_t reg, uint8_t* buf, size_t len) {
        SPI.beginTransaction(SETTINGS);
        digitalWrite(Config::BME_CS, LOW);
        SPI.transfer(reg | 0x80);                       // read
        for (size_t i = 0; i < len; ++i) buf[i] = SPI.transfer(0x00);
        digitalWrite(Config::BME_CS, HIGH);
        SPI.endTransaction();
    }

    void writeReg(uint8_t reg, uint8_t value) {
        SPI.beginTransaction(SETTINGS);
        digitalWrite(Config::BME_CS, LOW);
        SPI.transfer(reg & 0x7F);                       // write
        SPI.transfer(value);
        digitalWrite(Config::BME_CS, HIGH);
        SPI.endTransaction();
    }

    uint16_t u16(const uint8_t* b) { return b[0] | (b[1] << 8); }   // little endian
    int16_t  s16(const uint8_t* b) { return (int16_t)u16(b); }

    bool init() {
        pinMode(Config::BME_CS, OUTPUT);
        digitalWrite(Config::BME_CS, HIGH);
        SPI.begin(Config::SPI_SCK, Config::SPI_MISO, Config::SPI_MOSI, Config::BME_CS);

        uint8_t id = 0;
        readRegs(REG_ID, &id, 1);
        if (id != CHIP_ID) { LOGE("BME280 not found: id 0x%02X (expected 0x60)", id); return false; }

        uint8_t b[26];
        readRegs(REG_CALIB_TP, b, 26);
        cal.T1 = u16(b + 0);  cal.T2 = s16(b + 2);  cal.T3 = s16(b + 4);
        cal.P1 = u16(b + 6);  cal.P2 = s16(b + 8);  cal.P3 = s16(b + 10); cal.P4 = s16(b + 12);
        cal.P5 = s16(b + 14); cal.P6 = s16(b + 16); cal.P7 = s16(b + 18); cal.P8 = s16(b + 20);
        cal.P9 = s16(b + 22); cal.H1 = b[25];
        readRegs(REG_CALIB_H, b, 7);
        cal.H2 = s16(b + 0);  cal.H3 = b[2];
        cal.H4 = (int16_t)((b[3] << 4) | (b[4] & 0x0F));
        cal.H5 = (int16_t)((b[5] << 4) | (b[4] >> 4));
        cal.H6 = (int8_t)b[6];

        writeReg(REG_CTRL_HUM, 0x01);     // humidity x1 (must be written before ctrl_meas)
        writeReg(REG_CTRL_MEAS, 0x27);    // temp x1, press x1, normal mode
        writeReg(REG_CONFIG, 0xA0);       // standby 1000 ms, filter off
        LOGI("BME280 found on SPI, id 0x%02X", id);
        return true;
    }

    // Datasheet section 8.1 (double precision compensation).
    Climate read() {
        uint8_t d[8];
        readRegs(REG_DATA, d, 8);                       // one burst: press, temp, hum
        const int32_t adcP = (d[0] << 12) | (d[1] << 4) | (d[2] >> 4);
        const int32_t adcT = (d[3] << 12) | (d[4] << 4) | (d[5] >> 4);
        const int32_t adcH = (d[6] << 8) | d[7];

        double v1 = (adcT / 16384.0 - cal.T1 / 1024.0) * cal.T2;
        double v2 = (adcT / 131072.0 - cal.T1 / 8192.0) * (adcT / 131072.0 - cal.T1 / 8192.0) * cal.T3;
        const double tFine = v1 + v2;
        const double t = tFine / 5120.0;

        v1 = tFine / 2.0 - 64000.0;
        v2 = v1 * v1 * cal.P6 / 32768.0;
        v2 = v2 + v1 * cal.P5 * 2.0;
        v2 = v2 / 4.0 + cal.P4 * 65536.0;
        v1 = (cal.P3 * v1 * v1 / 524288.0 + cal.P2 * v1) / 524288.0;
        v1 = (1.0 + v1 / 32768.0) * cal.P1;
        double p = 0;
        if (v1 != 0.0) {
            p = 1048576.0 - adcP;
            p = (p - v2 / 4096.0) * 6250.0 / v1;
            const double w1 = cal.P9 * p * p / 2147483648.0;
            const double w2 = p * cal.P8 / 32768.0;
            p = p + (w1 + w2 + cal.P7) / 16.0;
        }

        double h = tFine - 76800.0;
        h = (adcH - (cal.H4 * 64.0 + cal.H5 / 16384.0 * h)) *
            (cal.H2 / 65536.0 * (1.0 + cal.H6 / 67108864.0 * h * (1.0 + cal.H3 / 67108864.0 * h)));
        h = h * (1.0 - cal.H1 * h / 524288.0);
        h = h > 100.0 ? 100.0 : (h < 0.0 ? 0.0 : h);

        Climate c;
        c.tempC = t; c.humidity = h; c.pressureHpa = p / 100.0;
        c.valid = (adcT != 0x80000) && t > -40.5 && t < 85.5 && c.pressureHpa > 290 && c.pressureHpa < 1110;
        return c;
    }
private:
    const SPISettings SETTINGS{Config::SPI_HZ, MSBFIRST, SPI_MODE0};
    Bme280Calib cal{};
};

// ======================= DS1307 (I2C, BCD registers) =======================
static uint8_t bcdToDec(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
static uint8_t decToBcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }

static bool rtcRead(DateTime& t, bool& halted) {
    Wire.beginTransmission(Config::RTC_ADDR);
    Wire.write(0x00);
    if (Wire.endTransmission(false) != 0) return false;   // repeated START
    if (Wire.requestFrom(Config::RTC_ADDR, uint8_t(7)) != 7) return false;
    const uint8_t s = Wire.read();
    halted  = s & 0x80;
    t.sec   = bcdToDec(s & 0x7F);
    t.min   = bcdToDec(Wire.read() & 0x7F);
    t.hour  = bcdToDec(Wire.read() & 0x3F);
    Wire.read();
    t.day   = bcdToDec(Wire.read() & 0x3F);
    t.month = bcdToDec(Wire.read() & 0x1F);
    t.year  = 2000 + bcdToDec(Wire.read());
    return t.sec < 60 && t.min < 60 && t.hour < 24 && t.day >= 1 && t.day <= 31
        && t.month >= 1 && t.month <= 12;
}

static bool rtcWrite(const DateTime& t) {
    Wire.beginTransmission(Config::RTC_ADDR);
    Wire.write(0x00);
    Wire.write(decToBcd(t.sec) & 0x7F);
    Wire.write(decToBcd(t.min));
    Wire.write(decToBcd(t.hour));
    Wire.write(1);
    Wire.write(decToBcd(t.day));
    Wire.write(decToBcd(t.month));
    Wire.write(decToBcd(t.year % 100));
    return Wire.endTransmission() == 0;
}

static DateTime compileTime() {
    static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
    const char* d = __DATE__;
    const char* tm = __TIME__;
    DateTime t{};
    char mon[4] = { d[0], d[1], d[2], 0 };
    t.month = (strstr(months, mon) - months) / 3 + 1;
    t.day   = atoi(d + 4);
    t.year  = atoi(d + 7);
    t.hour  = atoi(tm);
    t.min   = atoi(tm + 3);
    t.sec   = atoi(tm + 6);
    return t;
}

static uint8_t dayOfWeek(uint16_t y, uint8_t m, uint8_t d) {
    static const uint8_t k[] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    if (m < 3) y -= 1;
    return (y + y / 4 - y / 100 + y / 400 + k[m - 1] + d) % 7;
}

// Days since 1970-01-01 (H. Hinnant's days_from_civil).
static uint32_t toEpoch(const DateTime& t) {
    int y = t.year;
    const unsigned m = t.month, d = t.day;
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    const int32_t days = era * 146097 + (int32_t)doe - 719468;
    return (uint32_t)days * 86400UL + t.hour * 3600UL + t.min * 60UL + t.sec;
}

// ======================= RTOS objects =======================
static SemaphoreHandle_t i2cMutex;   // RTC and OLED share one I2C bus
static QueueHandle_t sampleQ;        // Sensor  -> Manager   (Sample)
static QueueHandle_t displayQ;       // Manager -> Display   (DisplayMsg, length 1, overwrite)
static QueueHandle_t flashQ;         // Manager -> Flash     (FlashMsg)
static QueueHandle_t cmdQ;           // UART    -> Manager   (Cmd)
static TaskHandle_t sensorTask, managerTask;

static volatile uint32_t awakeUntilMs = 0;   // UART keeps the chip awake until this time
static volatile bool flashBusy = false;

// Flash state, owned by the Flash task (others only read it).
static const esp_partition_t* logPart = nullptr;
static volatile uint32_t writeOffset = 0;    // next free sector in the partition
static volatile uint16_t bufCount = 0;       // records waiting in RAM
static volatile bool flashFull = false;

static constexpr uint16_t REC_PER_SECTOR = Config::SECTOR / sizeof(LogRecord);   // 409

// ======================= Sensor task =======================
static void sensorTaskFn(void*) {
    static Bme280 bme;
    bool bmeOk = bme.init();
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);          // Manager says "read now"
        Sample s{};
        if (!bmeOk) bmeOk = bme.init();
        if (bmeOk) s.climate = bme.read();

        bool halted = false;
        xSemaphoreTake(i2cMutex, portMAX_DELAY);
        s.rtcOk = rtcRead(s.time, halted) && !halted;
        xSemaphoreGive(i2cMutex);
        if (s.rtcOk) s.epoch = toEpoch(s.time);

        xQueueSend(sampleQ, &s, 0);
    }
}

// ======================= UART task =======================
static void uartTaskFn(void*) {
    char line[32];
    size_t len = 0;
    for (;;) {
        while (Serial.available()) {
            awakeUntilMs = millis() + AWAKE_AFTER_UART_MS;
            const char ch = Serial.read();
            if (ch == '\r' || ch == '\n') {
                if (!len) continue;
                line[len] = '\0';
                len = 0;
                Cmd c;
                if      (!strcmp(line, "status"))  c = Cmd::Status;
                else if (!strcmp(line, "log on"))  c = Cmd::LogOn;
                else if (!strcmp(line, "log off")) c = Cmd::LogOff;
                else if (!strcmp(line, "flush"))   c = Cmd::Flush;
                else if (!strcmp(line, "erase"))   c = Cmd::Erase;
                else if (!strcmp(line, "dump"))    c = Cmd::Dump;
                else { LOGE("unknown command '%s' (status, log on, log off, flush, erase, dump)", line); continue; }
                xQueueSend(cmdQ, &c, 0);
            } else if (len < sizeof(line) - 1 && ch >= ' ') {
                line[len++] = ch;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ======================= Display task =======================
static const char* const DAYS[] = { "Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat" };

static void draw(const DisplayMsg& m) {
    char buf[28];
    const DateTime& t = m.s.time;
    oled.clearDisplay();
    oled.setTextSize(1);

    if (m.s.rtcOk) {
        snprintf(buf, sizeof(buf), "%s %02u.%02u.%04u", DAYS[dayOfWeek(t.year, t.month, t.day)], t.day, t.month, t.year);
        oled.setCursor(0, 0);
        oled.print(buf);
        snprintf(buf, sizeof(buf), "%02u:%02u", t.hour, t.min);
        oled.setTextSize(2);
        oled.setCursor(0, 10);
        oled.print(buf);
        snprintf(buf, sizeof(buf), ":%02u", t.sec);
        oled.setTextSize(1);
        oled.setCursor(60, 17);
        oled.print(buf);
    } else {
        oled.setCursor(0, 0);
        oled.print("RTC error");
    }

    oled.setTextSize(1);
    const Climate& c = m.s.climate;
    if (c.valid) {
        snprintf(buf, sizeof(buf), "T %.1fC  RH %.0f%%", c.tempC, c.humidity);
        oled.setCursor(0, 28);
        oled.print(buf);
        snprintf(buf, sizeof(buf), "P %.0f mmHg", c.pressureHpa * 100.0f / 133.322f);
        oled.setCursor(0, 38);
        oled.print(buf);
    } else {
        oled.setCursor(0, 28);
        oled.print("BME280: no data");
    }

    oled.drawFastHLine(0, 50, Config::WIDTH, SSD1306_WHITE);
    oled.setCursor(0, 55);
    if (m.flashFull) {
        oled.print("FLASH FULL: log off");
    } else {
        snprintf(buf, sizeof(buf), "LOG %s %u/%u +%u", m.logging ? "ON " : "OFF",
                 m.sectorsUsed, m.sectorsTotal, m.bufRecords);
        oled.print(buf);
    }
    oled.display();
}

static void displayTaskFn(void*) {
    DisplayMsg m;
    for (;;) {
        xQueueReceive(displayQ, &m, portMAX_DELAY);
        xSemaphoreTake(i2cMutex, portMAX_DELAY);
        draw(m);
        xSemaphoreGive(i2cMutex);
        xTaskNotifyGive(managerTask);                     // "screen is updated"
    }
}

// ======================= Flash writer task =======================
static void writeSector(const uint8_t* buf) {
    esp_partition_erase_range(logPart, writeOffset, Config::SECTOR);
    const esp_err_t err = esp_partition_write(logPart, writeOffset, buf, Config::SECTOR);
    if (err != ESP_OK) LOGE("flash write error %d at 0x%05lX", err, (unsigned long)writeOffset);
    else LOGI("flash: sector %lu written (offset 0x%05lX)", (unsigned long)(writeOffset / Config::SECTOR),
              (unsigned long)writeOffset);
    writeOffset += Config::SECTOR;
    if (writeOffset >= logPart->size) {
        flashFull = true;
        LOGE("FLASH FULL: partition 'logdata' is full, logging stopped (command 'erase' clears it)");
    }
}

static void printRecord(const LogRecord& r) {
    const uint32_t s = r.timestamp % 86400;
    Serial.printf("  ts=%lu (%02lu:%02lu:%02lu)  T=%.2fC  RH=%.2f%%  P=%u mmHg\n", (unsigned long)r.timestamp,
                  (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60), (unsigned long)(s % 60),
                  r.temp100 / 100.0, r.hum100 / 100.0, r.pressMmHg);
}

static void dumpLog(const uint8_t* ram) {
    LogRecord r;
    uint32_t n = 0;
    Serial.println("dump: flash");
    for (uint32_t off = 0; off < writeOffset; off += Config::SECTOR) {
        for (uint16_t i = 0; i < REC_PER_SECTOR; ++i) {
            esp_partition_read(logPart, off + i * sizeof(LogRecord), &r, sizeof(r));
            if (r.timestamp == 0xFFFFFFFF) break;          // rest of a flushed sector is empty
            printRecord(r);
            ++n;
        }
    }
    Serial.println("dump: RAM buffer");
    for (uint16_t i = 0; i < bufCount; ++i) {
        memcpy(&r, ram + i * sizeof(LogRecord), sizeof(r));
        printRecord(r);
    }
    Serial.printf("dump: %lu records in flash, %u in RAM buffer\n", (unsigned long)n, bufCount);
}

static void flashTaskFn(void*) {
    static uint8_t buf[Config::SECTOR];                    // exactly one flash sector
    memset(buf, 0xFF, sizeof(buf));

    // No metadata in flash: the first erased sector is where writing continues.
    uint32_t first4 = 0;
    writeOffset = logPart->size;
    for (uint32_t off = 0; off < logPart->size; off += Config::SECTOR) {
        esp_partition_read(logPart, off, &first4, 4);
        if (first4 == 0xFFFFFFFF) { writeOffset = off; break; }
    }
    flashFull = writeOffset >= logPart->size;
    LOGI("flash: partition 'logdata' at 0x%06lX, %lu KB, %lu sectors used, %u records per sector",
         (unsigned long)logPart->address, (unsigned long)(logPart->size / 1024),
         (unsigned long)(writeOffset / Config::SECTOR), REC_PER_SECTOR);

    FlashMsg m;
    for (;;) {
        xQueueReceive(flashQ, &m, portMAX_DELAY);
        flashBusy = true;
        switch (m.op) {
        case FlashOp::Record:
            if (flashFull) break;
            memcpy(buf + bufCount * sizeof(LogRecord), &m.rec, sizeof(LogRecord));
            bufCount = bufCount + 1;
            if (bufCount >= REC_PER_SECTOR) {              // buffer full -> one sector to flash
                writeSector(buf);
                memset(buf, 0xFF, sizeof(buf));
                bufCount = 0;
            }
            break;
        case FlashOp::Flush:
            if (flashFull)          LOGE("flush: flash is full");
            else if (!bufCount)     LOGI("flush: RAM buffer is empty");
            else {
                LOGI("flush: %u records -> flash", bufCount);
                writeSector(buf);                          // rest of the sector stays 0xFF
                memset(buf, 0xFF, sizeof(buf));
                bufCount = 0;
            }
            break;
        case FlashOp::Erase:
            esp_partition_erase_range(logPart, 0, logPart->size);
            writeOffset = 0;
            flashFull = false;
            memset(buf, 0xFF, sizeof(buf));
            bufCount = 0;
            LOGI("erase: partition 'logdata' erased");
            break;
        case FlashOp::Dump:
            dumpLog(buf);
            break;
        }
        flashBusy = false;
    }
}

// ======================= Manager task =======================
static void managerTaskFn(void*) {
    bool logging = true;
    bool fullReported = false;
    uint32_t lastLogEpoch = 0, wakeups = 0;
    Sample s{};

    for (;;) {
        const uint32_t t0 = millis();

        // 1. Commands from UART.
        Cmd c;
        while (xQueueReceive(cmdQ, &c, 0) == pdTRUE) {
            FlashMsg fm{};
            switch (c) {
            case Cmd::LogOn:
                if (flashFull) LOGE("log on: flash is full, use 'erase' first");
                else { logging = true; LOGI("log on: one record every %lu s", LOG_PERIOD_S); }
                break;
            case Cmd::LogOff: logging = false; LOGI("log off"); break;
            case Cmd::Flush:  fm.op = FlashOp::Flush; xQueueSend(flashQ, &fm, portMAX_DELAY); break;
            case Cmd::Erase:  fm.op = FlashOp::Erase; xQueueSend(flashQ, &fm, portMAX_DELAY); break;
            case Cmd::Dump:   fm.op = FlashOp::Dump;  xQueueSend(flashQ, &fm, portMAX_DELAY); break;
            case Cmd::Status:
                LOGI("status: logging %s, period %lu s, flash %lu/%lu sectors%s, RAM buffer %u/%u records, "
                     "wakeups %lu, free heap %lu B",
                     logging ? "ON" : "OFF", LOG_PERIOD_S, (unsigned long)(writeOffset / Config::SECTOR),
                     (unsigned long)(logPart->size / Config::SECTOR), flashFull ? " (FULL)" : "",
                     bufCount, REC_PER_SECTOR, (unsigned long)wakeups, (unsigned long)ESP.getFreeHeap());
                LOGI("status: free stack (bytes) manager %u, sensor %u", (unsigned)uxTaskGetStackHighWaterMark(nullptr),
                     (unsigned)uxTaskGetStackHighWaterMark(sensorTask));
                if (s.climate.valid)
                    LOGI("status: last %02u:%02u:%02u T=%.2fC RH=%.2f%% P=%.1f mmHg", s.time.hour, s.time.min,
                         s.time.sec, s.climate.tempC, s.climate.humidity, s.climate.pressureHpa * 100.0f / 133.322f);
                break;
            }
        }

        // 2. Read the sensors.
        xTaskNotifyGive(sensorTask);
        if (xQueueReceive(sampleQ, &s, pdMS_TO_TICKS(300)) != pdTRUE) { LOGE("no sample from Sensor task"); s = Sample{}; }
        if (!s.rtcOk) LOGE("RTC (DS1307, 0x68) read failed");

        // 3. Log to flash every LOG_PERIOD_S seconds of RTC time.
        if (flashFull) {
            logging = false;
            if (!fullReported) { LOGE("FLASH FULL: logging stopped"); fullReported = true; }
        } else {
            fullReported = false;                          // flash was erased: report the next "full" again
        }
        if (logging && s.rtcOk && s.climate.valid && s.epoch - lastLogEpoch >= LOG_PERIOD_S) {
            lastLogEpoch = s.epoch;
            FlashMsg fm{};
            fm.op = FlashOp::Record;
            fm.rec.timestamp = s.epoch;
            fm.rec.temp100   = (int16_t)lroundf(s.climate.tempC * 100.0f);
            fm.rec.hum100    = (uint16_t)lroundf(s.climate.humidity * 100.0f);
            fm.rec.pressMmHg = (uint16_t)lroundf(s.climate.pressureHpa * 100.0f / 133.322f);
            xQueueSend(flashQ, &fm, portMAX_DELAY);
        }

        // 4. Update the display and wait until it is done.
        DisplayMsg dm{ s, logging, flashFull, (uint16_t)(writeOffset / Config::SECTOR),
                       (uint16_t)(logPart->size / Config::SECTOR), bufCount };
        xQueueOverwrite(displayQ, &dm);
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(300));

        // 5. Sleep until the next second. Flash work must be finished first.
        while (uxQueueMessagesWaiting(flashQ) || flashBusy) vTaskDelay(pdMS_TO_TICKS(5));
        const uint32_t spent = millis() - t0;
        const uint32_t rest = spent < Config::CYCLE_MS ? Config::CYCLE_MS - spent : 1;
#if USE_LIGHT_SLEEP
        if ((int32_t)(millis() - awakeUntilMs) >= 0) {     // nobody is typing a command
            Serial.flush();                                // let the UART send everything first
            // Hold the I2C bus for the whole sleep: no task may be in the middle of a transfer
            // when the clocks stop, and no task may use the bus before it is started again.
            xSemaphoreTake(i2cMutex, portMAX_DELAY);
            esp_sleep_enable_timer_wakeup((uint64_t)rest * 1000ULL);
            esp_light_sleep_start();
            ++wakeups;
            // I2C and SPI controllers do not survive Light Sleep (seen in Wokwi): start both again.
            Wire.end();
            Wire.begin(Config::SDA_PIN, Config::SCL_PIN, Config::I2C_HZ);
            SPI.end();
            SPI.begin(Config::SPI_SCK, Config::SPI_MISO, Config::SPI_MOSI, Config::BME_CS);
            xSemaphoreGive(i2cMutex);
            if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_UART)
                awakeUntilMs = millis() + AWAKE_AFTER_UART_MS;   // the waking byte is lost, so stay awake
            continue;
        }
#endif
        vTaskDelay(pdMS_TO_TICKS(rest));
    }
}

// ======================= setup =======================
void setup() {
    Serial.begin(115200);
    Wire.begin(Config::SDA_PIN, Config::SCL_PIN, Config::I2C_HZ);
    if (!oled.begin(SSD1306_SWITCHCAPVCC, Config::OLED_ADDR)) LOGE("SSD1306 not found at 0x3C");
    oled.setTextColor(SSD1306_WHITE);

    DateTime t;
    bool halted = false;
    if (!rtcRead(t, halted) || halted) {
        LOGI("RTC stopped or invalid -> set from build time");
        rtcWrite(compileTime());
    }

    logPart = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x40, "logdata");
    if (!logPart) {
        LOGE("partition 'logdata' not found: check partitions.csv");
        oled.clearDisplay(); oled.setCursor(0, 0); oled.print("no 'logdata' partition"); oled.display();
        for (;;) delay(1000);
    }

    // Wake from Light Sleep on UART RX too (the first bytes are used for waking and are lost).
    uart_set_wakeup_threshold(UART_NUM_0, 3);
    esp_sleep_enable_uart_wakeup(UART_NUM_0);

    i2cMutex = xSemaphoreCreateMutex();
    sampleQ  = xQueueCreate(1, sizeof(Sample));
    displayQ = xQueueCreate(1, sizeof(DisplayMsg));
    flashQ   = xQueueCreate(8, sizeof(FlashMsg));
    cmdQ     = xQueueCreate(4, sizeof(Cmd));

    xTaskCreate(flashTaskFn,   "flash",   8192, nullptr, 3, nullptr);
    xTaskCreate(sensorTaskFn,  "sensor",  8192, nullptr, 3, &sensorTask);
    xTaskCreate(displayTaskFn, "display", 8192, nullptr, 2, nullptr);
    xTaskCreate(uartTaskFn,    "uart",    8192, nullptr, 2, nullptr);
    xTaskCreate(managerTaskFn, "manager", 8192, nullptr, 4, &managerTask);
    LOGI("RTOS Data Logger started: 5 tasks, log every %lu s, Light Sleep %s", LOG_PERIOD_S,
         USE_LIGHT_SLEEP ? "on" : "off");
    LOGI("commands: status | log on | log off | flush | erase | dump");
}

void loop() {
    vTaskDelete(nullptr);   // all work is done in the tasks above
}
