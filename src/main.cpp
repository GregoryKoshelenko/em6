// Lesson 58 (flexible slot): Wi-Fi + MQTT sensor node.
// BME280 (SPI, from lesson 43) -> publish T / RH / P to broker.hivemq.com every second:
//   EMB1/gkoshelenko/temp, EMB1/gkoshelenko/hum, EMB1/gkoshelenko/pres
// Subscribe to EMB1/# (optional part): every student found in the topics is remembered,
// the KY-040 encoder chooses whose telemetry is shown on the SSD1306, all received
// messages are printed to the console.
// MQTT client: ESP-IDF esp-mqtt (mqtt_client.h), Wi-Fi: Arduino WiFi.
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "mqtt_client.h"

#define WIFI_SSID        "Wokwi-GUEST"          // Wokwi's virtual access point; set your own on real hardware
#define WIFI_PASS        ""
#define MQTT_BROKER_URI  "mqtt://broker.hivemq.com"
#define MQTT_GROUP       "EMB1"
#define MQTT_NAME        "gkoshelenko"
#define MQTT_PUB_TOPIC_TEMP  MQTT_GROUP "/" MQTT_NAME "/temp"
#define MQTT_PUB_TOPIC_HUM   MQTT_GROUP "/" MQTT_NAME "/hum"
#define MQTT_PUB_TOPIC_PRES  MQTT_GROUP "/" MQTT_NAME "/pres"
#define MQTT_SUB_TOPIC       MQTT_GROUP "/#"

struct Config {
    // I2C (OLED)
    static constexpr uint8_t  SDA_PIN   = 8;
    static constexpr uint8_t  SCL_PIN   = 9;
    static constexpr uint32_t I2C_HZ    = 400000;
    static constexpr uint8_t  OLED_ADDR = 0x3C;
    // SPI (BME280)
    static constexpr uint8_t  SPI_SCK   = 12;
    static constexpr uint8_t  SPI_MOSI  = 11;   // -> BME280 SDI
    static constexpr uint8_t  SPI_MISO  = 13;   // <- BME280 SDO
    static constexpr uint8_t  BME_CS    = 10;   // -> BME280 CSB
    static constexpr uint32_t SPI_HZ    = 1000000;
    // Encoder KY-040
    static constexpr uint8_t  ENC_CLK   = 4;
    static constexpr uint8_t  ENC_DT    = 5;
    static constexpr uint8_t  ENC_SW    = 6;
    // Display
    static constexpr uint8_t  WIDTH     = 128;
    static constexpr uint8_t  HEIGHT    = 64;
    // Timing
    static constexpr uint32_t PUBLISH_MS = 1000;   // ">= 1 time per second"
    static constexpr uint32_t SCREEN_MS  = 250;
};

#define LOGI(fmt, ...) Serial.printf("[%8lu][I][app] " fmt "\n", (unsigned long)millis(), ##__VA_ARGS__)
#define LOGE(fmt, ...) Serial.printf("[%8lu][E][app] " fmt "\n", (unsigned long)millis(), ##__VA_ARGS__)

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

// ======================= telemetry of all students =======================
struct Node {
    char  name[24];
    float temp = NAN, hum = NAN, pres = NAN;
    uint32_t lastMs = 0;
};
static constexpr uint8_t MAX_NODES = 24;
static Node nodes[MAX_NODES];
static uint8_t nodeCount = 0;
static SemaphoreHandle_t nodesMutex;            // MQTT task writes, loop() reads

// "EMB1/<name>/.../<field>" -> name + field. Returns false for other topics.
static bool parseTopic(const char* topic, int len, char* name, size_t nameSize, char* field, size_t fieldSize) {
    const int groupLen = strlen(MQTT_GROUP);
    if (len <= groupLen + 1 || strncmp(topic, MQTT_GROUP "/", groupLen + 1) != 0) return false;
    const char* p = topic + groupLen + 1;
    const char* end = topic + len;
    const char* slash = (const char*)memchr(p, '/', end - p);
    if (!slash || slash == p) return false;
    const char* last = slash;
    for (const char* q = slash; q < end; ++q) if (*q == '/') last = q;
    snprintf(name, nameSize, "%.*s", (int)(slash - p), p);
    snprintf(field, fieldSize, "%.*s", (int)(end - last - 1), last + 1);
    return true;
}

static void storeValue(const char* name, const char* field, float v) {
    xSemaphoreTake(nodesMutex, portMAX_DELAY);
    int idx = -1;
    for (uint8_t i = 0; i < nodeCount; ++i) if (strcmp(nodes[i].name, name) == 0) { idx = i; break; }
    if (idx < 0 && nodeCount < MAX_NODES) {
        idx = nodeCount++;
        snprintf(nodes[idx].name, sizeof(nodes[idx].name), "%s", name);
    }
    if (idx >= 0) {
        Node& n = nodes[idx];
        if      (strcmp(field, "temp") == 0) n.temp = v;
        else if (strcmp(field, "hum")  == 0) n.hum  = v;
        else if (strcmp(field, "pres") == 0) n.pres = v;
        n.lastMs = millis();
    }
    xSemaphoreGive(nodesMutex);
}

// ======================= MQTT =======================
static esp_mqtt_client_handle_t mqtt = nullptr;
static volatile bool mqttConnected = false;

static void mqttEvent(void*, esp_event_base_t, int32_t id, void* data) {
    auto* e = static_cast<esp_mqtt_event_handle_t>(data);
    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
        mqttConnected = true;
        esp_mqtt_client_subscribe(mqtt, MQTT_SUB_TOPIC, 0);
        LOGI("MQTT connected to %s, subscribed to %s", MQTT_BROKER_URI, MQTT_SUB_TOPIC);
        break;
    case MQTT_EVENT_DISCONNECTED:
        mqttConnected = false;
        LOGE("MQTT disconnected (the client reconnects by itself)");
        break;
    case MQTT_EVENT_DATA: {
        char name[24], field[16], payload[24];
        snprintf(payload, sizeof(payload), "%.*s", e->data_len, e->data);
        Serial.printf("rx %.*s = %s\n", e->topic_len, e->topic, payload);
        if (parseTopic(e->topic, e->topic_len, name, sizeof(name), field, sizeof(field))) {
            char* endp = nullptr;
            const float v = strtof(payload, &endp);
            if (endp != payload) storeValue(name, field, v);
        }
        break;
    }
    case MQTT_EVENT_ERROR:
        LOGE("MQTT error");
        break;
    default:
        break;
    }
}

static void mqttStart() {
    esp_mqtt_client_config_t cfg = {};
    cfg.broker.address.uri = MQTT_BROKER_URI;
    static char clientId[32];
    snprintf(clientId, sizeof(clientId), "em6-%s-%04X", MQTT_NAME, (unsigned)(ESP.getEfuseMac() & 0xFFFF));
    cfg.credentials.client_id = clientId;
    mqtt = esp_mqtt_client_init(&cfg);
    esp_mqtt_client_register_event(mqtt, MQTT_EVENT_ANY, mqttEvent, nullptr);
    esp_mqtt_client_start(mqtt);
}

static void publish(const char* topic, float v, uint8_t decimals) {
    char buf[16];
    snprintf(buf, sizeof(buf), "%.*f", decimals, v);
    esp_mqtt_client_publish(mqtt, topic, buf, 0, 0, 0);
}

// ======================= encoder (choose whose data to show) =======================
static volatile int8_t encSteps = 0;
static void IRAM_ATTR encIsr() {
    // One step per CLK falling edge; DT tells the direction.
    encSteps += digitalRead(Config::ENC_DT) ? 1 : -1;
}

static Bme280 bme;
static bool bmeOk = false;
static uint8_t shown = 0;

static void drawScreen() {
    Node n{};
    uint8_t count;
    xSemaphoreTake(nodesMutex, portMAX_DELAY);
    count = nodeCount;
    if (count) { if (shown >= count) shown = 0; n = nodes[shown]; }
    xSemaphoreGive(nodesMutex);

    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    oled.setCursor(0, 0);
    oled.printf("%s  %s", MQTT_GROUP, WiFi.isConnected() ? (mqttConnected ? "MQTT ok" : "MQTT ...") : "WiFi ...");
    if (count) {
        oled.setCursor(104, 0);
        oled.printf("%u/%u", shown + 1, count);
        // Size 2 = 12 px per char: up to 10 chars fit in 128 px, longer names use size 1.
        oled.setTextSize(strlen(n.name) <= 10 ? 2 : 1);
        oled.setCursor(0, strlen(n.name) <= 10 ? 14 : 20);
        oled.print(n.name[0] ? n.name : "?");
        oled.setTextSize(1);
        oled.setCursor(0, 40);
        char t[10], p[10], h[10];
        if (isnan(n.temp)) strcpy(t, "--"); else snprintf(t, sizeof(t), "%.1f", n.temp);
        if (isnan(n.pres)) strcpy(p, "--"); else snprintf(p, sizeof(p), "%.0f", n.pres);
        if (isnan(n.hum))  strcpy(h, "--"); else snprintf(h, sizeof(h), "%.0f%%", n.hum);
        oled.printf("T%s  P%s  H%s", t, p, h);
        oled.setCursor(0, 54);
        oled.printf("%lus ago  rotate: next", (unsigned long)((millis() - n.lastMs) / 1000));
    } else {
        oled.setCursor(0, 24);
        oled.print("waiting for EMB1/#");
    }
    oled.display();
}

void setup() {
    Serial.begin(115200);
    nodesMutex = xSemaphoreCreateMutex();

    Wire.begin(Config::SDA_PIN, Config::SCL_PIN, Config::I2C_HZ);
    if (!oled.begin(SSD1306_SWITCHCAPVCC, Config::OLED_ADDR)) LOGE("SSD1306 not found");
    oled.clearDisplay(); oled.display();

    bmeOk = bme.init();

    pinMode(Config::ENC_CLK, INPUT_PULLUP);
    pinMode(Config::ENC_DT, INPUT_PULLUP);
    pinMode(Config::ENC_SW, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(Config::ENC_CLK), encIsr, FALLING);

    LOGI("Wi-Fi: connecting to %s", WIFI_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS, 6);
    const uint32_t t0 = millis();
    while (!WiFi.isConnected() && millis() - t0 < 15000) { delay(100); drawScreen(); }
    if (WiFi.isConnected()) LOGI("Wi-Fi connected, IP %s", WiFi.localIP().toString().c_str());
    else                    LOGE("Wi-Fi not connected yet, will keep trying");

    mqttStart();
    LOGI("publishing every %lu ms to %s/{temp,hum,pres}", (unsigned long)Config::PUBLISH_MS, MQTT_GROUP "/" MQTT_NAME);
}

void loop() {
    static uint32_t lastPub = 0, lastScreen = 0, lastWifiTry = 0;
    static bool wifiWasUp = false;
    const uint32_t now = millis();

    // Wi-Fi watchdog: retry every 10 s; esp-mqtt reconnects to the broker by itself.
    const bool wifiUp = WiFi.isConnected();
    if (wifiUp != wifiWasUp) {
        wifiWasUp = wifiUp;
        if (wifiUp) LOGI("Wi-Fi connected, IP %s", WiFi.localIP().toString().c_str());
        else        LOGE("Wi-Fi lost");
    }
    if (!wifiUp && now - lastWifiTry >= 10000) {
        lastWifiTry = now;
        LOGI("Wi-Fi: retry");
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASS, 6);
    }

    if (now - lastPub >= Config::PUBLISH_MS) {
        lastPub = now;
        if (bmeOk && mqttConnected) {
            const Climate c = bme.read();
            if (c.valid) {
                const float mmHg = c.pressureHpa * 100.0f / 133.322f;
                publish(MQTT_PUB_TOPIC_TEMP, c.tempC, 2);
                publish(MQTT_PUB_TOPIC_HUM, c.humidity, 1);
                publish(MQTT_PUB_TOPIC_PRES, mmHg, 1);
                LOGI("tx T=%.2f C  RH=%.1f %%  P=%.1f mmHg", c.tempC, c.humidity, mmHg);
            }
        }
    }

    const int8_t steps = encSteps;
    if (steps) {
        encSteps = 0;
        xSemaphoreTake(nodesMutex, portMAX_DELAY);
        const uint8_t count = nodeCount;
        xSemaphoreGive(nodesMutex);
        if (count) {
            shown = (uint8_t)(((int)shown + steps % count + count) % count);
            LOGI("display -> %u/%u %s", shown + 1, count, nodes[shown].name);
        }
        lastScreen = 0;
    }

    if (now - lastScreen >= Config::SCREEN_MS) { lastScreen = now; drawScreen(); }
    delay(5);
}
