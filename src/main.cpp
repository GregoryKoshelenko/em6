// Lesson 60 (module 6.1): homework 2.3 (three LEDs with different periods + activity report)
// rewritten with FreeRTOS: every LED is its own task, created with xTaskCreatePinnedToCore.
// Superloop version: branch hw22/superloop (PR #7).
//
// What changes compared to the superloop:
//  - no Blinker::timeUntilNext() / "who is next" scheduling - the FreeRTOS scheduler does it;
//  - each task sleeps in vTaskDelayUntil() (Blocked state), so the CPU is free between toggles;
//  - the report is a 4th task; tasks share counters through a critical section (portMUX).
#include <Arduino.h>

struct Config {
    static constexpr uint8_t  LED_PINS[3]      = {2, 21, 19};
    static constexpr uint32_t LED_PERIODS_MS[3] = {200, 500, 1000};
    static constexpr uint32_t REPORT_EVERY_MS  = 5000;
    static constexpr float    NORMAL_MW        = 240.0f;   // CPU running (estimate, as in hw 2.3)
    static constexpr float    SLEEP_MW         = 0.8f;     // CPU could sleep (light sleep estimate)
    static constexpr uint32_t STACK_BYTES      = 4096;   // ESP-IDF counts stack in bytes
    static constexpr BaseType_t APP_CORE       = 1;        // Arduino core; core 0 runs Wi-Fi/system
};
constexpr uint8_t  Config::LED_PINS[3];
constexpr uint32_t Config::LED_PERIODS_MS[3];

// ---------------- shared statistics ----------------
static portMUX_TYPE statsMux   = portMUX_INITIALIZER_UNLOCKED;
static uint64_t     activeUs   = 0;           // time spent doing work in the LED tasks
static uint32_t     toggles[3] = {};

// ---------------- LED task ----------------
struct BlinkParams {
    uint8_t  index;
    uint8_t  pin;
    uint32_t periodMs;
};
static BlinkParams params[3];

static void blinkTask(void* arg) {
    const BlinkParams& p = *static_cast<BlinkParams*>(arg);
    pinMode(p.pin, OUTPUT);
    bool on = false;
    TickType_t wake = xTaskGetTickCount();
    const TickType_t half = pdMS_TO_TICKS(p.periodMs / 2);   // toggle twice per period

    for (;;) {
        vTaskDelayUntil(&wake, half);         // Blocked until the exact next moment, no drift
        const int64_t t0 = esp_timer_get_time();
        on = !on;
        digitalWrite(p.pin, on ? HIGH : LOW);
        const int64_t dt = esp_timer_get_time() - t0;
        portENTER_CRITICAL(&statsMux);
        activeUs += dt;
        ++toggles[p.index];
        portEXIT_CRITICAL(&statsMux);
    }
}

// ---------------- report task ----------------
static void reportTask(void*) {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(Config::REPORT_EVERY_MS));
        portENTER_CRITICAL(&statsMux);
        const uint64_t act = activeUs;
        uint32_t t[3]; memcpy(t, toggles, sizeof(t));
        activeUs = 0; memset(toggles, 0, sizeof(toggles));
        portEXIT_CRITICAL(&statsMux);

        const float windowUs    = Config::REPORT_EVERY_MS * 1000.0f;
        const float activeRatio = act / windowUs;
        const float idleRatio   = 1.0f - activeRatio;
        const float power       = activeRatio * Config::NORMAL_MW + idleRatio * Config::SLEEP_MW;

        Serial.println("---------------------");
        Serial.printf("Toggles in %lu ms: LED1 %lu  LED2 %lu  LED3 %lu (expected %lu / %lu / %lu)\n",
                      (unsigned long)Config::REPORT_EVERY_MS, (unsigned long)t[0], (unsigned long)t[1], (unsigned long)t[2],
                      (unsigned long)(2 * Config::REPORT_EVERY_MS / Config::LED_PERIODS_MS[0]),
                      (unsigned long)(2 * Config::REPORT_EVERY_MS / Config::LED_PERIODS_MS[1]),
                      (unsigned long)(2 * Config::REPORT_EVERY_MS / Config::LED_PERIODS_MS[2]));
        Serial.printf("Active: %.3f %%   Idle (tasks Blocked): %.3f %%   ~Power if idle = sleep: %.3f mW\n",
                      activeRatio * 100.0f, idleRatio * 100.0f, power);
        Serial.printf("Free stack (bytes): report %u\n", (unsigned)uxTaskGetStackHighWaterMark(nullptr));
    }
}

void setup() {
    Serial.begin(115200);
    Serial.println("=== Lesson 60: FreeRTOS blink (3 tasks + report task) ===");
    Serial.println("LED1 GPIO2 200 ms | LED2 GPIO21 500 ms | LED3 GPIO19 1000 ms");

    static const char* names[3] = {"led1", "led2", "led3"};
    for (uint8_t i = 0; i < 3; ++i) {
        params[i] = {i, Config::LED_PINS[i], Config::LED_PERIODS_MS[i]};
        // Same priority for all LEDs: none of them must starve the others.
        xTaskCreatePinnedToCore(blinkTask, names[i], Config::STACK_BYTES, &params[i], 2, nullptr, Config::APP_CORE);
    }
    xTaskCreatePinnedToCore(reportTask, "report", Config::STACK_BYTES, nullptr, 1, nullptr, Config::APP_CORE);
}

void loop() {
    vTaskDelete(nullptr);   // loopTask is not needed: all work is in our tasks
}
