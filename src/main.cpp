// Lesson 55 (module 5.6): PID regulator - task 2: "any other closed-loop system".
// System: a heater (PWM power) + temperature sensor (analog, 10 mV/°C).
// In Wokwi the heater is a custom chip (heater.chip.c) with thermal inertia (tau = 5 s)
// and dead time (0.3 s): a first-order-plus-dead-time plant, like a real small heater.
//
//   setpoint --(+)--> PID --> PWM (LEDC, GPIO2) --> heater --> temperature --> ADC (GPIO1)
//              (-)^                                                           |
//                 +---------------------------------------------------------- +
//
// Button (GPIO7): next setpoint 40 -> 60 -> 50 -> 70 °C. After every setpoint change the
// firmware measures the step response: overshoot and settling time (|e| < 1 °C for 3 s).
// Serial commands to tune live: "kp 0.1", "ki 0.02", "kd 0.01", "zn" (Ziegler-Nichols set),
// "manual" (hand-tuned set), "status".
#include <Arduino.h>

struct Config {
    static constexpr uint8_t  PWM_PIN     = 2;      // heater (and LED shows the power)
    static constexpr uint8_t  TEMP_PIN    = 1;      // ADC1_CH0, sensor 10 mV/°C
    static constexpr uint8_t  BTN_PIN     = 7;      // to GND, internal pull-up
    static constexpr uint32_t PWM_HZ      = 1000;
    static constexpr uint8_t  PWM_BITS    = 10;
    static constexpr uint32_t PID_MS      = 100;    // controller period (10 Hz)
    static constexpr uint32_t LOG_MS      = 500;
    static constexpr float    SETPOINTS[4] = {40.0f, 60.0f, 50.0f, 70.0f};
    static constexpr float    BAND_C      = 1.0f;   // "settled" band
    static constexpr uint32_t HOLD_MS     = 3000;   // must stay inside the band this long
};
constexpr float Config::SETPOINTS[4];

// Plant used for tuning (step test of the Wokwi chip): K = 100 °C per 100 % power,
// tau = 5 s, dead time L = 0.3 s.
// Ziegler-Nichols (reaction curve): Kp = 1.2*tau/(K*L) = 0.2, Ti = 2L = 0.6 s, Td = 0.5L = 0.15 s
//   -> Ki = Kp/Ti = 0.333 1/s, Kd = Kp*Td = 0.03 s.  Units: duty (0..1) per °C.
struct Gains { float kp, ki, kd; const char* name; };
static constexpr Gains ZN_GAINS     = {0.200f, 0.333f, 0.030f, "Ziegler-Nichols"};
static constexpr Gains MANUAL_GAINS = {0.080f, 0.040f, 0.010f, "manual"};

// ---------------- PID ----------------
class Pid {
public:
    void setGains(const Gains& g) { g_ = g; }
    const Gains& gains() const { return g_; }
    void reset(float measurement) { integral_ = 0; prevMeas_ = measurement; }

    // Derivative on measurement (no kick when the setpoint jumps),
    // conditional integration (anti-windup: stop integrating while the output is saturated).
    float update(float setpoint, float meas, float dt) {
        const float e = setpoint - meas;
        p_ = g_.kp * e;
        d_ = -g_.kd * (meas - prevMeas_) / dt;
        prevMeas_ = meas;
        const float unsat = p_ + integral_ + d_;
        const bool saturatingUp   = unsat >= 1.0f && e > 0;
        const bool saturatingDown = unsat <= 0.0f && e < 0;
        if (!saturatingUp && !saturatingDown) integral_ += g_.ki * e * dt;
        i_ = integral_;
        const float u = p_ + i_ + d_;
        return u < 0 ? 0 : (u > 1 ? 1 : u);
    }
    float p() const { return p_; }
    float i() const { return i_; }
    float d() const { return d_; }
private:
    Gains g_ = MANUAL_GAINS;
    float integral_ = 0, prevMeas_ = 0, p_ = 0, i_ = 0, d_ = 0;
};

// ---------------- step-response metrics ----------------
struct StepStats {
    float from = 0, to = 0, peak = 0;
    uint32_t startMs = 0, inBandSince = 0;
    bool active = false;

    void start(float fromC, float toC, uint32_t now) {
        from = fromC; to = toC; peak = fromC; startMs = now; inBandSince = 0; active = true;
    }
    void update(float t, uint32_t now) {
        if (!active) return;
        if ((to > from && t > peak) || (to < from && t < peak)) peak = t;
        if (fabsf(t - to) <= Config::BAND_C) {
            if (!inBandSince) inBandSince = now;
            if (now - inBandSince >= Config::HOLD_MS) {
                const float over = (to > from) ? peak - to : to - peak;
                Serial.printf(">>> step %.0f -> %.0f C: overshoot %.2f C (%.1f %%), settled (+-%.0f C) in %.1f s\n",
                              from, to, over > 0 ? over : 0, over > 0 ? over * 100.0f / fabsf(to - from) : 0,
                              Config::BAND_C, (inBandSince - startMs) / 1000.0f);
                active = false;
            }
        } else {
            inBandSince = 0;
        }
    }
};

static Pid pid;
static StepStats stats;
static uint8_t spIdx = 0;
static float setpoint = Config::SETPOINTS[0];
static float tempC = 0, duty = 0;

static float readTempC() {
    uint32_t mv = 0;
    for (int i = 0; i < 8; ++i) mv += analogReadMilliVolts(Config::TEMP_PIN);   // average 8 reads
    return mv / 8.0f / 10.0f;                                                    // 10 mV per °C
}

// Bumpless change: the integral term is kept (it is stored in output units), so the
// heater power does not jump when the gains are changed on the fly.
static void applyGains(const Gains& g) {
    pid.setGains(g);
    Serial.printf("gains (%s): Kp %.3f  Ki %.3f  Kd %.3f\n", g.name, g.kp, g.ki, g.kd);
}

static void handleSerial() {
    static char line[32];
    static uint8_t n = 0;
    while (Serial.available()) {
        const char c = Serial.read();
        if (c != '\n' && c != '\r') { if (n < sizeof(line) - 1) line[n++] = c; continue; }
        if (!n) continue;
        line[n] = 0; n = 0;
        Gains g = pid.gains();
        float v;
        if      (!strcmp(line, "zn"))     applyGains(ZN_GAINS);
        else if (!strcmp(line, "manual")) applyGains(MANUAL_GAINS);
        else if (sscanf(line, "kp %f", &v) == 1) { g.kp = v; g.name = "custom"; applyGains(g); }
        else if (sscanf(line, "ki %f", &v) == 1) { g.ki = v; g.name = "custom"; applyGains(g); }
        else if (sscanf(line, "kd %f", &v) == 1) { g.kd = v; g.name = "custom"; applyGains(g); }
        else if (!strcmp(line, "status")) applyGains(pid.gains());
        else Serial.println("commands: kp <v> | ki <v> | kd <v> | zn | manual | status");
    }
}

void setup() {
    Serial.begin(115200);
    analogSetPinAttenuation(Config::TEMP_PIN, ADC_11db);
    pinMode(Config::BTN_PIN, INPUT_PULLUP);
    ledcAttach(Config::PWM_PIN, Config::PWM_HZ, Config::PWM_BITS);
    ledcWrite(Config::PWM_PIN, 0);
    delay(50);
    tempC = readTempC();
    pid.reset(tempC);
    Serial.println("Lesson 55: PID temperature control (heater PWM GPIO2, sensor GPIO1, button GPIO7)");
    applyGains(MANUAL_GAINS);
    stats.start(tempC, setpoint, millis());
    Serial.printf("setpoint %.0f C\n", setpoint);
}

void loop() {
    static uint32_t lastPid = 0, lastLog = 0, lastBtnMs = 0;
    static bool lastBtn = true;
    const uint32_t now = millis();

    handleSerial();

    // Button: next setpoint (falling edge, 200 ms debounce).
    const bool btn = digitalRead(Config::BTN_PIN);
    if (!btn && lastBtn && now - lastBtnMs > 200) {
        lastBtnMs = now;
        spIdx = (spIdx + 1) % 4;
        stats.start(tempC, Config::SETPOINTS[spIdx], now);
        setpoint = Config::SETPOINTS[spIdx];
        Serial.printf("setpoint %.0f C\n", setpoint);
    }
    lastBtn = btn;

    if (now - lastPid >= Config::PID_MS) {
        const float dt = (now - lastPid) / 1000.0f;
        lastPid = now;
        tempC = readTempC();
        duty = pid.update(setpoint, tempC, dt);
        ledcWrite(Config::PWM_PIN, (uint32_t)lroundf(duty * ((1 << Config::PWM_BITS) - 1)));
        stats.update(tempC, now);
    }

    if (now - lastLog >= Config::LOG_MS) {
        lastLog = now;
        Serial.printf("t=%6.1fs SP=%.0f T=%6.2f duty=%5.1f%% | P=%+.3f I=%+.3f D=%+.3f\n",
                      now / 1000.0f, setpoint, tempC, duty * 100.0f, pid.p(), pid.i(), pid.d());
    }
}
