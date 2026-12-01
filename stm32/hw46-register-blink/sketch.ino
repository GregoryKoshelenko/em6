// Lesson 46 (module 4.7): blink through registers, a button changes the period.
// Target: STM32F411CEU6 (Black Pill): LED PC13 (active LOW), KEY button PA0 (to GND).
// Wokwi has no F411, so the same file also builds for STM32F103C8 (Blue Pill):
// only the GPIO set-up differs (F4: MODER/PUPDR, F1: CRL/CRH), everything else is shared.
// Wokwi (Blue Pill F103): https://wokwi.com/projects/482232603242056705
//
// Business logic uses registers only, no HAL:
//   GPIO  - RCC clock enable, pin mode, IDR (read button), BSRR/ODR (drive LED)
//   TIM2  - 1 ms time base: PSC/ARR, update flag UIF polled in loop()
// Serial is used only for the log.
#include <Arduino.h>

static const uint16_t PERIODS_MS[] = {1000, 500, 250, 100, 50};   // each press -> next period
static const uint8_t  N_PERIODS    = sizeof(PERIODS_MS) / sizeof(PERIODS_MS[0]);
static const uint8_t  DEBOUNCE_MS  = 30;

static const uint32_t LED_PIN = 13;   // PC13
static const uint32_t BTN_PIN = 0;    // PA0

// ---------------- GPIO (registers) ----------------
static void gpioInit() {
#if defined(STM32F4xx)
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOCEN;   // clocks for ports A and C
    (void)RCC->AHB1ENR;                                            // short wait after enabling a clock
    GPIOC->MODER   = (GPIOC->MODER & ~(3U << (LED_PIN * 2))) | (1U << (LED_PIN * 2));   // 01 = output
    GPIOC->OTYPER &= ~(1U << LED_PIN);                                                 // push-pull
    GPIOA->MODER  &= ~(3U << (BTN_PIN * 2));                                           // 00 = input
    GPIOA->PUPDR   = (GPIOA->PUPDR & ~(3U << (BTN_PIN * 2))) | (1U << (BTN_PIN * 2));  // 01 = pull-up
#elif defined(STM32F1xx)
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPCEN;      // clocks for ports A and C
    (void)RCC->APB2ENR;
    // F1: 4 bits per pin, CRL = pins 0..7, CRH = pins 8..15. Bits: CNF[1:0] MODE[1:0]
    GPIOC->CRH = (GPIOC->CRH & ~(0xFU << ((LED_PIN - 8) * 4))) | (0x2U << ((LED_PIN - 8) * 4)); // output 2 MHz, push-pull
    GPIOA->CRL = (GPIOA->CRL & ~(0xFU << (BTN_PIN * 4))) | (0x8U << (BTN_PIN * 4));             // input with pull-up/down
    GPIOA->ODR |= (1U << BTN_PIN);                                                              // ODR=1 -> pull-up
#else
#error "Register code is written for STM32F4 (Black Pill) and STM32F1 (Blue Pill)"
#endif
    GPIOC->BSRR = (1U << LED_PIN);                                 // LED off (PC13 high)
}

static inline void ledToggle()       { GPIOC->ODR ^= (1U << LED_PIN); }
static inline bool ledIsOn()         { return (GPIOC->ODR & (1U << LED_PIN)) == 0; }  // active LOW
static inline bool buttonPressed()   { return (GPIOA->IDR & (1U << BTN_PIN)) == 0; } // pulled up, press = 0

// ---------------- TIM2: 1 ms tick (registers) ----------------
static uint32_t timer2ClockHz() {
    // Timer clock = PCLK1, or 2 x PCLK1 when the APB1 prescaler is not 1.
    const uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    const uint32_t shift = APBPrescTable[ppre1];
    const uint32_t pclk1 = SystemCoreClock >> shift;
    return shift ? pclk1 * 2 : pclk1;
}

static void timerInit() {
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;
    TIM2->CR1 = 0;
    TIM2->PSC = timer2ClockHz() / 1000000U - 1;   // counter runs at 1 MHz
    TIM2->ARR = 1000U - 1;                        // overflow every 1000 counts = 1 ms
    TIM2->EGR = TIM_EGR_UG;                       // load PSC/ARR now
    TIM2->SR  = 0;                                // clear the update flag set by UG
    TIM2->CR1 = TIM_CR1_CEN;                      // start
}

// Returns true once per millisecond.
static inline bool tick1ms() {
    if (!(TIM2->SR & TIM_SR_UIF)) return false;
    TIM2->SR = ~TIM_SR_UIF;                       // rc_w0: write 0 to clear
    return true;
}

// ---------------- logic ----------------
static uint8_t  periodIdx   = 0;
static uint32_t msInPhase   = 0;
static uint32_t nowMs       = 0;
static bool     btnStable   = false;   // debounced state
static bool     btnRaw      = false;
static uint8_t  btnSameMs   = 0;

void setup() {
    Serial.begin(115200);
    gpioInit();
    timerInit();
    Serial.println("Lesson 46: register blink. LED PC13, button PA0, TIM2 1 ms tick");
    Serial.print("Timer clock "); Serial.print(timer2ClockHz()); Serial.println(" Hz");
    Serial.print("Period "); Serial.print(PERIODS_MS[periodIdx]); Serial.println(" ms (press the button to change)");
}

void loop() {
    if (!tick1ms()) return;
    ++nowMs;

    // Blink: toggle every half period, so one on+off cycle = PERIODS_MS.
    if (++msInPhase >= PERIODS_MS[periodIdx] / 2U) {
        msInPhase = 0;
        ledToggle();
    }

    // Button: accept a new state only after it stayed the same for DEBOUNCE_MS.
    const bool raw = buttonPressed();
    if (raw != btnRaw) { btnRaw = raw; btnSameMs = 0; }
    else if (btnSameMs < DEBOUNCE_MS && ++btnSameMs == DEBOUNCE_MS && raw != btnStable) {
        btnStable = raw;
        if (btnStable) {                                   // pressed: next period
            periodIdx = (periodIdx + 1) % N_PERIODS;
            msInPhase = 0;
            Serial.print("t="); Serial.print(nowMs);
            Serial.print(" ms: button -> period "); Serial.print(PERIODS_MS[periodIdx]); Serial.println(" ms");
        }
    }
}
