// Lesson 45 (module 4.6): DMA.
// ADC1_CH0 (GPIO1) is sampled by the ADC continuous driver: the ADC converts on its own
// timer and DMA moves the results into RAM in frames (Peripheral -> Memory, P2M).
// Every 0.5 s the window is reported to the console through UART0, also by DMA:
// the UHCI module streams our text buffer into the UART (Memory -> Peripheral, M2P).
// Optional part: a mini oscilloscope - Vmin, Vmax, Vpp, Vavg of the window.
//
// Wokwi does not emulate ADC DMA (reads time out) and may not emulate UHCI either.
// The firmware checks this at start: if DMA gives no data, it falls back to
// timer + oneshot ADC reads and/or Serial, and says so in the console.
#include <Arduino.h>
#include <esp_adc/adc_continuous.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <driver/uart.h>
#include <driver/uhci.h>
#include <esp_heap_caps.h>

namespace Config {
    constexpr adc_unit_t    ADC_UNIT     = ADC_UNIT_1;
    constexpr adc_channel_t ADC_CHANNEL  = ADC_CHANNEL_0;          // GPIO1 on ESP32-S3
    constexpr adc_atten_t   ADC_ATTEN    = ADC_ATTEN_DB_12;        // ~0..3100 mV
    constexpr uint32_t      DMA_RATE_HZ  = 20000;                  // ADC samples per second with DMA
    constexpr uint32_t      FRAME_BYTES  = 256;                    // one DMA frame = 64 samples x 4 bytes
    constexpr uint32_t      FALLBACK_HZ  = 1000;                   // timer + oneshot when DMA gives nothing
    constexpr uint32_t      WINDOW_MS    = 500;                    // report period
    constexpr uint32_t      SHOW_SAMPLES = 8;                      // first samples of a window to print
    constexpr uart_port_t   UART_PORT    = UART_NUM_0;             // console (TX GPIO43, RX GPIO44)
    constexpr int           BAUD         = 115200;
    constexpr size_t        TX_BYTES     = 256;                    // one report line
}

// ---------------- mini oscilloscope ----------------
struct Scope {
    int minMv = INT32_MAX, maxMv = INT32_MIN;
    int64_t sumMv = 0;
    uint32_t count = 0;
    int first[Config::SHOW_SAMPLES] = {};

    void add(int mv) {
        if (count < Config::SHOW_SAMPLES) first[count] = mv;
        if (mv < minMv) minMv = mv;
        if (mv > maxMv) maxMv = mv;
        sumMv += mv;
        ++count;
    }
    void reset() { *this = Scope{}; }
};

static adc_cali_handle_t cali = nullptr;
static int toMv(int raw) {
    int mv = 0;
    if (cali && adc_cali_raw_to_voltage(cali, raw, &mv) == ESP_OK) return mv;
    return raw * 3100 / 4095;                                       // rough, if calibration is missing
}

// ---------------- ADC: continuous mode (DMA) ----------------
static adc_continuous_handle_t adcDma = nullptr;

static bool adcDmaStart() {
    adc_continuous_handle_cfg_t hc = {};
    hc.max_store_buf_size = Config::FRAME_BYTES * 8;                 // ring of 8 frames inside the driver
    hc.conv_frame_size    = Config::FRAME_BYTES;
    if (adc_continuous_new_handle(&hc, &adcDma) != ESP_OK) return false;

    adc_digi_pattern_config_t pattern = {};
    pattern.atten     = Config::ADC_ATTEN;
    pattern.channel   = Config::ADC_CHANNEL;
    pattern.unit      = Config::ADC_UNIT;
    pattern.bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;

    adc_continuous_config_t cfg = {};
    cfg.pattern_num    = 1;
    cfg.adc_pattern    = &pattern;
    cfg.sample_freq_hz = Config::DMA_RATE_HZ;
    cfg.conv_mode      = ADC_CONV_SINGLE_UNIT_1;
    cfg.format         = ADC_DIGI_OUTPUT_FORMAT_TYPE2;
    if (adc_continuous_config(adcDma, &cfg) != ESP_OK) return false;
    return adc_continuous_start(adcDma) == ESP_OK;
}

// Reads one DMA frame into the scope. Returns false if no frame came in time.
static bool adcDmaRead(Scope& s, uint32_t timeoutMs) {
    static uint8_t frame[Config::FRAME_BYTES];
    uint32_t got = 0;
    if (adc_continuous_read(adcDma, frame, sizeof(frame), &got, timeoutMs) != ESP_OK) return false;
    for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= got; i += SOC_ADC_DIGI_RESULT_BYTES) {
        const auto* d = reinterpret_cast<const adc_digi_output_data_t*>(&frame[i]);
        if (d->type2.channel == Config::ADC_CHANNEL) s.add(toMv(d->type2.data));
    }
    return true;
}

static void adcDmaStop() {
    if (!adcDma) return;
    adc_continuous_stop(adcDma);
    adc_continuous_deinit(adcDma);
    adcDma = nullptr;
}

// ---------------- ADC fallback: timer + oneshot ----------------
static adc_oneshot_unit_handle_t adcOne = nullptr;

static bool adcOneshotStart() {
    adc_oneshot_unit_init_cfg_t uc = {};
    uc.unit_id = Config::ADC_UNIT;
    if (adc_oneshot_new_unit(&uc, &adcOne) != ESP_OK) return false;
    adc_oneshot_chan_cfg_t cc = {};
    cc.atten    = Config::ADC_ATTEN;
    cc.bitwidth = ADC_BITWIDTH_DEFAULT;
    return adc_oneshot_config_channel(adcOne, Config::ADC_CHANNEL, &cc) == ESP_OK;
}

// ---------------- UART TX: UHCI (DMA) ----------------
static uhci_controller_handle_t uhci = nullptr;
static uint8_t* txBuf[2] = {};                                      // ping-pong: DMA sends one, we fill the other
static uint8_t  txIdx = 0;

static bool uartDmaStart() {
    uart_config_t uc = {};
    uc.baud_rate  = Config::BAUD;
    uc.data_bits  = UART_DATA_8_BITS;
    uc.parity     = UART_PARITY_DISABLE;
    uc.stop_bits  = UART_STOP_BITS_1;
    uc.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    uc.source_clk = UART_SCLK_DEFAULT;
    if (uart_param_config(Config::UART_PORT, &uc) != ESP_OK) return false;
    if (uart_set_pin(Config::UART_PORT, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) return false;

    uhci_controller_config_t cfg = {};
    cfg.uart_port                = Config::UART_PORT;
    cfg.tx_trans_queue_depth     = 4;
    cfg.max_transmit_size        = Config::TX_BYTES;
    cfg.max_receive_internal_mem = 1024;
    cfg.dma_burst_size           = 32;
    if (uhci_new_controller(&cfg, &uhci) != ESP_OK) return false;

    // DMA-capable internal RAM: the DMA reads it directly, no hidden copies.
    for (auto& b : txBuf) {
        b = static_cast<uint8_t*>(heap_caps_malloc(Config::TX_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
        if (!b) return false;
    }
    return true;
}

static bool uartDmaSend(const char* text, size_t len) {
    if (uhci_wait_all_tx_transaction_done(uhci, 1000) != ESP_OK) return false;   // previous line is out
    uint8_t* b = txBuf[txIdx];
    txIdx ^= 1;
    memcpy(b, text, len);
    return uhci_transmit(uhci, b, len) == ESP_OK;
}

// ---------------- state ----------------
static bool adcByDma  = false;
static bool uartByDma = false;

static void say(const char* text) {
    const size_t len = strnlen(text, Config::TX_BYTES);
    if (uartByDma && uartDmaSend(text, len)) return;
    Serial.write(text, len);
}

static void report(const Scope& s) {
    char line[Config::TX_BYTES];
    int n = snprintf(line, sizeof(line), "[%s|%s] %lu samples | first mV:",
                     adcByDma ? "ADC DMA" : "ADC timer", uartByDma ? "UART DMA" : "UART Serial",
                     (unsigned long)s.count);
    for (uint32_t i = 0; i < Config::SHOW_SAMPLES && i < s.count && n < (int)sizeof(line); ++i)
        n += snprintf(line + n, sizeof(line) - n, " %d", s.first[i]);
    if (s.count && n < (int)sizeof(line))
        snprintf(line + n, sizeof(line) - n, " | Vmin %d Vmax %d Vpp %d Vavg %d mV\n",
                 s.minMv, s.maxMv, s.maxMv - s.minMv, (int)(s.sumMv / (int64_t)s.count));
    say(line);
}

void setup() {
    adc_cali_curve_fitting_config_t cc = {};
    cc.unit_id  = Config::ADC_UNIT;
    cc.chan     = Config::ADC_CHANNEL;
    cc.atten    = Config::ADC_ATTEN;
    cc.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cc, &cali) != ESP_OK) cali = nullptr;

    // 1. UART through DMA. Check with a first line: the transfer must finish quickly.
    static const char hello[] = "\nLesson 45: DMA. UART0 TX by UHCI DMA\n";
    uartByDma = uartDmaStart() &&
                uartDmaSend(hello, sizeof(hello) - 1) &&
                uhci_wait_all_tx_transaction_done(uhci, 300) == ESP_OK;
    if (!uartByDma) {
        if (uhci) { uhci_del_controller(uhci); uhci = nullptr; }
        Serial.begin(Config::BAUD);
        Serial.println("\nLesson 45: DMA. UART DMA (UHCI) is not available here -> Serial (UART driver)");
    }

    // 2. ADC through DMA. Check that frames really arrive.
    Scope probe;
    adcByDma = adcDmaStart() && adcDmaRead(probe, 300) && probe.count > 0;
    char msg[Config::TX_BYTES];
    if (adcByDma) {
        snprintf(msg, sizeof(msg), "ADC1_CH0 (GPIO1): continuous mode, DMA, %lu Hz, frame %lu bytes\n",
                 (unsigned long)Config::DMA_RATE_HZ, (unsigned long)Config::FRAME_BYTES);
    } else {
        adcDmaStop();
        adcOneshotStart();
        snprintf(msg, sizeof(msg), "ADC DMA gave no data (Wokwi does not emulate it) -> timer + oneshot, %lu Hz\n",
                 (unsigned long)Config::FALLBACK_HZ);
    }
    say(msg);
    snprintf(msg, sizeof(msg), "Every %lu ms: samples, Vmin, Vmax, Vpp (max-min), Vavg. Calibration: %s\n",
             (unsigned long)Config::WINDOW_MS, cali ? "curve fitting" : "none (rough)");
    say(msg);
}

void loop() {
    Scope s;
    const uint32_t start = millis();
    if (adcByDma) {
        // CPU only wakes up for ready frames; the DMA keeps filling the driver's ring meanwhile.
        while (millis() - start < Config::WINDOW_MS) adcDmaRead(s, 100);
    } else {
        TickType_t wake = xTaskGetTickCount();
        const TickType_t step = pdMS_TO_TICKS(1000 / Config::FALLBACK_HZ);
        while (millis() - start < Config::WINDOW_MS) {
            int raw = 0;
            if (adc_oneshot_read(adcOne, Config::ADC_CHANNEL, &raw) == ESP_OK) s.add(toMv(raw));
            vTaskDelayUntil(&wake, step ? step : 1);
        }
    }
    report(s);
}
