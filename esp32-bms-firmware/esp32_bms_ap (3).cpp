/**
 * @file esp32_bms_ap.cpp
 * @brief ESP32 BMS Firmware - Access Point Mode (no router needed)
 *
 * @details The ESP32 creates its own Wi-Fi hotspot.
 * Connect any phone or laptop directly to the ESP32 network,
 * then open http://192.168.4.1 in a browser.
 *
 * No router. No internet. Works anywhere.
 *
 * @hardware (Ahmed Hatem Elsawy - 27/4/2026)
 * - CD4051BM 8-ch MUX (S0=IO25, S1=IO26, S2=IO27, OUT->GPIO34)
 * - LM358P cell voltage differential buffers (1M/1M output divider)
 * - LM358P pack voltage buffer (R49=13K / R51=1.6K divider)
 * - ACS712-30A VCC=5V -> LM358 gain-2 -> 18K/33K divider -> ADC
 * - IRLZ44N balancing MOSFETs via optocouplers (6 channels)
 *
 * @note No external libraries required beyond the ESP32 Arduino package.
 *
 * @version 3.1-hw  (real hardware - no mock data)
 * @author Ahmed Hatem Elsawy
 */

// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>
#include <cassert>

// -----------------------------------------------------------------------------
// USER CONFIG - edit before flashing
// -----------------------------------------------------------------------------
/// Name of the Wi-Fi network the ESP32 will broadcast.
static const char* kApSsid       = "BMS_Monitor";
/// Password for the AP network (min 8 characters, or "" for open network).
static const char* kApPass       = "bms12345";
/// Maximum simultaneous clients on the AP (1-4).
static constexpr uint8_t kApMaxClients = 4;

// -----------------------------------------------------------------------------
// PIN ASSIGNMENTS
// -----------------------------------------------------------------------------
static constexpr int kPinMuxS0  = 25;
static constexpr int kPinMuxS1  = 26;
static constexpr int kPinMuxS2  = 27;
static constexpr int kPinMuxOut = 34; ///< ADC1 channel only (GPIO 32-39).

/// Six balancing MOSFET gate pins (one per cell).
static constexpr int kBalancePins[6] = { 16, 17, 18, 19, 21, 22 };

static constexpr int kPinStatusLed = 2; ///< Set -1 if unused.

// -----------------------------------------------------------------------------
// ADC / MUX CONSTANTS
// -----------------------------------------------------------------------------
/// 16 samples averaged per channel - reduces ESP32 ADC noise ~4? (?16).
static constexpr uint8_t  kAdcSamplesPerRead = 16;
/// MUX channel settle time (?s). Conservative for CD4051 + RC filter.
static constexpr uint32_t kMuxSettleUs       = 800;
static constexpr float    kAdcVref           = 3.30f;
static constexpr int      kAdcMax            = 4095;

// -----------------------------------------------------------------------------
// CALIBRATION - measure on-bench before deployment
// -----------------------------------------------------------------------------
/// cell_V = adc_V ? cellScale[i]  - measure real_V / adc_V per channel.
float cellScale[6] = { 2.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f };

/// pack_V = adc_V ? packScale.  Derived from R49=13K / R51=1.6K -> 9.125.
float packScale = 9.125f;

/**
 * @brief ACS712-30A zero-current ADC voltage (V).
 *
 * Signal chain: ACS712 (VCC=5V, zero=2.5V) -> LM358 ?2 -> 5.0V
 *              -> 18K/33K divider (?0.647) -> 3.235V at ADC pin.
 * WARNING: The 18K/33K divider is mandatory - without it the 5V LM358
 *          output WILL damage the ESP32 ADC input.
 *
 * @note Run /calibrate/current while the pack is at rest to update this
 *       value automatically, or measure with a multimeter and edit here.
 */
float currentOffsetV    = 3.235f;

/**
 * @brief ACS712 sensitivity at the ADC pin (A/V).
 *
 * ACS712-30A native 66 mV/A -> after ?2 amp and ?0.647 divider:
 * 1 / (0.066 ? 2 ? 0.647) ? 11.70 A/V
 */
float currentGainAperV  = 11.70f;

// -----------------------------------------------------------------------------
// COULOMB COUNTING CONFIG
// -----------------------------------------------------------------------------
float    packCapacityAh          = 10.0f;  ///< <- set to your real pack capacity
float    chargeEfficiency        = 0.98f;
float    dischargeEfficiency     = 1.00f;
float    ccResyncCurrentThreshA  = 0.20f;  ///< Below this = "at rest"
uint32_t ccResyncRestDurationMs  = 60000UL; ///< Rest duration before OCV resync

// -----------------------------------------------------------------------------
// SOH CONFIG
// -----------------------------------------------------------------------------
static constexpr float   kSocCycleTop    = 90.0f;
static constexpr float   kSocCycleBot    = 10.0f;
static constexpr uint8_t kSohHistorySize = 5;

// -----------------------------------------------------------------------------
// SOC VOLTAGE LOOK-UP TABLE  (Li-ion, per-cell OCV -> SOC)
// -----------------------------------------------------------------------------
static constexpr uint8_t kSocTableSize = 11;
float socVoltageTable[kSocTableSize] = {
    3.00f, 3.20f, 3.30f, 3.40f, 3.50f,
    3.60f, 3.70f, 3.80f, 3.95f, 4.10f, 4.20f };
float socPercentTable[kSocTableSize] = {
    0.0f,  10.0f, 20.0f, 30.0f, 40.0f,
    50.0f, 60.0f, 70.0f, 80.0f, 90.0f, 100.0f };

bool  useMinCellForSocSafety = true;
float socLowClampCellV       = 3.00f;
float socHighClampCellV      = 4.20f;

// -----------------------------------------------------------------------------
// AUTO BALANCING CONFIG
// -----------------------------------------------------------------------------
bool  autoBalanceEnabled         = false;
float balanceStartVoltage        = 4.10f;
float balanceStopDelta           = 0.03f;
float minPackVoltageForBalancing = 20.0f;

// -----------------------------------------------------------------------------
// HISTORY RING BUFFER
// -----------------------------------------------------------------------------
static constexpr uint16_t kHistSize = 200;

struct HistPoint {
    uint32_t t;
    float    packV;
    float    packI;
    float    soc;
    float    soh;
    float    cell[6];
};

static HistPoint histBuf[kHistSize];
static uint16_t  histHead  = 0;
static uint16_t  histCount = 0;

// -----------------------------------------------------------------------------
// BMS DATA AGGREGATE
// -----------------------------------------------------------------------------
struct BmsData {
    uint16_t raw[8];
    float    adcVoltage[8];
    float    cellVoltage[6];
    float    packVoltage;
    float    packCurrent;       ///< Positive = charging.
    float    avgCellVoltage;
    float    minCellVoltage;
    float    maxCellVoltage;
    float    socPercent;        ///< SOC from Coulomb counting (%).
    float    socVoltage;        ///< SOC from OCV table (%).
    float    chargedAh;
    float    dischargedAh;
    float    sohPercent;
    uint8_t  cycleCount;
    bool     balanceState[6];
    uint32_t sampleCounter;
};

static BmsData bms;

// -----------------------------------------------------------------------------
// COULOMB COUNTING STATE
// -----------------------------------------------------------------------------
static bool     ccInitialized  = false;
static float    ccSocPercent   = 50.0f;
static uint32_t ccLastSampleMs = 0;
static uint32_t ccRestStartMs  = 0;
static bool     ccInRest       = false;
static bool     ccResynced     = false;

// -----------------------------------------------------------------------------
// SOH STATE MACHINE
// -----------------------------------------------------------------------------
enum class SohState : uint8_t { kIdle, kWaitDischarge };

static SohState sohState         = SohState::kIdle;
static float    sohCycleStartAh  = 0.0f;
static float    sohHistory[kSohHistorySize];
static uint8_t  sohHistIdx       = 0;

// -----------------------------------------------------------------------------
// NON-BLOCKING ADC STATE MACHINE
// -----------------------------------------------------------------------------
enum class AdcScanState : uint8_t { kSetChannel, kSettle, kSample };

static AdcScanState adcScanState    = AdcScanState::kSetChannel;
static uint8_t      adcCurrentCh    = 0;
static uint32_t     adcSettleDeadUs = 0;
static uint8_t      adcSamplesDone  = 0;
static uint32_t     adcAccumulator  = 0;

// -----------------------------------------------------------------------------
// CURRENT CALIBRATION STATE
// -----------------------------------------------------------------------------
static bool     calInProgress    = false;
static uint32_t calAccumulator   = 0;
static uint16_t calSampleCount   = 0;
static constexpr uint16_t kCalSamples = 200; ///< Samples averaged for offset cal.

// -----------------------------------------------------------------------------
// MISC GLOBALS
// -----------------------------------------------------------------------------
static WebServer server(80);
static uint32_t  printIntervalMs = 2000;

// -----------------------------------------------------------------------------
// UTILITY HELPERS
// -----------------------------------------------------------------------------
static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline float rawToVoltage(uint16_t raw) {
    return (static_cast<float>(raw) * kAdcVref) / static_cast<float>(kAdcMax);
}

static float getMaxCellV() {
    float v = bms.cellVoltage[0];
    for (uint8_t i = 1; i < 6; ++i) if (bms.cellVoltage[i] > v) v = bms.cellVoltage[i];
    return v;
}

static float getMinCellV() {
    float v = bms.cellVoltage[0];
    for (uint8_t i = 1; i < 6; ++i) if (bms.cellVoltage[i] < v) v = bms.cellVoltage[i];
    return v;
}

static float getAvgCellV() {
    float s = 0.0f;
    for (uint8_t i = 0; i < 6; ++i) s += bms.cellVoltage[i];
    return s / 6.0f;
}

static void setBalance(uint8_t idx, bool on) {
    if (idx >= 6) return;
    bms.balanceState[idx] = on;
    digitalWrite(kBalancePins[idx], on ? HIGH : LOW);
}

static void allBalanceOff() {
    for (uint8_t i = 0; i < 6; ++i) setBalance(i, false);
}

/**
 * @brief Piecewise-linear SOC interpolation from cell OCV.
 * @param cellV Cell voltage (V) - clamped to table extents.
 * @return SOC in percent [0, 100].
 */
static float interpolateSoc(float cellV) {
    cellV = clampf(cellV, socLowClampCellV, socHighClampCellV);
    if (cellV <= socVoltageTable[0]) return socPercentTable[0];
    for (uint8_t i = 1; i < kSocTableSize; ++i) {
        if (cellV <= socVoltageTable[i]) {
            const float x0 = socVoltageTable[i - 1];
            const float x1 = socVoltageTable[i];
            const float y0 = socPercentTable[i - 1];
            const float y1 = socPercentTable[i];
            return y0 + (cellV - x0) / (x1 - x0) * (y1 - y0);
        }
    }
    return socPercentTable[kSocTableSize - 1];
}

/// Returns the safer of avgCell and minCell+30mV for SOC interpolation.
static float socInputVoltage() {
    if (!useMinCellForSocSafety) return bms.avgCellVoltage;
    return min(bms.avgCellVoltage, bms.minCellVoltage + 0.03f);
}

// -----------------------------------------------------------------------------
// NON-BLOCKING MUX / ADC SCANNER
// -----------------------------------------------------------------------------
static void setMuxChannel(uint8_t ch) {
    digitalWrite(kPinMuxS0, (ch & 0x01) ? HIGH : LOW);
    digitalWrite(kPinMuxS1, (ch & 0x02) ? HIGH : LOW);
    digitalWrite(kPinMuxS2, (ch & 0x04) ? HIGH : LOW);
}

/**
 * @brief Non-blocking ADC scanner - call from loop() every iteration.
 * @return true when all 8 channels have been read and bms.raw[] is fresh.
 */
static bool runAdcScanner() {
    switch (adcScanState) {

    case AdcScanState::kSetChannel:
        setMuxChannel(adcCurrentCh);
        adcSettleDeadUs = micros() + kMuxSettleUs;
        adcSamplesDone  = 0;
        adcAccumulator  = 0;
        adcScanState    = AdcScanState::kSettle;
        return false;

    case AdcScanState::kSettle:
        if (static_cast<int32_t>(micros() - adcSettleDeadUs) >= 0)
            adcScanState = AdcScanState::kSample;
        return false;

    case AdcScanState::kSample:
        adcAccumulator += static_cast<uint32_t>(analogRead(kPinMuxOut));
        ++adcSamplesDone;
        if (adcSamplesDone >= kAdcSamplesPerRead) {
            bms.raw[adcCurrentCh]        = static_cast<uint16_t>(adcAccumulator / kAdcSamplesPerRead);
            bms.adcVoltage[adcCurrentCh] = rawToVoltage(bms.raw[adcCurrentCh]);
            ++adcCurrentCh;
            if (adcCurrentCh >= 8) {
                adcCurrentCh = 0;
                adcScanState = AdcScanState::kSetChannel;
                return true; // <- full scan complete
            }
            adcScanState = AdcScanState::kSetChannel;
        }
        return false;

    default:
        adcScanState = AdcScanState::kSetChannel;
        return false;
    }
}

// -----------------------------------------------------------------------------
// CURRENT OFFSET AUTO-CALIBRATION
// -----------------------------------------------------------------------------
/**
 * @brief Non-blocking current offset calibration.
 *
 * Triggered by GET /calibrate/current.
 * Accumulates kCalSamples readings from MUX channel 6, averages them,
 * and writes the result to currentOffsetV.
 * The pack MUST be at rest (zero current) when this runs.
 *
 * @return true when calibration is complete.
 */
static bool runCurrentCalibration() {
    if (!calInProgress) return false;

    // Sample MUX channel 6 directly (bypasses the 8-ch scanner)
    setMuxChannel(6);
    delayMicroseconds(kMuxSettleUs);
    calAccumulator += static_cast<uint32_t>(analogRead(kPinMuxOut));
    ++calSampleCount;

    if (calSampleCount >= kCalSamples) {
        const uint16_t avgRaw = static_cast<uint16_t>(calAccumulator / kCalSamples);
        currentOffsetV = rawToVoltage(avgRaw);
        Serial.printf("[CAL] Current offset updated: raw=%u  V=%.4f\n", avgRaw, currentOffsetV);
        calInProgress  = false;
        calAccumulator = 0;
        calSampleCount = 0;
        // Restore scanner to channel 0
        adcCurrentCh = 0;
        adcScanState = AdcScanState::kSetChannel;
        return true;
    }
    return false;
}

// -----------------------------------------------------------------------------
// COULOMB COUNTING
// -----------------------------------------------------------------------------
/**
 * @brief Update SOC via Coulomb counting; OCV resync once per rest event.
 *
 * On first call, SOC is seeded directly from the OCV table - no blending.
 * During operation a 90/10 CC/OCV blend corrects long-term drift after
 * ccResyncRestDurationMs of continuous rest.
 */
static void updateCoulombCounting() {
    const uint32_t now = millis();

    if (!ccInitialized) {
        // Seed directly from OCV - no 50% default, no blend needed at boot.
        ccSocPercent   = interpolateSoc(socInputVoltage());
        bms.socPercent = ccSocPercent;
        ccLastSampleMs = ccRestStartMs = now;
        ccInitialized  = true;
        Serial.printf("[CC] Initial SOC seeded from OCV: %.2f%%\n", ccSocPercent);
        return;
    }

    const float dtH = static_cast<float>(now - ccLastSampleMs) / 3600000.0f;
    ccLastSampleMs  = now;

    const float I = bms.packCurrent;
    if (I > 0.0f) {
        const float dAh = I * dtH * chargeEfficiency;
        bms.chargedAh   += dAh;
        ccSocPercent    += (dAh / packCapacityAh) * 100.0f;
    } else if (I < 0.0f) {
        const float dAh  = fabsf(I) * dtH / dischargeEfficiency;
        bms.dischargedAh += dAh;
        ccSocPercent     -= (dAh / packCapacityAh) * 100.0f;
    }

    if (ccSocPercent > 100.0f) {
        Serial.printf("[CC] Over-charge clamp: was %.2f%%\n", ccSocPercent);
        ccSocPercent = 100.0f;
    }
    if (ccSocPercent < 0.0f) {
        Serial.printf("[CC] Under-voltage clamp: was %.2f%%\n", ccSocPercent);
        ccSocPercent = 0.0f;
    }

    // Single OCV resync per rest event
    const bool resting = (fabsf(I) < ccResyncCurrentThreshA);
    if (resting) {
        if (!ccInRest) {
            ccInRest      = true;
            ccRestStartMs = now;
            ccResynced    = false;
        }
        if (!ccResynced && (now - ccRestStartMs) >= ccResyncRestDurationMs) {
            const float socOcv = interpolateSoc(socInputVoltage());
            ccSocPercent       = ccSocPercent * 0.90f + socOcv * 0.10f;
            ccResynced         = true;
            Serial.printf("[CC] OCV resync -> %.2f%% (OCV=%.2f%%)\n", ccSocPercent, socOcv);
        }
    } else {
        ccInRest   = false;
        ccResynced = false;
    }

    bms.socPercent = ccSocPercent;
    bms.socVoltage = interpolateSoc(socInputVoltage());
}

// -----------------------------------------------------------------------------
// SOH ESTIMATION
// -----------------------------------------------------------------------------
static void updateSoh() {
    static_assert(kSocCycleTop > kSocCycleBot, "SOH cycle thresholds invalid");

    if (packCapacityAh <= 0.0f) {
        Serial.println("[SOH] ERROR: packCapacityAh must be > 0");
        return;
    }

    const float soc = bms.socPercent;

    switch (sohState) {
    case SohState::kIdle:
        if (soc >= kSocCycleTop) {
            sohCycleStartAh = bms.dischargedAh;
            sohState        = SohState::kWaitDischarge;
            Serial.printf("[SOH] Cycle armed at SOC=%.1f%%\n", soc);
        }
        break;

    case SohState::kWaitDischarge:
        if (soc >= kSocCycleTop) {
            sohCycleStartAh = bms.dischargedAh;
            Serial.printf("[SOH] Cycle restarted (SOC=%.1f%%)\n", soc);
            break;
        }
        if (soc <= kSocCycleBot) {
            const float actualAh = bms.dischargedAh - sohCycleStartAh;
            if (actualAh > 0.5f) {
                const float newSoh = clampf(
                    (actualAh / packCapacityAh) * 100.0f, 0.0f, 100.0f);
                sohHistory[sohHistIdx % kSohHistorySize] = newSoh;
                ++sohHistIdx;

                float   sum = 0.0f;
                uint8_t n   = static_cast<uint8_t>(
                    min(static_cast<uint32_t>(sohHistIdx),
                        static_cast<uint32_t>(kSohHistorySize)));
                for (uint8_t i = 0; i < n; ++i)
                    sum += sohHistory[(sohHistIdx - 1u - i) % kSohHistorySize];
                bms.sohPercent = sum / static_cast<float>(n);
                ++bms.cycleCount;
                Serial.printf("[SOH] Cycle %u - %.3fAh  SOH=%.1f%%\n",
                              bms.cycleCount, actualAh, bms.sohPercent);
            }
            sohState = SohState::kIdle;
        }
        break;
    }
}

// -----------------------------------------------------------------------------
// AUTO BALANCING
// -----------------------------------------------------------------------------
static void updateAutoBalancing() {
    if (!autoBalanceEnabled) { allBalanceOff(); return; }
    if (bms.packVoltage < minPackVoltageForBalancing) { allBalanceOff(); return; }

    const float maxC = getMaxCellV(), minC = getMinCellV();
    if ((maxC - minC) < balanceStopDelta) { allBalanceOff(); return; }

    for (uint8_t i = 0; i < 6; ++i) {
        const bool en = (bms.cellVoltage[i] >= balanceStartVoltage) &&
                        ((bms.cellVoltage[i] - minC) >= balanceStopDelta);
        setBalance(i, en);
    }
}

// -----------------------------------------------------------------------------
// PROCESS SAMPLE
// -----------------------------------------------------------------------------
static void processSample() {
    for (uint8_t i = 0; i < 6; ++i)
        bms.cellVoltage[i] = bms.adcVoltage[i] * cellScale[i];

    bms.packCurrent  = (bms.adcVoltage[6] - currentOffsetV) * currentGainAperV;
    bms.packVoltage  = bms.adcVoltage[7] * packScale;

    bms.minCellVoltage = getMinCellV();
    bms.maxCellVoltage = getMaxCellV();
    bms.avgCellVoltage = getAvgCellV();

    updateCoulombCounting();
    updateSoh();
    updateAutoBalancing();

    histBuf[histHead] = HistPoint{
        .t      = millis(),
        .packV  = bms.packVoltage,
        .packI  = bms.packCurrent,
        .soc    = bms.socPercent,
        .soh    = bms.sohPercent,
        .cell   = { bms.cellVoltage[0], bms.cellVoltage[1], bms.cellVoltage[2],
                    bms.cellVoltage[3], bms.cellVoltage[4], bms.cellVoltage[5] }
    };
    histHead = (histHead + 1) % kHistSize;
    if (histCount < kHistSize) ++histCount;
    ++bms.sampleCounter;
}

// -----------------------------------------------------------------------------
// JSON SERIALISERS
// -----------------------------------------------------------------------------
static String jsonStatus() {
    String s;
    s.reserve(512);
    s  = "{";
    s += "\"samples\":"      + String(bms.sampleCounter)       + ",";
    s += "\"pack_voltage\":" + String(bms.packVoltage,  3)     + ",";
    s += "\"pack_current\":" + String(bms.packCurrent,  3)     + ",";
    s += "\"avg_cell_v\":"   + String(bms.avgCellVoltage, 3)   + ",";
    s += "\"min_cell_v\":"   + String(bms.minCellVoltage, 3)   + ",";
    s += "\"max_cell_v\":"   + String(bms.maxCellVoltage, 3)   + ",";
    s += "\"soc_cc\":"       + String(bms.socPercent,    2)    + ",";
    s += "\"soc_v\":"        + String(bms.socVoltage,    2)    + ",";
    s += "\"soh\":"          + String(bms.sohPercent,    1)    + ",";
    s += "\"cycle_count\":"  + String(bms.cycleCount)          + ",";
    s += "\"charged_ah\":"   + String(bms.chargedAh,     4)    + ",";
    s += "\"discharged_ah\":" + String(bms.dischargedAh, 4)   + ",";
    s += "\"cal_active\":"   + String(calInProgress ? "true" : "false") + ",";
    s += "\"cur_offset_v\":" + String(currentOffsetV, 4)       + ",";
    s += "\"cell_voltages\":[";
    for (uint8_t i = 0; i < 6; ++i) {
        s += String(bms.cellVoltage[i], 3);
        if (i < 5) s += ',';
    }
    s += "],\"balance\":[";
    for (uint8_t i = 0; i < 6; ++i) {
        s += bms.balanceState[i] ? "true" : "false";
        if (i < 5) s += ',';
    }
    s += "],\"adc_raw\":[";
    for (uint8_t i = 0; i < 8; ++i) {
        s += String(bms.raw[i]);
        if (i < 7) s += ',';
    }
    s += "]}";
    return s;
}

static String jsonHistory() {
    const uint16_t start = (histCount < kHistSize) ? 0 : histHead;
    String s;
    s.reserve(8192);
    s = "{\"t\":[";
    for (uint16_t k = 0; k < histCount; ++k) {
        const uint16_t idx = (start + k) % kHistSize;
        s += String(histBuf[idx].t);
        if (k < histCount - 1) s += ',';
    }
    s += "],\"packV\":[";
    for (uint16_t k = 0; k < histCount; ++k) {
        const uint16_t idx = (start + k) % kHistSize;
        s += String(histBuf[idx].packV, 2);
        if (k < histCount - 1) s += ',';
    }
    s += "],\"packI\":[";
    for (uint16_t k = 0; k < histCount; ++k) {
        const uint16_t idx = (start + k) % kHistSize;
        s += String(histBuf[idx].packI, 2);
        if (k < histCount - 1) s += ',';
    }
    s += "],\"soc\":[";
    for (uint16_t k = 0; k < histCount; ++k) {
        const uint16_t idx = (start + k) % kHistSize;
        s += String(histBuf[idx].soc, 1);
        if (k < histCount - 1) s += ',';
    }
    s += "],\"cells\":[";
    for (uint8_t c = 0; c < 6; ++c) {
        s += '[';
        for (uint16_t k = 0; k < histCount; ++k) {
            const uint16_t idx = (start + k) % kHistSize;
            s += String(histBuf[idx].cell[c], 3);
            if (k < histCount - 1) s += ',';
        }
        s += ']';
        if (c < 5) s += ',';
    }
    s += "]}";
    return s;
}

// -----------------------------------------------------------------------------
// WEB DASHBOARD  (stored in PROGMEM)
// -----------------------------------------------------------------------------
static const char kDashHtml[] PROGMEM = R"rawhtml(
<!DOCTYPE html><html><head>
<meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>
<title>ESP32 BMS Dashboard</title>
<script src='https://cdnjs.cloudflare.com/ajax/libs/Chart.js/4.4.1/chart.umd.js'></script>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:sans-serif;background:#0f172a;color:#e2e8f0;padding:16px}
h1{font-size:18px;font-weight:500;margin-bottom:16px;color:#94a3b8}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:10px;margin-bottom:20px}
.card{background:#1e293b;border-radius:10px;padding:12px 14px}
.card .lbl{font-size:11px;color:#64748b;margin-bottom:4px}
.card .val{font-size:22px;font-weight:500;color:#f1f5f9}
.card .unit{font-size:12px;color:#94a3b8;margin-left:2px}
.card.soh-good .val{color:#22c55e}
.card.soh-warn .val{color:#f59e0b}
.card.soh-bad  .val{color:#ef4444}
.charts{display:grid;grid-template-columns:1fr 1fr;gap:14px;margin-bottom:20px}
@media(max-width:600px){.charts{grid-template-columns:1fr}}
.chart-box{background:#1e293b;border-radius:10px;padding:14px}
.chart-box h3{font-size:12px;color:#64748b;margin-bottom:10px;font-weight:400}
.cells{display:grid;grid-template-columns:repeat(6,1fr);gap:8px;margin-bottom:16px}
.cell{background:#1e293b;border-radius:8px;padding:10px 6px;text-align:center}
.cell .cv{font-size:15px;font-weight:500}
.cell .cl{font-size:10px;color:#64748b;margin-top:2px}
.cell.bal{border:1px solid #f59e0b}
.soc-bar{height:14px;background:#0f172a;border-radius:7px;overflow:hidden;margin-top:6px}
.soc-fill{height:100%;border-radius:7px;transition:width .4s}
.soh-note{font-size:10px;color:#475569;margin-top:4px}
.footer{font-size:11px;color:#475569;text-align:center;margin-top:8px}
.ctrl{display:flex;gap:8px;margin-bottom:16px;flex-wrap:wrap;align-items:center}
.btn{background:#1e293b;border:1px solid #334155;color:#94a3b8;padding:6px 14px;border-radius:6px;cursor:pointer;font-size:12px}
.btn:hover{background:#334155}
.btn.on{border-color:#22c55e;color:#22c55e}
.btn.cal{border-color:#38bdf8;color:#38bdf8}
.btn.cal.running{border-color:#f59e0b;color:#f59e0b;animation:pulse 1s infinite}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:.5}}
.cal-info{font-size:11px;color:#475569}
</style>
</head><body>
<h1>ESP32 BMS - Live Dashboard</h1>

<div class='cards'>
  <div class='card'><div class='lbl'>Pack voltage</div><div class='val' id='pv'>-<span class='unit'>V</span></div></div>
  <div class='card'><div class='lbl'>Current</div><div class='val' id='pi'>-<span class='unit'>A</span></div></div>
  <div class='card'>
    <div class='lbl'>SOC - Coulomb</div>
    <div class='val' id='soc'>-<span class='unit'>%</span></div>
    <div class='soc-bar'><div class='soc-fill' id='socbar' style='width:0%'></div></div>
  </div>
  <div class='card'><div class='lbl'>SOC - voltage</div><div class='val' id='socv'>-<span class='unit'>%</span></div></div>
  <div class='card' id='sohCard'>
    <div class='lbl'>SOH - health</div>
    <div class='val' id='soh'>-<span class='unit'>%</span></div>
    <div class='soh-note' id='sohNote'>waiting for full cycle?</div>
  </div>
  <div class='card'><div class='lbl'>Cycles</div><div class='val' id='cyc'>0</div></div>
  <div class='card'><div class='lbl'>Charged</div><div class='val' id='chAh'>-<span class='unit'>Ah</span></div></div>
  <div class='card'><div class='lbl'>Discharged</div><div class='val' id='dcAh'>-<span class='unit'>Ah</span></div></div>
</div>

<div class='ctrl'>
  <button class='btn' onclick="fetch('/balance/off')">All balance OFF</button>
  <button class='btn' id='btnBal' onclick="toggleBal()">Auto balance</button>
  <button class='btn cal' id='btnCal' onclick="startCal()">Calibrate zero current</button>
  <span class='cal-info' id='calInfo'></span>
</div>

<div class='cells' id='cellGrid'></div>

<div class='charts'>
  <div class='chart-box'><h3>SOC % (Coulomb counting)</h3><div style='position:relative;height:160px'><canvas id='cSOC'></canvas></div></div>
  <div class='chart-box'><h3>Pack voltage (V)</h3><div style='position:relative;height:160px'><canvas id='cV'></canvas></div></div>
  <div class='chart-box'><h3>Pack current (A)</h3><div style='position:relative;height:160px'><canvas id='cI'></canvas></div></div>
  <div class='chart-box'><h3>Cell voltages (V)</h3><div style='position:relative;height:160px'><canvas id='cCells'></canvas></div></div>
</div>

<div class='footer' id='ft'>Connecting?</div>

<script>
const COLORS=['#38bdf8','#4ade80','#fb923c','#f472b6','#a78bfa','#facc15'];
const MAX_PTS=120;
let autoBalOn=false;

function mkChart(id,label,color,yMin,yMax){
  return new Chart(document.getElementById(id),{type:'line',
    data:{labels:[],datasets:[{label,data:[],borderColor:color,borderWidth:1.5,pointRadius:0,fill:false,tension:0.3}]},
    options:{responsive:true,maintainAspectRatio:false,animation:false,
      scales:{x:{display:false},y:{min:yMin??undefined,max:yMax??undefined,
        ticks:{color:'#94a3b8',font:{size:10}},grid:{color:'rgba(255,255,255,.05)'}}},
      plugins:{legend:{display:false}}}});
}

function mkCellChart(id){
  return new Chart(document.getElementById(id),{type:'line',
    data:{labels:[],datasets:COLORS.map((c,i)=>({label:'C'+(i+1),data:[],borderColor:c,borderWidth:1.2,pointRadius:0,fill:false,tension:0.3}))},
    options:{responsive:true,maintainAspectRatio:false,animation:false,
      scales:{x:{display:false},y:{ticks:{color:'#94a3b8',font:{size:10}},grid:{color:'rgba(255,255,255,.05)'}}},
      plugins:{legend:{labels:{color:'#94a3b8',font:{size:10},boxWidth:8}}}}});
}

const socChart  = mkChart('cSOC','SOC','#22c55e',0,100);
const vChart    = mkChart('cV','V','#38bdf8',null,null);
const iChart    = mkChart('cI','A','#fb923c',null,null);
const cellChart = mkCellChart('cCells');

function push(chart,label,...vals){
  chart.data.labels.push(label);
  if(chart.data.labels.length>MAX_PTS) chart.data.labels.shift();
  vals.forEach((v,i)=>{
    chart.data.datasets[i].data.push(v);
    if(chart.data.datasets[i].data.length>MAX_PTS) chart.data.datasets[i].data.shift();
  });
  chart.update('none');
}

function socColor(s){return s>50?'#22c55e':s>20?'#f59e0b':'#ef4444';}
function sohClass(s){return s>80?'soh-good':s>60?'soh-warn':'soh-bad';}
function sohLabel(s,c){
  if(c===0) return 'waiting for full cycle?';
  if(s>80)  return 'Good - pack healthy';
  if(s>60)  return 'Fair - capacity degraded';
  return 'Poor - consider replacing pack';
}

function toggleBal(){
  autoBalOn=!autoBalOn;
  fetch('/balance/auto/'+(autoBalOn?'on':'off'));
  document.getElementById('btnBal').className='btn'+(autoBalOn?' on':'');
}

async function startCal(){
  const btn=document.getElementById('btnCal');
  const info=document.getElementById('calInfo');
  btn.className='btn cal running';
  btn.textContent='Calibrating?';
  info.textContent='Keep pack at rest (zero current)';
  try {
    await fetch('/calibrate/current');
    // Poll until cal_active goes false
    let tries=0;
    while(tries++<60){
      await new Promise(r=>setTimeout(r,500));
      const d=await(await fetch('/api/status')).json();
      if(!d.cal_active){
        btn.className='btn cal';
        btn.textContent='Calibrate zero current';
        info.textContent='Done - offset='+parseFloat(d.cur_offset_v).toFixed(4)+'V';
        return;
      }
    }
    info.textContent='Timeout - try again';
  } catch(e){
    info.textContent='Error: '+e.message;
  }
  btn.className='btn cal';
  btn.textContent='Calibrate zero current';
}

let lastSamples=0;
async function tick(){
  try{
    const d=await(await fetch('/api/status')).json();
    const t=new Date().toLocaleTimeString();

    document.getElementById('pv').childNodes[0].textContent=d.pack_voltage.toFixed(2);
    document.getElementById('pi').childNodes[0].textContent=d.pack_current.toFixed(2);

    const s=parseFloat(d.soc_cc);
    document.getElementById('soc').childNodes[0].textContent=s.toFixed(1);
    document.getElementById('socv').childNodes[0].textContent=parseFloat(d.soc_v).toFixed(1);
    document.getElementById('chAh').childNodes[0].textContent=parseFloat(d.charged_ah).toFixed(3);
    document.getElementById('dcAh').childNodes[0].textContent=parseFloat(d.discharged_ah).toFixed(3);
    document.getElementById('cyc').textContent=d.cycle_count;

    const bar=document.getElementById('socbar');
    bar.style.width=s.toFixed(1)+'%';
    bar.style.background=socColor(s);

    const soh=parseFloat(d.soh), cyc=parseInt(d.cycle_count);
    document.getElementById('soh').childNodes[0].textContent=cyc>0?soh.toFixed(1):'-';
    document.getElementById('sohNote').textContent=sohLabel(soh,cyc);
    document.getElementById('sohCard').className='card '+(cyc>0?sohClass(soh):'');

    // Build cell grid on first tick
    const grid=document.getElementById('cellGrid');
    if(grid.children.length===0)
      for(let i=0;i<6;i++){
        const c=document.createElement('div');
        c.id='cell'+i; c.className='cell';
        c.innerHTML=`<div class='cv' id='cv${i}'>-</div><div class='cl'>Cell ${i+1}</div>`;
        grid.appendChild(c);
      }

    d.cell_voltages.forEach((v,i)=>{
      document.getElementById('cv'+i).textContent=v.toFixed(3);
      document.getElementById('cell'+i).className='cell'+(d.balance[i]?' bal':'');
    });

    if(d.samples!==lastSamples){
      push(socChart,t,s);
      push(vChart,t,d.pack_voltage);
      push(iChart,t,d.pack_current);
      cellChart.data.labels.push(t);
      if(cellChart.data.labels.length>MAX_PTS) cellChart.data.labels.shift();
      d.cell_voltages.forEach((v,i)=>{
        cellChart.data.datasets[i].data.push(v);
        if(cellChart.data.datasets[i].data.length>MAX_PTS) cellChart.data.datasets[i].data.shift();
      });
      cellChart.update('none');
      lastSamples=d.samples;
    }

    document.getElementById('ft').textContent='Updated '+t+' | Samples: '+d.samples;
  }catch(e){
    document.getElementById('ft').textContent='Connection error - retrying?';
  }
}

tick(); setInterval(tick,1000);
</script>
</body></html>
)rawhtml";

// -----------------------------------------------------------------------------
// HTTP HANDLERS
// -----------------------------------------------------------------------------
static void handleRoot()         { server.send_P(200, "text/html", kDashHtml); }
static void handleApiStatus()    { server.send(200, "application/json", jsonStatus()); }
static void handleApiHistory()   { server.send(200, "application/json", jsonHistory()); }

static void handleAllBalanceOff() {
    autoBalanceEnabled = false;
    allBalanceOff();
    server.send(200, "text/plain", "OK");
}

static void handleAutoOn() {
    autoBalanceEnabled = true;
    server.send(200, "text/plain", "Auto ON");
}

static void handleAutoOff() {
    autoBalanceEnabled = false;
    allBalanceOff();
    server.send(200, "text/plain", "Auto OFF");
}

static void handleBalanceManual() {
    if (!server.hasArg("cell") || !server.hasArg("state")) {
        server.send(400, "text/plain", "?cell=1..6&state=0|1");
        return;
    }
    const int cell  = server.arg("cell").toInt();
    const int state = server.arg("state").toInt();
    if (cell < 1 || cell > 6) { server.send(400, "text/plain", "cell 1..6"); return; }
    autoBalanceEnabled = false;
    setBalance(static_cast<uint8_t>(cell - 1), state != 0);
    server.send(200, "text/plain", "OK");
}

/**
 * @brief GET /calibrate/current
 *
 * Arms the non-blocking calibration routine.
 * Pack MUST be at rest (no load, no charger).
 * Returns immediately - poll /api/status cal_active field to know when done.
 */
static void handleCalibrateCurrentStart() {
    if (calInProgress) {
        server.send(409, "text/plain", "Calibration already running");
        return;
    }
    calAccumulator = 0;
    calSampleCount = 0;
    calInProgress  = true;
    Serial.println("[CAL] Current offset calibration started.");
    server.send(200, "text/plain", "Calibration started - keep pack at rest");
}

// -----------------------------------------------------------------------------
// SERIAL REPORT
// -----------------------------------------------------------------------------
static void printSerialReport() {
    Serial.println("====================================================");
    Serial.printf("Samples  : %u\n",         bms.sampleCounter);
    Serial.printf("Pack     : %.3fV | %.3fA\n", bms.packVoltage, bms.packCurrent);
    Serial.printf("SOC(CC)  : %.2f%% | SOC(V): %.2f%%\n", bms.socPercent, bms.socVoltage);
    Serial.printf("SOH      : %.1f%% | Cycles: %u\n",     bms.sohPercent, bms.cycleCount);
    Serial.printf("Charged  : %.4fAh | Discharged: %.4fAh\n", bms.chargedAh, bms.dischargedAh);
    Serial.printf("CurOffset: %.4fV\n", currentOffsetV);
    for (uint8_t i = 0; i < 6; ++i)
        Serial.printf("Cell %u   : %.3fV BAL=%s\n",
                      i + 1, bms.cellVoltage[i], bms.balanceState[i] ? "ON" : "OFF");
}

// -----------------------------------------------------------------------------
// INIT HELPERS
// -----------------------------------------------------------------------------
static void setupAccessPoint() {
    WiFi.mode(WIFI_AP);
    const bool ok = (strlen(kApPass) >= 8)
        ? WiFi.softAP(kApSsid, kApPass, 1, 0, kApMaxClients)
        : WiFi.softAP(kApSsid);

    if (ok) {
        Serial.println("Access Point started.");
        Serial.printf("  SSID     : %s\n", kApSsid);
        Serial.printf("  Password : %s\n", strlen(kApPass) >= 8 ? kApPass : "(open)");
        Serial.print ("  IP       : "); Serial.println(WiFi.softAPIP());
        Serial.println("  Open http://192.168.4.1 in your browser.");
    } else {
        Serial.println("ERROR: Failed to start Access Point.");
    }
}

static void setupHttpServer() {
    server.on("/",                     handleRoot);
    server.on("/api/status",           handleApiStatus);
    server.on("/api/history",          handleApiHistory);
    server.on("/balance/off",          handleAllBalanceOff);
    server.on("/balance/auto/on",      handleAutoOn);
    server.on("/balance/auto/off",     handleAutoOff);
    server.on("/balance/set",          handleBalanceManual);
    server.on("/calibrate/current",    handleCalibrateCurrentStart);
    server.begin();
    Serial.println("HTTP server started.");
}

static void setupPins() {
    pinMode(kPinMuxS0, OUTPUT);
    pinMode(kPinMuxS1, OUTPUT);
    pinMode(kPinMuxS2, OUTPUT);
    for (uint8_t i = 0; i < 6; ++i) {
        pinMode(kBalancePins[i], OUTPUT);
        digitalWrite(kBalancePins[i], LOW);
        bms.balanceState[i] = false;
    }
    if (kPinStatusLed >= 0) {
        pinMode(kPinStatusLed, OUTPUT);
        digitalWrite(kPinStatusLed, LOW);
    }
}

static void setupAdc() {
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);
}

// -----------------------------------------------------------------------------
// SETUP & LOOP
// -----------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\nESP32 BMS v3.1-hw - Real Hardware Mode - starting?");

    bms.sohPercent = 100.0f;
    for (uint8_t i = 0; i < kSohHistorySize; ++i) sohHistory[i] = 100.0f;

    setupPins();
    setupAdc();
    allBalanceOff();
    setupAccessPoint();
    setupHttpServer();

    // Blocking initial scan - seeds SOC from real hardware before main loop.
    Serial.println("Reading initial ADC values from hardware?");
    for (uint8_t ch = 0; ch < 8; ++ch) {
        setMuxChannel(ch);
        delayMicroseconds(kMuxSettleUs);
        uint32_t acc = 0;
        for (uint8_t s = 0; s < kAdcSamplesPerRead; ++s) acc += analogRead(kPinMuxOut);
        bms.raw[ch]        = static_cast<uint16_t>(acc / kAdcSamplesPerRead);
        bms.adcVoltage[ch] = rawToVoltage(bms.raw[ch]);
        Serial.printf("  ch%u: raw=%4u  adc=%.3fV\n", ch, bms.raw[ch], bms.adcVoltage[ch]);
    }

    processSample();
    Serial.printf("CC SOC seeded from hardware OCV: %.1f%%\n", bms.socPercent);
    Serial.printf("Pack voltage: %.3fV  Current: %.3fA\n", bms.packVoltage, bms.packCurrent);
    Serial.println("Ready. SOH updates after first full discharge cycle.");
    Serial.println("Tip: run GET /calibrate/current while pack is at rest to set zero-current offset.");
}

void loop() {
    // -- Current offset calibration (non-blocking) --------------------------
    if (calInProgress) {
        runCurrentCalibration();
        server.handleClient();
        return; // Skip ADC scanner while calibrating channel 6
    }

    // -- Non-blocking ADC scan ----------------------------------------------
    if (runAdcScanner()) {
        processSample();
        if (kPinStatusLed >= 0) {
            static bool ledState = false;
            ledState = !ledState;
            digitalWrite(kPinStatusLed, ledState);
        }
    }

    // -- Serial report (time-gated) -----------------------------------------
    {
        static uint32_t lastPrintMs = 0;
        const uint32_t  now         = millis();
        if (now - lastPrintMs >= printIntervalMs) {
            lastPrintMs = now;
            printSerialReport();
        }
    }

    // -- HTTP server --------------------------------------------------------
    server.handleClient();
}
