#include "task_display.h"

#include <Arduino.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <esp_sleep.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <math.h>
#include <stdio.h>

#include "bitmaps.h"
#include "board_pins.h"
#include "meter_types.h"

static U8G2_SSD1309_128X64_NONAME0_F_HW_I2C u8g2(U8G2_R0);

static TaskHandle_t s_displayTaskHandle = nullptr;
static volatile bool s_shutdownComplete = false;

static const unsigned char *const kBatteryIcons[7] = {
    image_battery_0_bits,
    image_battery_17_bits,
    image_battery_33_bits,
    image_battery_50_bits,
    image_battery_67_bits,
    image_battery_83_bits,
    image_battery_full_bits
};

enum class ContrastState : uint8_t {
    Unset = 0,
    Bright,
    Dimmed
};

static double sanitizeNonNeg(double v) {
    return (isfinite(v) && v > 0.0) ? v : 0.0;
}

static void formatFiveDigits(double value, char *buf, size_t size) {
    if (buf == nullptr || size == 0) {
        return;
    }

    if (!isfinite(value) || value <= 0.0) {
        snprintf(buf, size, "0.0000");
    } else if (value >= 1000.0) {
        snprintf(buf, size, "%.0f", value);
    } else if (value >= 100.0) {
        snprintf(buf, size, "%.2f", value);
    } else if (value >= 10.0) {
        snprintf(buf, size, "%.3f", value);
    } else if (value >= 1.0) {
        snprintf(buf, size, "%.4f", value);
    } else {
        snprintf(buf, size, "%.5f", value);
    }
}

static void scaleInductance(double inductanceH, char *valBuf, size_t valSize, const char **unitOut) {
    const double cleanH = sanitizeNonNeg(inductanceH);
    double scaled = 0.0;
    const char *unit = "uH";

    if (cleanH >= 1.0) {
        scaled = cleanH;
        unit = "H";
    } else if (cleanH >= 1.0e-3) {
        scaled = cleanH * 1.0e3;
        unit = "mH";
    } else if (cleanH >= 1.0e-6) {
        scaled = cleanH * 1.0e6;
        unit = "uH";
    } else if (cleanH > 0.0) {
        scaled = cleanH * 1.0e9;
        unit = "nH";
    }

    formatFiveDigits(scaled, valBuf, valSize);
    if (unitOut != nullptr) {
        *unitOut = unit;
    }
}

static void scaleFrequency(double freqHz, char *valBuf, size_t valSize, const char **unitOut) {
    const double cleanHz = sanitizeNonNeg(freqHz);
    double scaled = 0.0;
    const char *unit = "Hz";

    if (cleanHz >= 1.0e6) {
        scaled = cleanHz / 1.0e6;
        unit = "MHz";
    } else if (cleanHz >= 1.0e3) {
        scaled = cleanHz / 1.0e3;
        unit = "kHz";
    } else if (cleanHz > 0.0) {
        scaled = cleanHz;
        unit = "Hz";
    }

    formatFiveDigits(scaled, valBuf, valSize);
    if (unitOut != nullptr) {
        *unitOut = unit;
    }
}

static double getEffectiveInductanceH(const MeterSnapshot &snap) {
    if (!snap.validMeasurement && !snap.readingHeld) {
        return 0.0;
    }
    if (isfinite(snap.inductanceH) && snap.inductanceH > 0.0) {
        return snap.inductanceH;
    }
    if (isfinite(snap.inductanceUh) && snap.inductanceUh > 0.0) {
        return snap.inductanceUh * 1.0e-6;
    }
    return 0.0;
}

static double getEffectiveFrequencyHz(const MeterSnapshot &snap) {
    if (!snap.validMeasurement && !snap.readingHeld) {
        return 0.0;
    }
    return sanitizeNonNeg(snap.frequencyHz);
}

static const char *getBankLabel(ActiveCapBank bank) {
    switch (bank) {
        case BANK_5UF:
            return "5uF";
        case BANK_DUAL_FUSED:
            return "DUAL";
        case BANK_100NF:
        default:
            return "100n";
    }
}

static void drawCenteredText(u8g2_uint_t boxX, u8g2_uint_t boxW, u8g2_uint_t baselineY, const char *text) {
    if (text == nullptr) {
        return;
    }
    const u8g2_uint_t w = u8g2.getStrWidth(text);
    const u8g2_uint_t x = (w >= boxW) ? boxX : static_cast<u8g2_uint_t>(boxX + (boxW - w) / 2U);
    u8g2.drawStr(x, baselineY, text);
}

static void formatCompactFreq(double freqHz, char *buf, size_t size) {
    if (buf == nullptr || size == 0U) {
        return;
    }
    const double cleanHz = sanitizeNonNeg(freqHz);
    if (cleanHz <= 0.0) {
        snprintf(buf, size, "--- Hz");
        return;
    }

    double scaled = cleanHz;
    const char *unit = "Hz";
    if (cleanHz >= 1.0e6) {
        scaled = cleanHz / 1.0e6;
        unit = "MHz";
    } else if (cleanHz >= 1.0e3) {
        scaled = cleanHz / 1.0e3;
        unit = "kHz";
    }

    if (scaled >= 1000.0) {
        snprintf(buf, size, ">999MHz");
    } else if (scaled >= 100.0) {
        snprintf(buf, size, "%.1f%s", scaled, unit);
    } else if (scaled >= 10.0) {
        snprintf(buf, size, "%.2f%s", scaled, unit);
    } else {
        snprintf(buf, size, "%.3f%s", scaled, unit);
    }
}

static void drawTopStatusBar(const MeterSnapshot &snap) {
    u8g2.setFont(u8g2_font_5x8_tr);

    char freqBuf[24];
    if (snap.validMeasurement || snap.readingHeld) {
        formatCompactFreq(getEffectiveFrequencyHz(snap), freqBuf, sizeof(freqBuf));
    } else {
        snprintf(freqBuf, sizeof(freqBuf), "--- Hz");
    }
    u8g2.drawStr(2, 10, freqBuf);

    if (snap.cal.zeroEnabled) {
        u8g2.drawBox(55, 2, 19, 10);
        u8g2.setDrawColor(0);
        u8g2.drawStr(57, 10, "REL");
        u8g2.setDrawColor(1);
    }

    u8g2.drawBox(76, 2, 24, 10);
    u8g2.setDrawColor(0);
    drawCenteredText(76U, 24U, 10U, getBankLabel(snap.activeBank));
    u8g2.setDrawColor(1);

    const uint8_t batLevel = (snap.battery.iconLevel > 6U) ? 6U : snap.battery.iconLevel;
    u8g2.drawXBM(103, 0, 24, 16, kBatteryIcons[batLevel]);

    u8g2.drawLine(0, 15, 128, 15);
}

static void drawSoftkeyBar(const char *k1, bool inv1, const char *k2, bool inv2, const char *k3, bool inv3) {
    struct SoftkeyCell {
        u8g2_uint_t x;
        u8g2_uint_t w;
        const char *label;
        bool inv;
    };

    const SoftkeyCell cells[3] = {
        {1U, 41U, k1, inv1},
        {43U, 42U, k2, inv2},
        {86U, 42U, k3, inv3}
    };

    u8g2.drawLine(0, 50, 128, 50);
    u8g2.drawLine(42, 50, 42, 63);
    u8g2.drawLine(85, 50, 85, 63);
    u8g2.setFont(u8g2_font_5x8_tr);

    for (size_t i = 0; i < 3U; ++i) {
        if (cells[i].inv) {
            u8g2.drawBox(cells[i].x, 51, cells[i].w, 13);
            u8g2.setDrawColor(0);
        }
        drawCenteredText(cells[i].x, cells[i].w, 60U, cells[i].label);
        if (cells[i].inv) {
            u8g2.setDrawColor(1);
        }
    }
}

static void renderMainPage(const MeterSnapshot &snap) {
    drawTopStatusBar(snap);

    if (snap.mode == MODE_SINGLE && !snap.singleMeasurementDone) {
        u8g2.setFont(u8g2_font_t0_22b_tr);
        drawCenteredText(0U, 128U, 35U, "READY");

        u8g2.setFont(u8g2_font_5x8_tr);
        drawCenteredText(0U, 128U, 46U, "Tap TRIG to measure");
    } else if (snap.mode == MODE_SINGLE && !snap.validMeasurement) {
        u8g2.drawXBM(16, 23, 10, 16, image_cross_small_bits);
        u8g2.setFont(u8g2_font_t0_14b_tr);
        u8g2.drawStr(32, 36, "Open / Retry");
    } else {
        char indStr[16];
        const char *indUnit = "uH";
        scaleInductance(getEffectiveInductanceH(snap), indStr, sizeof(indStr), &indUnit);

        u8g2.setFont(u8g2_font_t0_22b_tr);
        const u8g2_uint_t valW = u8g2.getStrWidth(indStr);
        const u8g2_uint_t valX = (valW >= 92U) ? 2U : static_cast<u8g2_uint_t>(94U - valW);
        u8g2.drawStr(valX, 37, indStr);

        u8g2.setFont(u8g2_font_t0_18_tr);
        u8g2.drawStr(97, 37, indUnit);

        u8g2.drawFrame(4, 41, 76, 6);
        const bool hasSignal = snap.validMeasurement || snap.readingHeld;
        const uint16_t clampedCycles = hasSignal
            ? ((snap.ringCycles > 24U) ? 24U : snap.ringCycles)
            : 0U;
        const u8g2_uint_t fillW = static_cast<u8g2_uint_t>((static_cast<uint32_t>(clampedCycles) * 72U) / 24U);
        if (fillW > 0U) {
            u8g2.drawBox(6, 43, fillW, 2);
        }

        char qBuf[20];
        if (hasSignal) {
            const double qEst = sanitizeNonNeg(static_cast<double>(snap.qEstimate));
            if (qEst < 10.0) {
                snprintf(qBuf, sizeof(qBuf), "Q:%.1f", qEst);
            } else {
                snprintf(qBuf, sizeof(qBuf), "Q:%.0f", qEst);
            }
        } else {
            snprintf(qBuf, sizeof(qBuf), "OPEN");
        }
        u8g2.setFont(u8g2_font_5x8_tr);
        u8g2.drawStr(84, 47, qBuf);
    }

    if (snap.mode == MODE_SINGLE) {
        drawSoftkeyBar("VIEW", false, "1-SHOT", false, "TRIG", false);
    } else {
        drawSoftkeyBar("VIEW", false, "CONT", false, "HOLD", snap.readingHeld);
    }
}

static void renderStatsPage(const MeterSnapshot &snap) {
    char indStr[16];
    char freqStr[16];
    const char *indUnit = "uH";
    const char *freqUnit = "Hz";

    scaleInductance(getEffectiveInductanceH(snap), indStr, sizeof(indStr), &indUnit);
    scaleFrequency(getEffectiveFrequencyHz(snap), freqStr, sizeof(freqStr), &freqUnit);

    char leftHeader[32];
    char rightHeader[32];
    snprintf(leftHeader, sizeof(leftHeader), "L:%s%s", indStr, indUnit);
    snprintf(rightHeader, sizeof(rightHeader), "%s%s", freqStr, freqUnit);

    u8g2.setFont(u8g2_font_6x10_tr);
    if (u8g2.getStrWidth(leftHeader) + u8g2.getStrWidth(rightHeader) + 4U > 124U) {
        u8g2.setFont(u8g2_font_5x8_tr);
    }
    const u8g2_uint_t rightW = u8g2.getStrWidth(rightHeader);
    const u8g2_uint_t rightX = (rightW < 126U) ? static_cast<u8g2_uint_t>(126U - rightW) : 2U;
    u8g2.drawStr(2, 10, leftHeader);
    u8g2.drawStr(rightX, 10, rightHeader);
    u8g2.drawLine(0, 13, 128, 13);

    const double qEst = sanitizeNonNeg(static_cast<double>(snap.qEstimate));
    const double z0 = sanitizeNonNeg(static_cast<double>(snap.impedanceZ0));
    const double dutyPct = sanitizeNonNeg(snap.dutyCyclePct);
    const double jitterPpm = sanitizeNonNeg(snap.jitterPpm);
    const char *bankStr = getBankLabel(snap.activeBank);

    char lineBuf[64];
    u8g2.setFont(u8g2_font_5x8_tr);

    snprintf(lineBuf, sizeof(lineBuf), "Rings:%u Q:%.1f [%s]",
             static_cast<unsigned>(snap.ringCycles), qEst, bankStr);
    if (u8g2.getStrWidth(lineBuf) > 124U) {
        snprintf(lineBuf, sizeof(lineBuf), "Rings:%u Q:%.0f [%s]",
                 static_cast<unsigned>(snap.ringCycles), qEst, bankStr);
    }
    u8g2.drawStr(2, 23, lineBuf);

    snprintf(lineBuf, sizeof(lineBuf), "Z0:%.1fR  Duty:%.1f%%", z0, dutyPct);
    u8g2.drawStr(2, 34, lineBuf);

    snprintf(lineBuf, sizeof(lineBuf), "Jit:%.0f ppm", jitterPpm);
    u8g2.drawStr(2, 45, lineBuf);

    if (snap.validMeasurement && snap.ringCycles < 3U) {
        static constexpr char kLowQ[] = "[LOW Q]";
        const u8g2_uint_t textW = u8g2.getStrWidth(kLowQ);
        const u8g2_uint_t boxW = static_cast<u8g2_uint_t>(textW + 4U);
        const u8g2_uint_t boxX = static_cast<u8g2_uint_t>(126U - boxW);
        u8g2.drawBox(boxX, 38, boxW, 10);
        u8g2.setDrawColor(0);
        u8g2.drawStr(static_cast<u8g2_uint_t>(boxX + 2U), 45, kLowQ);
        u8g2.setDrawColor(1);
    } else {
        static constexpr char kGood[] = "[GOOD]";
        const u8g2_uint_t textW = u8g2.getStrWidth(kGood);
        u8g2.drawStr(static_cast<u8g2_uint_t>(126U - textW), 45, kGood);
    }

    const bool holdInv = (snap.mode != MODE_SINGLE) && snap.readingHeld;
    drawSoftkeyBar("VIEW", false,
                   (snap.mode == MODE_SINGLE) ? "1-SHOT" : "CONT", false,
                   (snap.mode == MODE_SINGLE) ? "TRIG" : "HOLD", holdInv);
}

static void renderCalInfoPage(const MeterSnapshot &snap) {
    u8g2.setFont(u8g2_font_6x10_tr);
    drawCenteredText(0U, 128U, 10U, "SYSTEM & CALIBRATION");
    u8g2.drawLine(0, 13, 128, 13);

    const double cLoNf = sanitizeNonNeg(snap.cal.capLowF) * 1.0e9;
    const double cHiUf = sanitizeNonNeg(snap.cal.capHighF) * 1.0e6;
    const double lZeroUh = isfinite(snap.cal.zeroOffsetH) ? (snap.cal.zeroOffsetH * 1.0e6) : 0.0;
    const double vBat = sanitizeNonNeg(static_cast<double>(snap.battery.voltage));
    const unsigned pct = static_cast<unsigned>(snap.battery.percent);

    char lineBuf[64];
    u8g2.setFont(u8g2_font_5x8_tr);

    snprintf(lineBuf, sizeof(lineBuf), "Clo:%.1fnF Chi:%.3fuF", cLoNf, cHiUf);
    u8g2.drawStr(2, 23, lineBuf);

    char zeroBuf[32];
    if (snap.cal.zeroEnabled) {
        snprintf(zeroBuf, sizeof(zeroBuf), "%.3f uH", lZeroUh);
    } else {
        snprintf(zeroBuf, sizeof(zeroBuf), "OFF (Hold TRIG)");
    }
    snprintf(lineBuf, sizeof(lineBuf), "Zero:%s", zeroBuf);
    u8g2.drawStr(2, 34, lineBuf);

    snprintf(lineBuf, sizeof(lineBuf), "Bat:%.2fV(%u%%) [%s]",
             vBat, pct, snap.relayHighActive ? "5uF" : "100n");
    u8g2.drawStr(2, 45, lineBuf);

    drawSoftkeyBar("VIEW", false,
                   (snap.mode == MODE_SINGLE) ? "1-SHOT" : "CONT", false,
                   "ZERO*", snap.cal.zeroEnabled);
}

static const char *getToastMessage(ToastType toast) {
    switch (toast) {
        case TOAST_ZERO_SET:
            return "ZERO NULL SET";
        case TOAST_ZERO_CLEARED:
            return "ZERO CLEARED";
        case TOAST_HOLD_ON:
            return "HOLD FROZEN";
        case TOAST_HOLD_OFF:
        case TOAST_MODE_CONT:
            return "LIVE CONT MODE";
        case TOAST_MODE_SINGLE:
            return "SINGLE 1-SHOT";
        case TOAST_SAMPLING:
            return "SAMPLING...";
        case TOAST_NONE:
        default:
            return nullptr;
    }
}

static void renderToastOverlay(const MeterSnapshot &snap) {
    if (snap.toast == TOAST_NONE) {
        return;
    }

    const uint32_t nowMs = static_cast<uint32_t>(millis());
    if (snap.toast != TOAST_SAMPLING &&
        static_cast<int32_t>(snap.toastUntilMs - nowMs) <= 0) {
        return;
    }

    const char *msg = getToastMessage(snap.toast);
    if (msg == nullptr) {
        return;
    }

    u8g2.setDrawColor(0);
    u8g2.drawBox(14, 18, 100, 24);
    u8g2.setDrawColor(1);
    u8g2.drawFrame(14, 18, 100, 24);
    u8g2.drawFrame(16, 20, 96, 20);

    u8g2.setFont(u8g2_font_6x10_tr);
    drawCenteredText(14U, 100U, 33U, msg);
}

static void renderAboutScreen() {
    u8g2.drawXBM(70, 1, 56, 48, image_DolphinCommon_bits);

    u8g2.setFont(u8g2_font_6x10_tr);
    u8g2.drawStr(5, 12, "Abareta");
    u8g2.drawStr(5, 23, "Aycardo");
    u8g2.drawStr(5, 35, "Fernandez");
    u8g2.drawStr(5, 46, "Morales");
    u8g2.drawStr(5, 57, "Tizon");

    u8g2.setFont(u8g2_font_t0_12b_tr);
    u8g2.drawStr(78, 59, "01-2025");

    u8g2.setFont(u8g2_font_4x6_tr);
    u8g2.drawStr(4, 62, "Tap:Back Hold:Rst");
}

[[noreturn]] static void executeShutdownSequence() {
    u8g2.clearBuffer();
    u8g2.setFontMode(1);
    u8g2.setBitmapMode(1);
    u8g2.setDrawColor(1);

    u8g2.setFont(u8g2_font_6x13_tr);
    u8g2.drawStr(66, 29, "Shutting ");
    u8g2.drawStr(66, 43, "Down...");
    u8g2.drawXBM(5, 5, 49, 54, image_dolph_cry_bits);
    u8g2.sendBuffer();

    vTaskDelay(pdMS_TO_TICKS(900));

    u8g2.clearBuffer();
    u8g2.sendBuffer();
    u8g2.setPowerSave(1);

    s_shutdownComplete = true;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

static void displayTask(void *pvParameters) {
    (void)pvParameters;

    Wire.begin(BoardPins::PIN_I2C_SDA, BoardPins::PIN_I2C_SCL);
    Wire.setClock(BoardPins::I2C_BUS_FREQ_HZ);
    u8g2.setBusClock(BoardPins::I2C_BUS_FREQ_HZ);
    u8g2.begin();

    if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0) {
        u8g2.clearBuffer();
        u8g2.setFontMode(1);
        u8g2.setBitmapMode(1);
        u8g2.drawXBM(57, 12, 11, 16, image_hour_glass_75_bits);
        u8g2.setFont(u8g2_font_6x10_tr);
        u8g2.drawStr(29, 43, "Waking up...");
        u8g2.sendBuffer();
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    u8g2.clearBuffer();
    u8g2.setFontMode(1);
    u8g2.setBitmapMode(1);
    u8g2.drawXBM(7, 0, 114, 64, image_logo_bits);
    u8g2.sendBuffer();
    vTaskDelay(pdMS_TO_TICKS(900));

    MeterSnapshot snap{};
    snap.state = STATE_NORMAL;
    snap.mode = MODE_CONTINUOUS;
    snap.activeBank = BANK_100NF;
    snap.relayHighActive = false;
    snap.page = PAGE_MAIN;
    snap.validMeasurement = false;
    snap.singleMeasurementDone = false;
    snap.readingHeld = false;
    snap.impedanceZ0 = 0.0f;
    snap.cal.capLowF = MeterConfig::DEFAULT_CAP_LOW_F;
    snap.cal.capHighF = MeterConfig::DEFAULT_CAP_HIGH_F;
    snap.cal.zeroOffsetH = 0.0;
    snap.cal.zeroEnabled = false;
    snap.battery.voltage = 0.0f;
    snap.battery.percent = 0;
    snap.battery.iconLevel = 6;
    snap.battery.criticalLow = false;
    snap.toast = TOAST_NONE;
    snap.toastUntilMs = 0;
    snap.lastActivityMs = static_cast<uint32_t>(millis());

    ContrastState contrastState = ContrastState::Unset;
    const TickType_t frameTicks = pdMS_TO_TICKS(50);
    TickType_t lastWakeTick = xTaskGetTickCount();

    for (;;) {
        if (g_meterMailbox != nullptr) {
            xQueuePeek(g_meterMailbox, &snap, 0);
        }
        if (g_batteryMailbox != nullptr) {
            BatteryStatus bat{};
            if (xQueuePeek(g_batteryMailbox, &bat, 0) == pdTRUE) {
                snap.battery = bat;
            }
        }

        if (snap.state == STATE_SHUTTING_DOWN) {
            executeShutdownSequence();
        }

        const uint32_t nowMs = millis();
        const bool shouldDim =
            (nowMs >= snap.lastActivityMs) &&
            ((nowMs - snap.lastActivityMs) >= MeterConfig::OLED_DIM_TIMEOUT_MS);
        const ContrastState targetContrast =
            shouldDim ? ContrastState::Dimmed : ContrastState::Bright;

        if (targetContrast != contrastState) {
            u8g2.setContrast(shouldDim ? 15U : 255U);
            contrastState = targetContrast;
        }

        u8g2.clearBuffer();
        u8g2.setFontMode(1);
        u8g2.setBitmapMode(1);
        u8g2.setDrawColor(1);

        if (snap.state == STATE_ABOUT) {
            renderAboutScreen();
        } else {
            switch (snap.page) {
                case PAGE_STATS:
                    renderStatsPage(snap);
                    break;
                case PAGE_CAL_INFO:
                    renderCalInfoPage(snap);
                    break;
                case PAGE_MAIN:
                case PAGE_COUNT:
                default:
                    renderMainPage(snap);
                    break;
            }
            renderToastOverlay(snap);
        }

        u8g2.sendBuffer();

        const TickType_t nowTick = xTaskGetTickCount();
        if ((nowTick - lastWakeTick) >= frameTicks) {
            lastWakeTick = nowTick;
            vTaskDelay(pdMS_TO_TICKS(5));
        } else {
            vTaskDelayUntil(&lastWakeTick, frameTicks);
        }
    }
}

void startDisplayTask() {
    if (s_displayTaskHandle != nullptr) {
        return;
    }
    s_shutdownComplete = false;
    xTaskCreatePinnedToCore(
        displayTask,
        "DisplayTask",
        4096,
        nullptr,
        2,
        &s_displayTaskHandle,
        0);
}

bool displayIsShutdownComplete() {
    return s_shutdownComplete;
}
