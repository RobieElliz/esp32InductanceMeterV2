#include "task_power.h"

#include "board_pins.h"
#include "meter_types.h"
#include "task_display.h"

#include <Arduino.h>
#include <Preferences.h>
#include <esp_sleep.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <ctype.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

namespace {

constexpr BaseType_t POWER_TASK_CORE = 0;
constexpr UBaseType_t POWER_TASK_PRIORITY = 1;
constexpr uint32_t POWER_TASK_STACK_BYTES = 4096;

constexpr TickType_t POWER_LOOP_PERIOD_TICKS = pdMS_TO_TICKS(20);
constexpr uint32_t BATT_SAMPLE_PERIOD_MS = 200;
constexpr uint32_t CSV_STREAM_PERIOD_MS = 200;
constexpr uint32_t SHUTDOWN_WAIT_TIMEOUT_MS = 1500;
constexpr uint32_t SHUTDOWN_POLL_MS = 50;
constexpr uint32_t SLEEP_CMD_RETRY_MS = 2000;

constexpr uint8_t BATT_OVERSAMPLE_COUNT = 16;
constexpr float BATT_PRESENT_MIN_V = 1.50f;
constexpr float BATT_EMA_ALPHA = 0.2f;

constexpr char NVS_NAMESPACE[] = "ind_meter";
constexpr double CAL_LOW_MIN_F = 1e-9;
constexpr double CAL_LOW_MAX_F = 1e-5;
constexpr double CAL_HIGH_MIN_F = 1e-7;
constexpr double CAL_HIGH_MAX_F = 1e-3;
constexpr double ZERO_OFFSET_MIN_H = 0.0;
constexpr double ZERO_OFFSET_MAX_H = 1e-2;

// 7-step 18650 Li-Ion LUT: thresholds separating levels 0..6 and corresponding percentages.
constexpr float kBattThresholdsV[6] = {3.25f, 3.48f, 3.64f, 3.78f, 3.92f, 4.05f};
constexpr uint8_t kBattStepPercent[7] = {0, 17, 33, 50, 67, 83, 100};

struct BatteryTracker {
    float vbatEma;
    bool emaInitialized;
    uint8_t iconLevel;
    bool levelInitialized;
    bool lowBattActive;
    uint32_t lowBattStartMs;
};

struct CliState {
    char lineBuf[96];
    size_t lineLen;
    bool lineOverflow;
    bool streamEnabled;
    uint32_t lastStreamMs;
    CalibrationData shadowCal;
};

TaskHandle_t s_powerTaskHandle = nullptr;

bool sendCommand(CommandType type, uint8_t param = 0) {
    if (g_cmdQueue == nullptr) {
        return false;
    }
    AppCommand cmd{};
    cmd.type = type;
    cmd.param = param;
    cmd.timestampMs = static_cast<uint32_t>(millis());
    return xQueueSend(g_cmdQueue, &cmd, pdMS_TO_TICKS(10)) == pdTRUE;
}

void drainNvsSaveQueue(CalibrationData &shadowCal) {
    if (g_nvsSaveQueue == nullptr) {
        return;
    }
    CalibrationData pending{};
    while (xQueueReceive(g_nvsSaveQueue, &pending, 0) == pdTRUE) {
        powerSaveCalibration(pending);
        shadowCal = pending;
    }
}

void applyAndSaveCalibration(const CalibrationData &cal) {
    powerSaveCalibration(cal);
    if (g_calUpdateMailbox != nullptr) {
        xQueueOverwrite(g_calUpdateMailbox, &cal);
    }
    sendCommand(CMD_RELOAD_CAL);
}

void updateBattery(BatteryTracker &tracker, BatteryStatus &outStatus) {
    uint32_t mvSum = 0;
    for (uint8_t i = 0; i < BATT_OVERSAMPLE_COUNT; ++i) {
        mvSum += analogReadMilliVolts(BoardPins::PIN_BATT_ADC);
    }
    const float avgMv = static_cast<float>(mvSum) / static_cast<float>(BATT_OVERSAMPLE_COUNT);
    const float rawV = (avgMv * 0.001f) * BoardPins::BATT_DIVIDER_RATIO;

    if (!tracker.emaInitialized) {
        tracker.vbatEma = rawV;
        tracker.emaInitialized = true;
    } else {
        tracker.vbatEma = (BATT_EMA_ALPHA * rawV) + ((1.0f - BATT_EMA_ALPHA) * tracker.vbatEma);
    }

    const float v = tracker.vbatEma;
    if (!tracker.levelInitialized) {
        uint8_t lvl = 0;
        for (uint8_t i = 0; i < 6; ++i) {
            if (v >= kBattThresholdsV[i]) {
                lvl = static_cast<uint8_t>(i + 1);
            }
        }
        tracker.iconLevel = lvl;
        tracker.levelInitialized = true;
    } else {
        while (tracker.iconLevel < 6 &&
               v >= (kBattThresholdsV[tracker.iconLevel] + MeterConfig::BATT_HYST_V)) {
            ++tracker.iconLevel;
        }
        while (tracker.iconLevel > 0 &&
               v < (kBattThresholdsV[tracker.iconLevel - 1] - MeterConfig::BATT_HYST_V)) {
            --tracker.iconLevel;
        }
    }

    outStatus.voltage = v;
    outStatus.iconLevel = tracker.iconLevel;
    outStatus.percent = kBattStepPercent[tracker.iconLevel];
    outStatus.criticalLow = (v > BATT_PRESENT_MIN_V) && (v < MeterConfig::BATT_EMPTY_V);

    if (g_batteryMailbox != nullptr) {
        xQueueOverwrite(g_batteryMailbox, &outStatus);
    }
}

void enterDeepSleepSequence(CalibrationData &shadowCal) {
    const uint32_t waitStartMs = static_cast<uint32_t>(millis());
    while (!displayIsShutdownComplete() &&
           (static_cast<uint32_t>(millis()) - waitStartMs) < SHUTDOWN_WAIT_TIMEOUT_MS) {
        drainNvsSaveQueue(shadowCal);
        vTaskDelay(pdMS_TO_TICKS(SHUTDOWN_POLL_MS));
    }
    drainNvsSaveQueue(shadowCal);

    pinMode(BoardPins::PIN_RELAY_CAP, OUTPUT);
    digitalWrite(BoardPins::PIN_RELAY_CAP, LOW);
    ledcWrite(BoardPins::LEDC_CHANNEL, 0);

    esp_sleep_enable_ext0_wakeup(BoardPins::GPIO_BUTTON, 0);
    Serial.flush();
    esp_deep_sleep_start();
}

const char *stateToStr(DeviceState state) {
    switch (state) {
    case STATE_NORMAL:
        return "NORMAL";
    case STATE_ABOUT:
        return "ABOUT";
    case STATE_SHUTTING_DOWN:
        return "SHUTDOWN";
    default:
        return "UNKNOWN";
    }
}

const char *modeToStr(MeasureMode mode) {
    return (mode == MODE_SINGLE) ? "SINGLE" : "CONT";
}

const char *rangeToCsvStr(const MeterSnapshot &snap) {
    switch (snap.activeBank) {
    case BANK_100NF:
        return "AUTO-100nF";
    case BANK_5UF:
        return "AUTO-5uF";
    case BANK_DUAL_FUSED:
        return "AUTO-DUAL";
    default:
        return "UNKNOWN";
    }
}

const char *pageToStr(DisplayPage page) {
    switch (page) {
    case PAGE_MAIN:
        return "MAIN";
    case PAGE_STATS:
        return "STATS";
    case PAGE_CAL_INFO:
        return "CAL_INFO";
    default:
        return "UNKNOWN";
    }
}

bool parseDoubleStrict(const char *str, double &outVal) {
    if (str == nullptr || *str == '\0') {
        return false;
    }
    char *endPtr = nullptr;
    const double val = strtod(str, &endPtr);
    if (endPtr == str || *endPtr != '\0' || !isfinite(val)) {
        return false;
    }
    outVal = val;
    return true;
}

void printHelp() {
    Serial.println("Commands:");
    Serial.println("  help                - Show this help");
    Serial.println("  status              - Print meter, calibration, and battery status");
    Serial.println("  stream on|off       - Enable/disable 200 ms CSV telemetry stream");
    Serial.println("  zero                - Zero/REL offset using current reading");
    Serial.println("  zero clear          - Clear zero offset and save to NVS");
    Serial.println("  cal low <nF>        - Set 100nF bank calibration [1..10000 nF]");
    Serial.println("  cal high <uF>       - Set 5uF bank calibration [0.1..1000 uF]");
    Serial.println("  cal reset           - Reset calibration & zero offset to defaults");
    Serial.println("  mode cont|single    - Set measurement mode");
    Serial.println("  page                - Cycle display page");
    Serial.println("  sleep               - Enter deep sleep");
    Serial.println("  reboot              - Reboot device");
}

void printStatus(const CliState &cli) {
    MeterSnapshot snap{};
    bool hasSnap = false;
    if (g_meterMailbox != nullptr) {
        hasSnap = (xQueuePeek(g_meterMailbox, &snap, 0) == pdTRUE);
    }

    BatteryStatus batt{};
    bool hasBatt = false;
    if (g_batteryMailbox != nullptr) {
        hasBatt = (xQueuePeek(g_batteryMailbox, &batt, 0) == pdTRUE);
    }
    if (!hasBatt && hasSnap) {
        batt = snap.battery;
        hasBatt = true;
    }

    const CalibrationData &cal = hasSnap ? snap.cal : cli.shadowCal;

    char buf[160];
    if (hasSnap) {
        snprintf(buf, sizeof(buf),
                 "state=%s mode=%s range=%s page=%s valid=%d held=%d done=%d",
                 stateToStr(snap.state),
                 modeToStr(snap.mode),
                 rangeToCsvStr(snap),
                 pageToStr(snap.page),
                 snap.validMeasurement ? 1 : 0,
                 snap.readingHeld ? 1 : 0,
                 snap.singleMeasurementDone ? 1 : 0);
        Serial.println(buf);

        snprintf(buf, sizeof(buf),
                 "meas: freq=%.2f Hz L=%.4f uH Z0=%.1f Ohm rings=%u q=%.2f jitter=%.1f ppm duty=%.1f%%",
                 snap.validMeasurement ? snap.frequencyHz : 0.0,
                 snap.validMeasurement ? snap.inductanceUh : 0.0,
                 static_cast<double>(snap.validMeasurement ? snap.impedanceZ0 : 0.0f),
                 static_cast<unsigned int>(snap.validMeasurement ? snap.ringCycles : 0U),
                 static_cast<double>(snap.validMeasurement ? snap.qEstimate : 0.0f),
                 snap.validMeasurement ? snap.jitterPpm : 0.0,
                 snap.validMeasurement ? snap.dutyCyclePct : 0.0);
        Serial.println(buf);
    } else {
        Serial.println("state=UNAVAILABLE");
    }

    snprintf(buf, sizeof(buf),
             "cal: low=%.4f nF high=%.5f uF zero=%.4f uH (%s)",
             cal.capLowF * 1e9,
             cal.capHighF * 1e6,
             cal.zeroOffsetH * 1e6,
             cal.zeroEnabled ? "ON" : "OFF");
    Serial.println(buf);

    if (hasBatt) {
        snprintf(buf, sizeof(buf),
                 "batt: %.3f V %u%% level=%u/6 crit=%d stream=%s",
                 static_cast<double>(batt.voltage),
                 static_cast<unsigned int>(batt.percent),
                 static_cast<unsigned int>(batt.iconLevel),
                 batt.criticalLow ? 1 : 0,
                 cli.streamEnabled ? "ON" : "OFF");
        Serial.println(buf);
    }
}

void printCsvRow(uint32_t nowMs, const MeterSnapshot &snap, const BatteryStatus &batt) {
    char buf[160];
    const double freqHz = snap.validMeasurement ? snap.frequencyHz : 0.0;
    const double indUh = snap.validMeasurement ? snap.inductanceUh : 0.0;
    const unsigned int rings = static_cast<unsigned int>(snap.validMeasurement ? snap.ringCycles : 0U);
    const double qEst = static_cast<double>(snap.validMeasurement ? snap.qEstimate : 0.0f);
    const double jitterPpm = snap.validMeasurement ? snap.jitterPpm : 0.0;

    snprintf(buf, sizeof(buf),
             "%lu,%s,%s,%.2f,%.4f,%u,%.2f,%.1f,%.3f,%u",
             static_cast<unsigned long>(nowMs),
             modeToStr(snap.mode),
             rangeToCsvStr(snap),
             freqHz,
             indUh,
             rings,
             qEst,
             jitterPpm,
             static_cast<double>(batt.voltage),
             static_cast<unsigned int>(batt.percent));
    Serial.println(buf);
}

void handleCliLine(char *line, CliState &cli) {
    char *tokens[4] = {nullptr, nullptr, nullptr, nullptr};
    size_t tokenCount = 0;

    char *cursor = line;
    while (*cursor != '\0') {
        while (*cursor != '\0' && isspace(static_cast<unsigned char>(*cursor))) {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        if (tokenCount < 4) {
            tokens[tokenCount++] = cursor;
        } else {
            ++tokenCount;
            break;
        }
        while (*cursor != '\0' && !isspace(static_cast<unsigned char>(*cursor))) {
            ++cursor;
        }
        if (*cursor != '\0') {
            *cursor++ = '\0';
        }
    }

    if (tokenCount == 0) {
        return;
    }

    const char *cmd = tokens[0];

    if (strcasecmp(cmd, "help") == 0 && tokenCount == 1) {
        printHelp();
        return;
    }

    if (strcasecmp(cmd, "status") == 0 && tokenCount == 1) {
        printStatus(cli);
        return;
    }

    if (strcasecmp(cmd, "stream") == 0 && tokenCount == 2) {
        if (strcasecmp(tokens[1], "on") == 0) {
            cli.streamEnabled = true;
            cli.lastStreamMs = static_cast<uint32_t>(millis()) - CSV_STREAM_PERIOD_MS;
            Serial.println("ms,mode,range,freq_hz,L_uH,rings,q_est,jitter_ppm,vbat_v,batt_pct");
            return;
        }
        if (strcasecmp(tokens[1], "off") == 0) {
            cli.streamEnabled = false;
            Serial.println("OK stream off");
            return;
        }
        Serial.println("ERR: usage: stream on|off");
        return;
    }

    if (strcasecmp(cmd, "zero") == 0) {
        if (tokenCount == 1) {
            Serial.println(sendCommand(CMD_ZERO_CALIBRATE) ? "OK zero" : "ERR: cmd queue full");
            return;
        }
        if (tokenCount == 2 && strcasecmp(tokens[1], "clear") == 0) {
            cli.shadowCal.zeroOffsetH = 0.0;
            cli.shadowCal.zeroEnabled = false;
            applyAndSaveCalibration(cli.shadowCal);
            Serial.println("OK zero clear");
            return;
        }
        Serial.println("ERR: usage: zero [clear]");
        return;
    }

    if (strcasecmp(cmd, "cal") == 0) {
        if (tokenCount == 3 && strcasecmp(tokens[1], "low") == 0) {
            double valNf = 0.0;
            if (!parseDoubleStrict(tokens[2], valNf)) {
                Serial.println("ERR: invalid numeric value");
                return;
            }
            const double capF = valNf * 1e-9;
            if (!isfinite(capF) || capF < CAL_LOW_MIN_F || capF > CAL_LOW_MAX_F) {
                Serial.println("ERR: cal low <nF> must be in [1.0, 10000.0] nF");
                return;
            }
            cli.shadowCal.capLowF = capF;
            applyAndSaveCalibration(cli.shadowCal);
            char msg[64];
            snprintf(msg, sizeof(msg), "OK cal low=%.4f nF", cli.shadowCal.capLowF * 1e9);
            Serial.println(msg);
            return;
        }

        if (tokenCount == 3 && strcasecmp(tokens[1], "high") == 0) {
            double valUf = 0.0;
            if (!parseDoubleStrict(tokens[2], valUf)) {
                Serial.println("ERR: invalid numeric value");
                return;
            }
            const double capF = valUf * 1e-6;
            if (!isfinite(capF) || capF < CAL_HIGH_MIN_F || capF > CAL_HIGH_MAX_F) {
                Serial.println("ERR: cal high <uF> must be in [0.1, 1000.0] uF");
                return;
            }
            cli.shadowCal.capHighF = capF;
            applyAndSaveCalibration(cli.shadowCal);
            char msg[64];
            snprintf(msg, sizeof(msg), "OK cal high=%.5f uF", cli.shadowCal.capHighF * 1e6);
            Serial.println(msg);
            return;
        }

        if (tokenCount == 2 && strcasecmp(tokens[1], "reset") == 0) {
            cli.shadowCal.capLowF = MeterConfig::DEFAULT_CAP_LOW_F;
            cli.shadowCal.capHighF = MeterConfig::DEFAULT_CAP_HIGH_F;
            cli.shadowCal.zeroOffsetH = 0.0;
            cli.shadowCal.zeroEnabled = false;
            applyAndSaveCalibration(cli.shadowCal);
            Serial.println("OK cal reset");
            return;
        }

        Serial.println("ERR: usage: cal low <nF> | cal high <uF> | cal reset");
        return;
    }

    if (strcasecmp(cmd, "mode") == 0 && tokenCount == 2) {
        if (strcasecmp(tokens[1], "cont") == 0 || strcasecmp(tokens[1], "continuous") == 0) {
            Serial.println(sendCommand(CMD_SET_MODE, static_cast<uint8_t>(MODE_CONTINUOUS))
                               ? "OK mode cont"
                               : "ERR: cmd queue full");
            return;
        }
        if (strcasecmp(tokens[1], "single") == 0) {
            Serial.println(sendCommand(CMD_SET_MODE, static_cast<uint8_t>(MODE_SINGLE))
                               ? "OK mode single"
                               : "ERR: cmd queue full");
            return;
        }
        Serial.println("ERR: usage: mode cont|single");
        return;
    }

    if (strcasecmp(cmd, "page") == 0 && tokenCount == 1) {
        Serial.println(sendCommand(CMD_CYCLE_PAGE) ? "OK page" : "ERR: cmd queue full");
        return;
    }

    if (strcasecmp(cmd, "sleep") == 0 && tokenCount == 1) {
        Serial.println(sendCommand(CMD_ENTER_SLEEP) ? "OK sleep" : "ERR: cmd queue full");
        return;
    }

    if (strcasecmp(cmd, "reboot") == 0 && tokenCount == 1) {
        drainNvsSaveQueue(cli.shadowCal);
        pinMode(BoardPins::PIN_RELAY_CAP, OUTPUT);
        digitalWrite(BoardPins::PIN_RELAY_CAP, LOW);
        ledcWrite(BoardPins::LEDC_CHANNEL, 0);
        Serial.println("OK reboot");
        Serial.flush();
        ESP.restart();
        return;
    }

    Serial.println("ERR: unknown command (type 'help')");
}

void pollCliSerial(CliState &cli) {
    while (Serial.available() > 0) {
        const int chInt = Serial.read();
        if (chInt < 0) {
            break;
        }
        const char ch = static_cast<char>(chInt);
        if (ch == '\r' || ch == '\n') {
            if (cli.lineOverflow) {
                cli.lineLen = 0;
                cli.lineOverflow = false;
                Serial.println("ERR: line too long");
            } else if (cli.lineLen > 0) {
                cli.lineBuf[cli.lineLen] = '\0';
                cli.lineLen = 0;
                handleCliLine(cli.lineBuf, cli);
            }
        } else if (ch == '\b' || ch == 0x7F) {
            if (!cli.lineOverflow && cli.lineLen > 0) {
                --cli.lineLen;
            }
        } else if (!cli.lineOverflow) {
            if (cli.lineLen < (sizeof(cli.lineBuf) - 1)) {
                cli.lineBuf[cli.lineLen++] = ch;
            } else {
                cli.lineOverflow = true;
            }
        }
    }
}

void powerCliTaskFn(void *pvParameters) {
    (void)pvParameters;

    analogReadResolution(12);
    analogSetPinAttenuation(BoardPins::PIN_BATT_ADC, ADC_11db);

    BatteryTracker battTracker{};
    BatteryStatus battStatus{};
    updateBattery(battTracker, battStatus);

    CliState cli{};
    powerLoadCalibration(cli.shadowCal);

    uint32_t lastBattMs = static_cast<uint32_t>(millis());
    cli.lastStreamMs = lastBattMs;

    bool sleepCmdSent = false;
    uint32_t lastSleepCmdMs = 0;

    for (;;) {
        drainNvsSaveQueue(cli.shadowCal);
        pollCliSerial(cli);

        MeterSnapshot snap{};
        const bool hasSnap = (g_meterMailbox != nullptr) &&
                             (xQueuePeek(g_meterMailbox, &snap, 0) == pdTRUE);

        // Read millis() after xQueuePeek to avoid unsigned underflow against snap.lastActivityMs.
        const uint32_t nowMs = static_cast<uint32_t>(millis());

        if (hasSnap && snap.state == STATE_SHUTTING_DOWN) {
            enterDeepSleepSequence(cli.shadowCal);
        }

        if ((nowMs - lastBattMs) >= BATT_SAMPLE_PERIOD_MS) {
            lastBattMs = nowMs;
            updateBattery(battTracker, battStatus);
        }

        // Low-battery supervision (only when an actual battery > 1.5 V is present, not bench 3V3 UART power)
        if (battTracker.vbatEma > BATT_PRESENT_MIN_V && battTracker.vbatEma < MeterConfig::BATT_EMPTY_V) {
            if (!battTracker.lowBattActive) {
                battTracker.lowBattActive = true;
                battTracker.lowBattStartMs = nowMs;
            } else if ((nowMs - battTracker.lowBattStartMs) >= MeterConfig::BATT_LOW_GRACE_MS) {
                if (!sleepCmdSent || (nowMs - lastSleepCmdMs) >= SLEEP_CMD_RETRY_MS) {
                    if (sendCommand(CMD_ENTER_SLEEP)) {
                        sleepCmdSent = true;
                        lastSleepCmdMs = nowMs;
                    }
                }
            }
        } else {
            battTracker.lowBattActive = false;
        }

        // Inactivity auto-sleep supervision
        if (hasSnap &&
            snap.state == STATE_NORMAL &&
            !snap.validMeasurement &&
            nowMs >= snap.lastActivityMs &&
            (nowMs - snap.lastActivityMs) > MeterConfig::AUTO_SLEEP_TIMEOUT_MS) {
            if (!sleepCmdSent || (nowMs - lastSleepCmdMs) >= SLEEP_CMD_RETRY_MS) {
                if (sendCommand(CMD_ENTER_SLEEP)) {
                    sleepCmdSent = true;
                    lastSleepCmdMs = nowMs;
                }
            }
        }

        // CSV stream every 200 ms
        if (cli.streamEnabled && (nowMs - cli.lastStreamMs) >= CSV_STREAM_PERIOD_MS) {
            cli.lastStreamMs = nowMs;
            if (hasSnap) {
                printCsvRow(nowMs, snap, battStatus);
            }
        }

        vTaskDelay(POWER_LOOP_PERIOD_TICKS);
    }
}

} // namespace

void powerLoadCalibration(CalibrationData &cal) {
    cal.capLowF = MeterConfig::DEFAULT_CAP_LOW_F;
    cal.capHighF = MeterConfig::DEFAULT_CAP_HIGH_F;
    cal.zeroOffsetH = 0.0;
    cal.zeroEnabled = false;

    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, false)) {
        return;
    }

    if (prefs.isKey("capLowF")) {
        const double v = prefs.getDouble("capLowF", MeterConfig::DEFAULT_CAP_LOW_F);
        if (isfinite(v) && v >= CAL_LOW_MIN_F && v <= CAL_LOW_MAX_F) {
            cal.capLowF = v;
        }
    }

    if (prefs.isKey("capHighF")) {
        const double v = prefs.getDouble("capHighF", MeterConfig::DEFAULT_CAP_HIGH_F);
        if (isfinite(v) && v >= CAL_HIGH_MIN_F && v <= CAL_HIGH_MAX_F) {
            cal.capHighF = v;
        }
    }

    if (prefs.isKey("zeroOffsetH")) {
        const double v = prefs.getDouble("zeroOffsetH", 0.0);
        if (isfinite(v) && v >= ZERO_OFFSET_MIN_H && v <= ZERO_OFFSET_MAX_H) {
            cal.zeroOffsetH = v;
            if (prefs.isKey("zeroEnabled")) {
                cal.zeroEnabled = prefs.getBool("zeroEnabled", false);
            }
        }
    }

    prefs.end();
}

void powerSaveCalibration(const CalibrationData &cal) {
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, false)) {
        return;
    }
    prefs.putDouble("capLowF", cal.capLowF);
    prefs.putDouble("capHighF", cal.capHighF);
    prefs.putDouble("zeroOffsetH", cal.zeroOffsetH);
    prefs.putBool("zeroEnabled", cal.zeroEnabled);
    prefs.end();
}

void startPowerCliTask() {
    if (s_powerTaskHandle != nullptr) {
        return;
    }

    xTaskCreatePinnedToCore(
        powerCliTaskFn,
        "PowerCLI",
        POWER_TASK_STACK_BYTES,
        nullptr,
        POWER_TASK_PRIORITY,
        &s_powerTaskHandle,
        POWER_TASK_CORE);
}
