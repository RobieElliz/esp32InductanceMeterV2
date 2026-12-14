#include "task_measure.h"

#include "board_pins.h"
#include "dsp_solver.h"
#include "hal_capture.h"

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <algorithm>
#include <cmath>
#include <new>

namespace {

constexpr UBaseType_t MEASURE_TASK_PRIORITY = 4;
constexpr uint32_t MEASURE_TASK_STACK_BYTES = 4096;
constexpr BaseType_t MEASURE_TASK_CORE = 1;

constexpr uint32_t SINGLE_BURST_GAP_MS = 15;
constexpr uint32_t TOAST_SAMPLING_DURATION_MS = 5000U;
constexpr uint32_t SINGLE_SKIP_5UF_MIN_RINGS = 6U;
constexpr double SINGLE_SKIP_5UF_MAX_JITTER_PPM = 5000.0;
constexpr uint32_t CONT_5UF_MIN_RINGS = 2U;
constexpr double ZERO_CAL_MAX_L_H = 1.0e-3;

constexpr uint32_t LEDC_DUTY_SINGLE_BURST = 255;
constexpr uint32_t LEDC_DUTY_CONT_CAPTURE = 220;
constexpr uint32_t LEDC_DUTY_CONT_LOCK = 15;
constexpr uint32_t LEDC_DUTY_CONT_IDLE = 5;

struct BankBurstResult {
    bool valid;
    double freqHz;
    double rawL;
    double dutyPct;
    double jitterPpm;
    double confidence;
    uint16_t ringCycles;
    float qEst;
    float z0;
    uint32_t exciteUs;
};

void sanitizeCalibration(CalibrationData &cal) {
    if (!std::isfinite(cal.capLowF) || cal.capLowF <= 0.0) {
        cal.capLowF = MeterConfig::DEFAULT_CAP_LOW_F;
    }
    if (!std::isfinite(cal.capHighF) || cal.capHighF <= 0.0) {
        cal.capHighF = MeterConfig::DEFAULT_CAP_HIGH_F;
    }
    if (!std::isfinite(cal.zeroOffsetH) || cal.zeroOffsetH < 0.0) {
        cal.zeroOffsetH = 0.0;
        cal.zeroEnabled = false;
    }
}

void clearMeasurementFields(MeterSnapshot &snap) {
    snap.validMeasurement = false;
    snap.frequencyHz = 0.0;
    snap.rawInductanceH = 0.0;
    snap.inductanceH = 0.0;
    snap.inductanceUh = 0.0;
    snap.dutyCyclePct = 0.0;
    snap.jitterPpm = 0.0;
    snap.confidenceScore = 0.0;
    snap.ringCycles = 0;
    snap.qEstimate = 0.0f;
    snap.impedanceZ0 = 0.0f;
    snap.excitationUs = 0;
}

double applyZeroOffset(const CalibrationData &cal, double rawH) {
    if (!cal.zeroEnabled) {
        return rawH;
    }
    return std::max(0.0, rawH - cal.zeroOffsetH);
}

void setToast(MeterSnapshot &snap,
              ToastType toast,
              uint32_t durationMs = MeterConfig::TOAST_DURATION_MS) {
    snap.toast = toast;
    snap.toastUntilMs = static_cast<uint32_t>(millis()) + durationMs;
}

void setRelay(bool highActive, MeterSnapshot &snap, AdaptiveFilter &filter) {
    if (snap.relayHighActive == highActive) {
        return;
    }
    snap.relayHighActive = highActive;
    digitalWrite(BoardPins::PIN_RELAY_CAP, highActive ? HIGH : LOW);
    vTaskDelay(pdMS_TO_TICKS(MeterConfig::RELAY_SETTLE_MS));
    filter.reset();
}

void publishSnapshot(MeterSnapshot &snap) {
    if (g_batteryMailbox != nullptr) {
        (void)xQueuePeek(g_batteryMailbox, &snap.battery, 0);
    }
    if (g_meterMailbox != nullptr) {
        (void)xQueueOverwrite(g_meterMailbox, &snap);
    }
}

void applySingleResult(MeterSnapshot &snap,
                       ActiveCapBank bank,
                       double rawL,
                       double confidenceScore,
                       const BankBurstResult &src) {
    const double netL = applyZeroOffset(snap.cal, rawL);
    snap.activeBank = bank;
    snap.validMeasurement = true;
    snap.frequencyHz = src.freqHz;
    snap.rawInductanceH = rawL;
    snap.inductanceH = netL;
    snap.inductanceUh = netL * 1.0e6;
    snap.dutyCyclePct = src.dutyPct;
    snap.jitterPpm = src.jitterPpm;
    snap.confidenceScore = confidenceScore;
    snap.ringCycles = src.ringCycles;
    snap.qEstimate = src.qEst;
    snap.impedanceZ0 = src.z0;
    snap.excitationUs = src.exciteUs;
}

void updateContinuousSnapshot(MeterSnapshot &snap,
                              AdaptiveFilter &filter,
                              ActiveCapBank bank,
                              double capF,
                              double rawL,
                              const DspMetrics &metrics,
                              uint32_t exciteUs) {
    const double filteredRawH = filter.update(rawL);
    const double netH = applyZeroOffset(snap.cal, filteredRawH);
    snap.activeBank = bank;
    snap.validMeasurement = true;
    snap.frequencyHz = metrics.frequencyHz;
    snap.rawInductanceH = filteredRawH;
    snap.inductanceH = netH;
    snap.inductanceUh = netH * 1.0e6;
    snap.dutyCyclePct = metrics.dutyCyclePct;
    snap.jitterPpm = metrics.jitterPpm;
    snap.confidenceScore = metrics.confidenceScore;
    snap.ringCycles = metrics.ringCycles;
    snap.qEstimate = metrics.qEstimate;
    snap.impedanceZ0 = dspComputeImpedanceZ0(filteredRawH, capF);
    snap.excitationUs = exciteUs;
    snap.lastActivityMs = static_cast<uint32_t>(millis());
}

bool tryCaptureBank(bool highCap,
                    double capF,
                    CaptureRawData &raw,
                    DspMetrics &metrics,
                    double &rawL) {
    metrics = DspMetrics{};
    rawL = 0.0;

    if (!halPerformAdaptiveCapture(highCap, raw)) {
        return false;
    }

    metrics = dspSolveRingdown(raw);
    if (!metrics.valid || !std::isfinite(metrics.frequencyHz) || metrics.frequencyHz <= 0.0) {
        return false;
    }

    rawL = dspComputeInductanceH(metrics.frequencyHz, capF, metrics.qEstimate);
    return std::isfinite(rawL) && rawL > 0.0;
}

void probeBankSingle(bool highCap,
                     MeterSnapshot &snap,
                     AdaptiveFilter &filter,
                     CaptureRawData &raw,
                     BankBurstResult &res) {
    res = BankBurstResult{};
    setRelay(highCap, snap, filter);

    double sumFreqHz = 0.0;
    double sumDutyPct = 0.0;
    double sumJitterPpm = 0.0;
    double sumConfidence = 0.0;
    double sumQEst = 0.0;
    uint32_t sumRingCycles = 0;
    uint32_t lastPulseWidthUs = 0;
    uint8_t validCount = 0;

    for (uint8_t i = 0; i < MeterConfig::SINGLE_BURST_COUNT; ++i) {
        if (halPerformAdaptiveCapture(highCap, raw)) {
            const DspMetrics metrics = dspSolveRingdown(raw);
            if (metrics.valid && std::isfinite(metrics.frequencyHz) && metrics.frequencyHz > 0.0) {
                sumFreqHz += metrics.frequencyHz;
                sumDutyPct += std::isfinite(metrics.dutyCyclePct) ? metrics.dutyCyclePct : 0.0;
                sumJitterPpm += std::isfinite(metrics.jitterPpm) ? metrics.jitterPpm : 0.0;
                sumConfidence += (std::isfinite(metrics.confidenceScore) && metrics.confidenceScore > 0.0)
                                     ? metrics.confidenceScore
                                     : 0.0;
                sumQEst += std::isfinite(metrics.qEstimate) ? static_cast<double>(metrics.qEstimate) : 0.0;
                sumRingCycles += static_cast<uint32_t>(metrics.ringCycles);
                lastPulseWidthUs = raw.pulseWidthUs;
                ++validCount;
            }
        }
        if (static_cast<uint32_t>(i + 1U) < static_cast<uint32_t>(MeterConfig::SINGLE_BURST_COUNT)) {
            vTaskDelay(pdMS_TO_TICKS(SINGLE_BURST_GAP_MS));
        }
    }

    if (validCount < MeterConfig::SINGLE_MIN_VALID_BURSTS) {
        return;
    }

    const double countD = static_cast<double>(validCount);
    const double avgFreqHz = sumFreqHz / countD;
    const float avgQEst = static_cast<float>(sumQEst / countD);
    const double capF = highCap ? snap.cal.capHighF : snap.cal.capLowF;
    const double rawL = dspComputeInductanceH(avgFreqHz, capF, avgQEst);
    if (!std::isfinite(rawL) || rawL <= 0.0) {
        return;
    }

    const float z0 = dspComputeImpedanceZ0(rawL, capF);
    if (!std::isfinite(z0)) {
        return;
    }
    if (highCap && z0 < MeterConfig::MIN_BANK_5UF_Z0_OHMS) {
        return;
    }

    res.valid = true;
    res.freqHz = avgFreqHz;
    res.rawL = rawL;
    res.dutyPct = sumDutyPct / countD;
    res.jitterPpm = sumJitterPpm / countD;
    res.confidence = sumConfidence / countD;
    res.ringCycles = static_cast<uint16_t>(sumRingCycles / validCount);
    res.qEst = avgQEst;
    res.z0 = z0;
    res.exciteUs = lastPulseWidthUs;
}

void runSingleBurst(MeterSnapshot &snap, AdaptiveFilter &filter, CaptureRawData &raw) {
    setToast(snap, TOAST_SAMPLING, TOAST_SAMPLING_DURATION_MS);
    publishSnapshot(snap);
    ledcWrite(BoardPins::LEDC_CHANNEL, LEDC_DUTY_SINGLE_BURST);

    BankBurstResult r100{};
    probeBankSingle(false, snap, filter, raw, r100);

    BankBurstResult r5u{};
    const bool skip5u = r100.valid &&
                        (r100.rawL < MeterConfig::OVERLAP_MIN_L_H) &&
                        (static_cast<uint32_t>(r100.ringCycles) >= SINGLE_SKIP_5UF_MIN_RINGS) &&
                        (r100.jitterPpm < SINGLE_SKIP_5UF_MAX_JITTER_PPM);
    if (!skip5u) {
        probeBankSingle(true, snap, filter, raw, r5u);
        setRelay(false, snap, filter);
    }

    ledcWrite(BoardPins::LEDC_CHANNEL, 0);

    if (r100.valid && r5u.valid) {
        const double maxRawL = std::max(r100.rawL, r5u.rawL);
        const double relDiff = std::fabs(r100.rawL - r5u.rawL) / maxRawL;
        if (r100.rawL >= MeterConfig::FUSION_MIN_L_H &&
            r100.rawL <= MeterConfig::FUSION_MAX_L_H &&
            relDiff <= MeterConfig::FUSION_MAX_AGREEMENT_DIFF) {
            const double w1 = r100.confidence;
            const double w2 = r5u.confidence;
            const double wSum = w1 + w2;
            const double fusedRawL = (wSum > 0.0)
                                         ? ((w1 * r100.rawL + w2 * r5u.rawL) / wSum)
                                         : (0.5 * (r100.rawL + r5u.rawL));
            const BankBurstResult &rep = (w1 >= w2) ? r100 : r5u;
            applySingleResult(snap, BANK_DUAL_FUSED, fusedRawL, wSum, rep);
        } else if (r100.confidence >= r5u.confidence) {
            applySingleResult(snap, BANK_100NF, r100.rawL, r100.confidence, r100);
        } else {
            applySingleResult(snap, BANK_5UF, r5u.rawL, r5u.confidence, r5u);
        }
    } else if (r100.valid) {
        applySingleResult(snap, BANK_100NF, r100.rawL, r100.confidence, r100);
    } else if (r5u.valid) {
        applySingleResult(snap, BANK_5UF, r5u.rawL, r5u.confidence, r5u);
    } else {
        clearMeasurementFields(snap);
        snap.activeBank = BANK_100NF;
    }

    if (snap.toast == TOAST_SAMPLING) {
        snap.toast = TOAST_NONE;
        snap.toastUntilMs = 0U;
    }
    snap.singleMeasurementDone = true;
    snap.lastActivityMs = static_cast<uint32_t>(millis());
    filter.reset();
}

void runContinuousStep(MeterSnapshot &snap,
                       AdaptiveFilter &filter,
                       CaptureRawData &raw,
                       uint32_t &lastHeavyProbeMs) {
    ledcWrite(BoardPins::LEDC_CHANNEL, LEDC_DUTY_CONT_CAPTURE);

    if (!snap.relayHighActive) {
        DspMetrics metrics{};
        double rawL = 0.0;

        if (tryCaptureBank(false, snap.cal.capLowF, raw, metrics, rawL)) {
            if (rawL > MeterConfig::AUTORANGE_UP_L_H ||
                metrics.frequencyHz < MeterConfig::AUTORANGE_UP_FREQ_HZ) {
                setRelay(true, snap, filter);
                snap.activeBank = BANK_5UF;
                ledcWrite(BoardPins::LEDC_CHANNEL, LEDC_DUTY_CONT_LOCK);
                return;
            }

            updateContinuousSnapshot(
                snap, filter, BANK_100NF, snap.cal.capLowF, rawL, metrics, raw.pulseWidthUs);
            ledcWrite(BoardPins::LEDC_CHANNEL, LEDC_DUTY_CONT_LOCK);
            return;
        }

        const uint32_t nowMs = static_cast<uint32_t>(millis());
        if (raw.count >= 1U &&
            (nowMs - lastHeavyProbeMs) >= MeterConfig::HEAVY_CHOKE_PROBE_INTERVAL_MS) {
            lastHeavyProbeMs = nowMs;
            setRelay(true, snap, filter);

            DspMetrics metrics5u{};
            double rawL5u = 0.0;
            if (tryCaptureBank(true, snap.cal.capHighF, raw, metrics5u, rawL5u)) {
                const float z05u = dspComputeImpedanceZ0(rawL5u, snap.cal.capHighF);
                if (rawL5u >= MeterConfig::AUTORANGE_DOWN_L_H &&
                    std::isfinite(z05u) &&
                    z05u >= MeterConfig::MIN_BANK_5UF_Z0_OHMS) {
                    updateContinuousSnapshot(
                        snap, filter, BANK_5UF, snap.cal.capHighF, rawL5u, metrics5u, raw.pulseWidthUs);
                    ledcWrite(BoardPins::LEDC_CHANNEL, LEDC_DUTY_CONT_LOCK);
                    return;
                }
            }

            setRelay(false, snap, filter);
        }

        filter.reset();
        clearMeasurementFields(snap);
        snap.activeBank = BANK_100NF;
        ledcWrite(BoardPins::LEDC_CHANNEL, LEDC_DUTY_CONT_IDLE);
        return;
    }

    DspMetrics metrics{};
    double rawL = 0.0;
    const bool valid5u = tryCaptureBank(true, snap.cal.capHighF, raw, metrics, rawL);
    const float z0 = valid5u ? dspComputeImpedanceZ0(rawL, snap.cal.capHighF) : 0.0f;

    if (!valid5u ||
        rawL < MeterConfig::AUTORANGE_DOWN_L_H ||
        static_cast<uint32_t>(metrics.ringCycles) < CONT_5UF_MIN_RINGS ||
        !std::isfinite(z0) ||
        z0 < MeterConfig::MIN_BANK_5UF_Z0_OHMS) {
        setRelay(false, snap, filter);
        snap.activeBank = BANK_100NF;
        filter.reset();
        clearMeasurementFields(snap);
        ledcWrite(BoardPins::LEDC_CHANNEL, LEDC_DUTY_CONT_IDLE);
        return;
    }

    updateContinuousSnapshot(
        snap, filter, BANK_5UF, snap.cal.capHighF, rawL, metrics, raw.pulseWidthUs);
    ledcWrite(BoardPins::LEDC_CHANNEL, LEDC_DUTY_CONT_LOCK);
}

void applyModeChange(MeasureMode newMode, MeterSnapshot &snap, AdaptiveFilter &filter) {
    snap.mode = newMode;
    snap.readingHeld = false;
    snap.singleMeasurementDone = false;
    setRelay(false, snap, filter);
    snap.activeBank = BANK_100NF;
    clearMeasurementFields(snap);
    filter.reset();
    if (snap.mode == MODE_SINGLE) {
        ledcWrite(BoardPins::LEDC_CHANNEL, 0);
        setToast(snap, TOAST_MODE_SINGLE);
    } else {
        setToast(snap, TOAST_MODE_CONT);
    }
}

void handleCommand(const AppCommand &cmd,
                   MeterSnapshot &snap,
                   AdaptiveFilter &filter,
                   CaptureRawData &raw) {
    snap.lastActivityMs = cmd.timestampMs;

    switch (cmd.type) {
    case CMD_CYCLE_PAGE:
        snap.page = static_cast<DisplayPage>((snap.page + 1) % PAGE_COUNT);
        break;

    case CMD_HOME_PAGE:
        snap.page = PAGE_MAIN;
        break;

    case CMD_TOGGLE_MODE:
        applyModeChange((snap.mode == MODE_CONTINUOUS) ? MODE_SINGLE : MODE_CONTINUOUS, snap, filter);
        break;

    case CMD_TRIGGER_OR_HOLD:
        if (snap.state != STATE_NORMAL) {
            break;
        }
        if (snap.mode == MODE_SINGLE) {
            runSingleBurst(snap, filter, raw);
        } else {
            snap.readingHeld = !snap.readingHeld;
            setToast(snap, snap.readingHeld ? TOAST_HOLD_ON : TOAST_HOLD_OFF);
        }
        break;

    case CMD_ZERO_CALIBRATE:
        if (snap.validMeasurement &&
            snap.rawInductanceH > 0.0 &&
            snap.rawInductanceH < ZERO_CAL_MAX_L_H) {
            snap.cal.zeroOffsetH = snap.rawInductanceH;
            snap.cal.zeroEnabled = true;
            setToast(snap, TOAST_ZERO_SET);
        } else {
            snap.cal.zeroEnabled = false;
            snap.cal.zeroOffsetH = 0.0;
            setToast(snap, TOAST_ZERO_CLEARED);
        }
        if (snap.validMeasurement) {
            snap.inductanceH = applyZeroOffset(snap.cal, snap.rawInductanceH);
            snap.inductanceUh = snap.inductanceH * 1.0e6;
        }
        if (g_nvsSaveQueue != nullptr) {
            (void)xQueueSend(g_nvsSaveQueue, &snap.cal, 0);
        }
        break;

    case CMD_SET_MODE:
        if (cmd.param <= static_cast<uint8_t>(MODE_SINGLE)) {
            applyModeChange(static_cast<MeasureMode>(cmd.param), snap, filter);
        }
        break;

    case CMD_RELOAD_CAL: {
        if (g_calUpdateMailbox != nullptr) {
            CalibrationData newCal{};
            if (xQueuePeek(g_calUpdateMailbox, &newCal, 0) == pdTRUE) {
                sanitizeCalibration(newCal);
                snap.cal = newCal;
            }
        }
        if (snap.validMeasurement) {
            snap.inductanceH = applyZeroOffset(snap.cal, snap.rawInductanceH);
            snap.inductanceUh = snap.inductanceH * 1.0e6;
        }
        filter.reset();
        break;
    }

    case CMD_SHOW_ABOUT:
        snap.state = STATE_ABOUT;
        ledcWrite(BoardPins::LEDC_CHANNEL, 0);
        break;

    case CMD_EXIT_ABOUT:
        snap.state = STATE_NORMAL;
        break;

    case CMD_ENTER_SLEEP:
        snap.state = STATE_SHUTTING_DOWN;
        snap.relayHighActive = false;
        snap.activeBank = BANK_100NF;
        snap.toast = TOAST_NONE;
        snap.toastUntilMs = 0U;
        digitalWrite(BoardPins::PIN_RELAY_CAP, LOW);
        ledcWrite(BoardPins::LEDC_CHANNEL, 0);
        publishSnapshot(snap);
        for (;;) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
        break;

    case CMD_RESET_DEVICE:
        digitalWrite(BoardPins::PIN_RELAY_CAP, LOW);
        ledcWrite(BoardPins::LEDC_CHANNEL, 0);
        ESP.restart();
        break;

    default:
        break;
    }
}

void measurementTask(void *pvParameters) {
    MeterSnapshot snap{};
    if (pvParameters != nullptr) {
        CalibrationData *calPtr = static_cast<CalibrationData *>(pvParameters);
        snap.cal = *calPtr;
        delete calPtr;
    } else {
        snap.cal.capLowF = MeterConfig::DEFAULT_CAP_LOW_F;
        snap.cal.capHighF = MeterConfig::DEFAULT_CAP_HIGH_F;
        snap.cal.zeroOffsetH = 0.0;
        snap.cal.zeroEnabled = false;
    }
    sanitizeCalibration(snap.cal);

    snap.state = STATE_NORMAL;
    snap.mode = MODE_CONTINUOUS;
    snap.activeBank = BANK_100NF;
    snap.relayHighActive = false;
    snap.page = PAGE_MAIN;
    snap.lastActivityMs = static_cast<uint32_t>(millis());

    AdaptiveFilter filter;
    CaptureRawData raw{};
    uint32_t lastHeavyProbeMs = 0U;

    (void)halCaptureInit();

    (void)ledcSetup(BoardPins::LEDC_CHANNEL, BoardPins::LEDC_FREQ_HZ, BoardPins::LEDC_RES_BITS);
    ledcAttachPin(BoardPins::PIN_LED, BoardPins::LEDC_CHANNEL);
    ledcWrite(BoardPins::LEDC_CHANNEL, 0);

    pinMode(BoardPins::PIN_RELAY_CAP, OUTPUT);
    digitalWrite(BoardPins::PIN_RELAY_CAP, LOW);

    publishSnapshot(snap);

    for (;;) {
        const bool activeContinuous =
            (snap.state == STATE_NORMAL && snap.mode == MODE_CONTINUOUS && !snap.readingHeld);
        const TickType_t waitTicks = pdMS_TO_TICKS(
            activeContinuous ? MeterConfig::CONTINUOUS_PERIOD_MS : MeterConfig::IDLE_POLL_MS);

        AppCommand cmd{};
        if (g_cmdQueue != nullptr) {
            if (xQueueReceive(g_cmdQueue, &cmd, waitTicks) == pdTRUE) {
                handleCommand(cmd, snap, filter, raw);
                while (xQueueReceive(g_cmdQueue, &cmd, 0) == pdTRUE) {
                    handleCommand(cmd, snap, filter, raw);
                }
            }
        } else {
            vTaskDelay(waitTicks);
        }

        if (snap.state == STATE_NORMAL && snap.mode == MODE_CONTINUOUS && !snap.readingHeld) {
            runContinuousStep(snap, filter, raw, lastHeavyProbeMs);
        }

        if (snap.toast != TOAST_NONE &&
            snap.toast != TOAST_SAMPLING &&
            static_cast<int32_t>(static_cast<uint32_t>(millis()) - snap.toastUntilMs) >= 0) {
            snap.toast = TOAST_NONE;
        }

        publishSnapshot(snap);
    }
}

} // namespace

void startMeasurementTask(const CalibrationData &initialCal) {
    CalibrationData *calCopy = new (std::nothrow) CalibrationData(initialCal);
    const BaseType_t created = xTaskCreatePinnedToCore(
        measurementTask,
        "MeasureTask",
        MEASURE_TASK_STACK_BYTES,
        calCopy,
        MEASURE_TASK_PRIORITY,
        nullptr,
        MEASURE_TASK_CORE);

    if (created != pdPASS) {
        delete calCopy;
    }
}
