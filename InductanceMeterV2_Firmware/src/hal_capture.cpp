#include "hal_capture.h"
#include "board_pins.h"

#include <atomic>
#include <driver/mcpwm.h>
#include <freertos/task.h>

namespace {

constexpr uint32_t CAPTURE_WAIT_TOTAL_MS = 28U;
constexpr uint32_t CAPTURE_WAIT_STEP_MS = 2U;
constexpr uint32_t CAPTURE_WAIT_MAX_STEPS = CAPTURE_WAIT_TOTAL_MS / CAPTURE_WAIT_STEP_MS;
constexpr uint32_t HIGH_FREQ_GEAR_PRESCALE = 8U;
constexpr uint32_t FAST_CYCLE_THRESHOLD_TICKS = 240U; // 3.0 us at 80 MHz APB

volatile bool s_captureArmed = false;
volatile size_t s_edgeCount = 0U;
uint32_t s_tsBuf[CaptureRawData::MAX_CAPTURE_EDGES] = {};
uint8_t s_edgeBuf[CaptureRawData::MAX_CAPTURE_EDGES] = {};
TaskHandle_t volatile s_waitTask = nullptr;

bool s_initialized = false;
bool s_capEnabled = false;
bool s_currentHighFreqGear = false;

IRAM_ATTR static bool onMcpwmCapture(mcpwm_unit_t mcpwm,
                                     mcpwm_capture_channel_id_t cap_channel,
                                     const cap_event_data_t *edata,
                                     void *user_data)
{
    (void)mcpwm;
    (void)cap_channel;
    (void)user_data;

    if (!s_captureArmed || edata == nullptr) {
        return false;
    }

    size_t idx = s_edgeCount;
    if (idx < CaptureRawData::MAX_CAPTURE_EDGES) {
        s_tsBuf[idx] = edata->cap_value;
        s_edgeBuf[idx] = static_cast<uint8_t>(edata->cap_edge);
        ++idx;
        s_edgeCount = idx;

        if (idx >= CaptureRawData::MAX_CAPTURE_EDGES) {
            s_captureArmed = false;
            TaskHandle_t task = s_waitTask;
            if (task != nullptr) {
                BaseType_t hpw = pdFALSE;
                vTaskNotifyGiveFromISR(task, &hpw);
                return hpw == pdTRUE;
            }
        }
    } else {
        s_captureArmed = false;
    }

    return false;
}

bool configureCaptureChannel(bool highFreqGear)
{
    s_captureArmed = false;
    std::atomic_signal_fence(std::memory_order_seq_cst);

    if (s_capEnabled) {
        mcpwm_capture_disable_channel(MCPWM_UNIT_0, MCPWM_SELECT_CAP0);
        s_capEnabled = false;
    }

    mcpwm_capture_config_t conf{};
    conf.cap_edge = highFreqGear ? MCPWM_POS_EDGE : MCPWM_BOTH_EDGE;
    conf.cap_prescale = highFreqGear ? HIGH_FREQ_GEAR_PRESCALE : 1U;
    conf.capture_cb = onMcpwmCapture;
    conf.user_data = nullptr;

    if (mcpwm_capture_enable_channel(MCPWM_UNIT_0, MCPWM_SELECT_CAP0, &conf) != ESP_OK) {
        return false;
    }

    s_capEnabled = true;
    s_currentHighFreqGear = highFreqGear;
    return true;
}

bool shouldRetryHighFreqGear(const CaptureRawData &cap)
{
    if (!cap.bothEdges || cap.count < 12U) {
        return false;
    }

    size_t alternatingCycles = 0U;
    size_t fastCycles = 0U;
    size_t nonAlternatingPairs = 0U;
    uint64_t periodTicksSum = 0U;

    for (size_t k = 1U; k + 1U < cap.count; ++k) {
        const uint8_t e0 = cap.polarities[k];
        const uint8_t e1 = cap.polarities[k + 1U];
        if ((e0 != 1U && e0 != 2U) || (e1 != 1U && e1 != 2U) || (e0 == e1)) {
            ++nonAlternatingPairs;
        }
    }

    for (size_t k = 1U; k + 2U < cap.count; ++k) {
        const uint8_t e0 = cap.polarities[k];
        const uint8_t e1 = cap.polarities[k + 1U];
        const uint8_t e2 = cap.polarities[k + 2U];
        if ((e0 == 1U || e0 == 2U) && (e1 == 1U || e1 == 2U) && (e2 == 1U || e2 == 2U) &&
            (e0 != e1) && (e1 != e2)) {
            const uint32_t periodTicks = static_cast<uint32_t>(cap.timestamps[k + 2U] - cap.timestamps[k]);
            ++alternatingCycles;
            periodTicksSum += periodTicks;
            if (periodTicks < FAST_CYCLE_THRESHOLD_TICKS) {
                ++fastCycles;
            }
        }
    }

    const bool hasFastCycles = (alternatingCycles > 0U) &&
                               ((periodTicksSum / alternatingCycles) < FAST_CYCLE_THRESHOLD_TICKS ||
                                (fastCycles * 2U >= alternatingCycles));
    const bool saturatedNonAlternating =
        (cap.count == CaptureRawData::MAX_CAPTURE_EDGES) &&
        (nonAlternatingPairs > 0U || alternatingCycles == 0U);
    const bool mostlyNonAlternating =
        (nonAlternatingPairs > 0U) && (alternatingCycles < 2U);

    return hasFastCycles || saturatedNonAlternating || mostlyNonAlternating;
}

} // namespace

bool halCaptureInit()
{
    s_captureArmed = false;
    std::atomic_signal_fence(std::memory_order_seq_cst);
    s_edgeCount = 0U;
    s_waitTask = nullptr;

    digitalWrite(BoardPins::PIN_PULSE_OUT, LOW);
    pinMode(BoardPins::PIN_PULSE_OUT, OUTPUT);
    digitalWrite(BoardPins::PIN_PULSE_OUT, LOW);

    if (mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM_CAP_0, static_cast<int>(BoardPins::PIN_COMP_IN)) != ESP_OK) {
        return false;
    }

    if (!configureCaptureChannel(false)) {
        return false;
    }

    s_initialized = true;
    return true;
}

bool halCaptureRingdown(uint32_t excitePulseUs, bool highFreqGear, CaptureRawData &out)
{
    out = {};
    out.prescale = highFreqGear ? HIGH_FREQ_GEAR_PRESCALE : 1U;
    out.pulseWidthUs = excitePulseUs;
    out.bothEdges = !highFreqGear;

    if (!s_initialized && !halCaptureInit()) {
        return false;
    }
    if (!s_capEnabled || s_currentHighFreqGear != highFreqGear) {
        if (!configureCaptureChannel(highFreqGear)) {
            return false;
        }
    }

    s_captureArmed = false;
    std::atomic_signal_fence(std::memory_order_seq_cst);
    s_edgeCount = 0U;
    s_waitTask = xTaskGetCurrentTaskHandle();
    (void)ulTaskNotifyTake(pdTRUE, 0);

    digitalWrite(BoardPins::PIN_PULSE_OUT, HIGH);
    if (excitePulseUs >= 2000U) {
        const TickType_t delayTicks = pdMS_TO_TICKS(excitePulseUs / 1000U);
        const uint32_t remUs = excitePulseUs % 1000U;
        if (delayTicks > 0) {
            vTaskDelay(delayTicks);
        }
        if (remUs > 0U) {
            delayMicroseconds(remUs);
        }
    } else if (excitePulseUs > 0U) {
        delayMicroseconds(excitePulseUs);
    }

    // Turn off excitation and wait for D5 (1N4007) reverse recovery before arming capture.
    digitalWrite(BoardPins::PIN_PULSE_OUT, LOW);
    delayMicroseconds(MeterConfig::POST_TURNOFF_BLANK_US);
    s_edgeCount = 0U;
    std::atomic_signal_fence(std::memory_order_seq_cst);
    s_captureArmed = true;
    std::atomic_signal_fence(std::memory_order_seq_cst);

    const TickType_t stepTicks = (pdMS_TO_TICKS(CAPTURE_WAIT_STEP_MS) > 0)
                                     ? pdMS_TO_TICKS(CAPTURE_WAIT_STEP_MS)
                                     : static_cast<TickType_t>(1);
    size_t prevCount = s_edgeCount;

    for (uint32_t step = 0U; step < CAPTURE_WAIT_MAX_STEPS; ++step) {
        if (!s_captureArmed || s_edgeCount >= CaptureRawData::MAX_CAPTURE_EDGES) {
            break;
        }
        const uint32_t notified = ulTaskNotifyTake(pdTRUE, stepTicks);
        const size_t curCount = s_edgeCount;
        if (notified > 0U || !s_captureArmed || curCount >= CaptureRawData::MAX_CAPTURE_EDGES) {
            break;
        }
        if (curCount >= 4U && curCount == prevCount) {
            break;
        }
        prevCount = curCount;
    }

    s_captureArmed = false;
    std::atomic_signal_fence(std::memory_order_seq_cst);
    s_waitTask = nullptr;

    size_t captured = s_edgeCount;
    if (captured > CaptureRawData::MAX_CAPTURE_EDGES) {
        captured = CaptureRawData::MAX_CAPTURE_EDGES;
    }

    out.count = captured;
    for (size_t i = 0U; i < captured; ++i) {
        out.timestamps[i] = s_tsBuf[i];
        out.polarities[i] = s_edgeBuf[i];
    }

    return true;
}

bool halPerformAdaptiveCapture(bool preferLongPulse, CaptureRawData &out)
{
    static constexpr uint32_t LONG_PROBES[] = {1200U, 4500U};
    static constexpr uint32_t SHORT_PROBES[] = {150U, 1000U, 4500U};

    const uint32_t *probes = preferLongPulse ? LONG_PROBES : SHORT_PROBES;
    const size_t numProbes = preferLongPulse
                                 ? (sizeof(LONG_PROBES) / sizeof(LONG_PROBES[0]))
                                 : (sizeof(SHORT_PROBES) / sizeof(SHORT_PROBES[0]));

    out = {};
    out.prescale = 1U;
    out.bothEdges = true;

    CaptureRawData probe{};
    for (size_t i = 0U; i < numProbes; ++i) {
        if (!halCaptureRingdown(probes[i], false, probe)) {
            return false;
        }
        if (probe.count > out.count) {
            out = probe;
        }
        if (probe.count >= 6U) {
            out = probe;
            break;
        }
    }

    if (out.count < 6U) {
        return false;
    }

    if (shouldRetryHighFreqGear(out)) {
        const uint32_t winningWidthUs = out.pulseWidthUs;
        if (!halCaptureRingdown(winningWidthUs, true, probe)) {
            return false;
        }
        if (probe.count >= 3U) {
            out = probe;
        }
    }

    return out.bothEdges ? (out.count >= 6U) : (out.count >= 3U);
}
