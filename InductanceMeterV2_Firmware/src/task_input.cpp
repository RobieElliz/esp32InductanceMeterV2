#include "task_input.h"

#include "board_pins.h"
#include "meter_types.h"

#include <Arduino.h>
#include <esp_sleep.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <algorithm>
#include <stddef.h>
#include <stdint.h>

namespace {

constexpr BaseType_t INPUT_TASK_CORE = 1;
constexpr UBaseType_t INPUT_TASK_PRIORITY = 3;
constexpr uint32_t INPUT_TASK_STACK_BYTES = 3072;
constexpr TickType_t INPUT_POLL_PERIOD_TICKS = pdMS_TO_TICKS(20); // 50 Hz

constexpr uint32_t WAKE_RELEASE_STABLE_MS = 60;

constexpr int TOUCH_CAL_SAMPLES = 16;
constexpr TickType_t TOUCH_CAL_DELAY_TICKS = pdMS_TO_TICKS(5);
constexpr float TOUCH_BOOT_MIN_BASE = 25.0f;
constexpr float TOUCH_FALLBACK_BASE = 65.0f;
constexpr float TOUCH_MAX_CLAMP_FLOOR = 150.0f;
constexpr float TOUCH_PRESS_RATIO = 0.70f;
constexpr float TOUCH_RELEASE_RATIO = 0.82f;
constexpr int TOUCH_MIN_PRESS_TH = 15;
constexpr int TOUCH_MIN_RELEASE_TH = 20;
constexpr float TOUCH_IIR_PREV_WEIGHT = 0.65f;
constexpr float TOUCH_IIR_CURR_WEIGHT = 0.35f;

struct ButtonState {
    bool waitReleaseAfterWake;
    bool wakeHighActive;
    uint32_t wakeHighStartMs;
    bool lastRawPressed;
    uint32_t lastBounceMs;
    bool stablePressed;
    uint32_t pressStartMs;
    bool longPressHandled;
    bool pressStartedInValidState;
};

struct TouchPadState {
    uint8_t pin;
    CommandType tapCmd;
    CommandType holdCmd;
    float base;
    float filt;
    int pressTh;
    int releaseTh;
    bool touched;
    bool holdFired;
    bool startedInNormal;
    bool inCooldown;
    uint32_t pressStartMs;
    uint32_t lastReleaseMs;
    uint8_t consecutiveZeros;
};

TaskHandle_t s_inputTaskHandle = nullptr;

void sendCommand(CommandType type, uint8_t param = 0) {
    if (g_cmdQueue == nullptr) {
        return;
    }
    const AppCommand cmd{type, param, static_cast<uint32_t>(millis())};
    xQueueSend(g_cmdQueue, &cmd, 0);
}

DeviceState getDeviceState() {
    if (g_meterMailbox == nullptr) {
        return STATE_NORMAL;
    }
    MeterSnapshot snap{};
    if (xQueuePeek(g_meterMailbox, &snap, 0) == pdTRUE) {
        return snap.state;
    }
    return STATE_NORMAL;
}

void initButton(ButtonState& btn) {
    pinMode(BoardPins::PIN_BUTTON, INPUT_PULLUP);

    btn = ButtonState{};
    btn.waitReleaseAfterWake = (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0);
    btn.lastBounceMs = static_cast<uint32_t>(millis());
}

void updateButton(ButtonState& btn, uint32_t nowMs, DeviceState state) {
    const int rawPin = digitalRead(BoardPins::PIN_BUTTON);

    // Wait for continuous HIGH after EXT0 wakeup so releasing the wake press does not sleep again.
    if (btn.waitReleaseAfterWake) {
        if (rawPin == HIGH) {
            if (!btn.wakeHighActive) {
                btn.wakeHighActive = true;
                btn.wakeHighStartMs = nowMs;
            } else if ((nowMs - btn.wakeHighStartMs) >= WAKE_RELEASE_STABLE_MS) {
                btn.waitReleaseAfterWake = false;
                btn.wakeHighActive = false;
                btn.lastRawPressed = false;
                btn.lastBounceMs = nowMs;
                btn.stablePressed = false;
                btn.longPressHandled = false;
                btn.pressStartedInValidState = false;
            }
        } else {
            btn.wakeHighActive = false;
        }
        return;
    }

    const bool rawPressed = (rawPin == LOW);
    if (rawPressed != btn.lastRawPressed) {
        btn.lastRawPressed = rawPressed;
        btn.lastBounceMs = nowMs;
    }

    if ((nowMs - btn.lastBounceMs) < MeterConfig::BUTTON_DEBOUNCE_MS) {
        return;
    }

    const bool prevStablePressed = btn.stablePressed;
    btn.stablePressed = btn.lastRawPressed;

    if (!prevStablePressed && btn.stablePressed) {
        btn.pressStartMs = nowMs;
        btn.longPressHandled = false;
        btn.pressStartedInValidState = (state == STATE_NORMAL || state == STATE_ABOUT);
    } else if (prevStablePressed && btn.stablePressed) {
        if (btn.pressStartedInValidState && !btn.longPressHandled &&
            (nowMs - btn.pressStartMs) >= MeterConfig::BUTTON_LONG_PRESS_MS) {
            if (state == STATE_NORMAL) {
                btn.longPressHandled = true;
                sendCommand(CMD_SHOW_ABOUT);
            } else if (state == STATE_ABOUT) {
                btn.longPressHandled = true;
                sendCommand(CMD_RESET_DEVICE);
            }
        }
    } else if (prevStablePressed && !btn.stablePressed) {
        if (btn.pressStartedInValidState && !btn.longPressHandled) {
            if (state == STATE_NORMAL) {
                sendCommand(CMD_ENTER_SLEEP);
            } else if (state == STATE_ABOUT) {
                sendCommand(CMD_EXIT_ABOUT);
            }
        }
        btn.longPressHandled = false;
        btn.pressStartedInValidState = false;
    }
}

void calibrateTouchPad(TouchPadState& pad) {
    uint32_t sum = 0;
    uint32_t validSamples = 0;

    for (int sample = 0; sample < TOUCH_CAL_SAMPLES; ++sample) {
        const touch_value_t raw = touchRead(pad.pin);
        if (raw > 0) {
            sum += static_cast<uint32_t>(raw);
            ++validSamples;
        }
        vTaskDelay(TOUCH_CAL_DELAY_TICKS);
    }

    float base = (validSamples > 0)
                     ? (static_cast<float>(sum) / static_cast<float>(validSamples))
                     : 0.0f;
    if (base < TOUCH_BOOT_MIN_BASE) {
        base = TOUCH_FALLBACK_BASE;
    }

    pad.base = base;
    pad.filt = base;
    pad.pressTh = std::max(TOUCH_MIN_PRESS_TH, static_cast<int>(base * TOUCH_PRESS_RATIO));
    pad.releaseTh = std::max(TOUCH_MIN_RELEASE_TH, static_cast<int>(base * TOUCH_RELEASE_RATIO));
}

void updateTouchPad(TouchPadState& pad, uint32_t nowMs, DeviceState state) {
    const touch_value_t raw = touchRead(pad.pin);

    if (raw == 0) {
        if (pad.consecutiveZeros < 255) {
            ++pad.consecutiveZeros;
        }
        // Ignore an isolated zero glitch; feed 0 into IIR only if sustained.
        if (pad.consecutiveZeros >= 2) {
            pad.filt = TOUCH_IIR_PREV_WEIGHT * pad.filt;
        }
    } else {
        pad.consecutiveZeros = 0;
        const float maxAllowed = std::max(pad.base * 2.0f, TOUCH_MAX_CLAMP_FLOOR);
        const float clamped = std::min(static_cast<float>(raw), maxAllowed);
        pad.filt = TOUCH_IIR_PREV_WEIGHT * pad.filt + TOUCH_IIR_CURR_WEIGHT * clamped;
    }

    if (pad.inCooldown && (nowMs - pad.lastReleaseMs) >= MeterConfig::TOUCH_COOLDOWN_MS) {
        pad.inCooldown = false;
    }

    if (!pad.touched) {
        if (!pad.inCooldown && pad.filt <= static_cast<float>(pad.pressTh)) {
            pad.touched = true;
            pad.holdFired = false;
            pad.pressStartMs = nowMs;
            pad.startedInNormal = (state == STATE_NORMAL);
        }
        return;
    }

    const uint32_t heldMs = nowMs - pad.pressStartMs;

    if (!pad.holdFired && heldMs >= MeterConfig::TOUCH_HOLD_MS) {
        pad.holdFired = true;
        if (pad.startedInNormal && state == STATE_NORMAL) {
            sendCommand(pad.holdCmd);
        }
    }

    if (pad.filt >= static_cast<float>(pad.releaseTh)) {
        if (pad.startedInNormal && state == STATE_NORMAL && !pad.holdFired &&
            heldMs >= MeterConfig::TOUCH_TAP_MIN_MS && heldMs < MeterConfig::TOUCH_HOLD_MS) {
            sendCommand(pad.tapCmd);
        }
        pad.touched = false;
        pad.holdFired = false;
        pad.startedInNormal = false;
        pad.inCooldown = true;
        pad.lastReleaseMs = nowMs;
    }
}

void taskInputFunc(void* pvParameters) {
    (void)pvParameters;

    ButtonState button{};
    initButton(button);

    TouchPadState pads[3] = {
        {BoardPins::PIN_TOUCH_VIEW, CMD_CYCLE_PAGE, CMD_ZERO_CALIBRATE,
         0.0f, 0.0f, 0, 0, false, false, false, false, 0, 0, 0},
        {BoardPins::PIN_TOUCH_MODE, CMD_TOGGLE_MODE, CMD_HOME_PAGE,
         0.0f, 0.0f, 0, 0, false, false, false, false, 0, 0, 0},
        {BoardPins::PIN_TOUCH_TRIG, CMD_TRIGGER_OR_HOLD, CMD_ZERO_CALIBRATE,
         0.0f, 0.0f, 0, 0, false, false, false, false, 0, 0, 0},
    };

    for (size_t i = 0; i < (sizeof(pads) / sizeof(pads[0])); ++i) {
        calibrateTouchPad(pads[i]);
    }

    TickType_t lastWakeTime = xTaskGetTickCount();

    for (;;) {
        const uint32_t nowMs = static_cast<uint32_t>(millis());
        const DeviceState state = getDeviceState();

        updateButton(button, nowMs, state);
        for (size_t i = 0; i < (sizeof(pads) / sizeof(pads[0])); ++i) {
            updateTouchPad(pads[i], nowMs, state);
        }

        vTaskDelayUntil(&lastWakeTime, INPUT_POLL_PERIOD_TICKS);
    }
}

} // namespace

void startInputTask() {
    if (s_inputTaskHandle != nullptr) {
        return;
    }

    xTaskCreatePinnedToCore(
        taskInputFunc,
        "InputTask",
        INPUT_TASK_STACK_BYTES,
        nullptr,
        INPUT_TASK_PRIORITY,
        &s_inputTaskHandle,
        INPUT_TASK_CORE);
}
