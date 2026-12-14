#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <stddef.h>
#include <stdint.h>

enum DeviceState : uint8_t {
    STATE_NORMAL = 0,
    STATE_ABOUT,
    STATE_SHUTTING_DOWN
};

enum MeasureMode : uint8_t {
    MODE_CONTINUOUS = 0,
    MODE_SINGLE
};

enum ActiveCapBank : uint8_t {
    BANK_100NF = 0,
    BANK_5UF,
    BANK_DUAL_FUSED
};

enum DisplayPage : uint8_t {
    PAGE_MAIN = 0,
    PAGE_STATS,
    PAGE_CAL_INFO,
    PAGE_COUNT
};

enum CommandType : uint8_t {
    CMD_CYCLE_PAGE = 0,       // Touch 1 tap (or CLI 'page')
    CMD_HOME_PAGE,            // Touch 2 hold: jump to PAGE_MAIN
    CMD_TOGGLE_MODE,          // Touch 2 tap: CONT <-> 1-SHOT
    CMD_TRIGGER_OR_HOLD,      // Touch 3 tap: Trigger in 1-SHOT, HOLD in CONT
    CMD_ZERO_CALIBRATE,       // Touch 1 hold or Touch 3 hold (or CLI 'zero')
    CMD_SET_MODE,             // CLI 'mode cont|single'
    CMD_RELOAD_CAL,           // CLI calibration update
    CMD_SHOW_ABOUT,           // Button long hold in NORMAL
    CMD_EXIT_ABOUT,           // Button short press in ABOUT
    CMD_ENTER_SLEEP,          // Button short press in NORMAL / auto-sleep
    CMD_RESET_DEVICE          // Button long hold in ABOUT / CLI 'reboot'
};

enum ToastType : uint8_t {
    TOAST_NONE = 0,
    TOAST_ZERO_SET,
    TOAST_ZERO_CLEARED,
    TOAST_HOLD_ON,
    TOAST_HOLD_OFF,
    TOAST_MODE_CONT,
    TOAST_MODE_SINGLE,
    TOAST_SAMPLING
};

struct AppCommand {
    CommandType type;
    uint8_t param;
    uint32_t timestampMs;
};

struct CalibrationData {
    double capLowF;
    double capHighF;
    double zeroOffsetH;
    bool zeroEnabled;
};

struct CaptureRawData {
    static constexpr size_t MAX_CAPTURE_EDGES = 128;
    uint32_t timestamps[MAX_CAPTURE_EDGES];
    uint8_t polarities[MAX_CAPTURE_EDGES]; // 1 = rising, 2 = falling (MCPWM_POS_EDGE = 2, MCPWM_NEG_EDGE = 1)
    size_t count;
    uint32_t prescale;
    uint32_t pulseWidthUs;
    bool bothEdges;
};

struct DspMetrics {
    bool valid;
    double frequencyHz;
    double periodSec;
    double dutyCyclePct;
    double jitterPpm;
    double confidenceScore;
    uint16_t validCycles;
    uint16_t ringCycles;
    float qEstimate;
    bool prescaledMode;
};

struct BatteryStatus {
    float voltage;
    uint8_t percent;
    uint8_t iconLevel; // 0 (empty) .. 6 (full)
    bool criticalLow;
};

struct MeterSnapshot {
    DeviceState state;
    MeasureMode mode;
    ActiveCapBank activeBank;
    bool relayHighActive; // false = 100nF, true = 5uF
    DisplayPage page;
    bool validMeasurement;
    bool singleMeasurementDone;
    bool readingHeld;
    double frequencyHz;
    double rawInductanceH;
    double inductanceH;
    double inductanceUh;
    double dutyCyclePct;
    double jitterPpm;
    double confidenceScore;
    uint16_t ringCycles;
    float qEstimate;
    float impedanceZ0;
    uint32_t excitationUs;
    CalibrationData cal;
    BatteryStatus battery;
    ToastType toast;
    uint32_t toastUntilMs;
    uint32_t lastActivityMs;
};

// FreeRTOS IPC handles defined in main.cpp
extern QueueHandle_t g_cmdQueue;         // depth 12, item: AppCommand
extern QueueHandle_t g_meterMailbox;     // depth 1 (xQueueOverwrite), item: MeterSnapshot
extern QueueHandle_t g_batteryMailbox;   // depth 1 (xQueueOverwrite), item: BatteryStatus
extern QueueHandle_t g_calUpdateMailbox; // depth 1 (xQueueOverwrite), item: CalibrationData
extern QueueHandle_t g_nvsSaveQueue;     // depth 4, item: CalibrationData
