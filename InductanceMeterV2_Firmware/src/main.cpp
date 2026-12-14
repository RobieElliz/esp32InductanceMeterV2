#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "board_pins.h"
#include "meter_types.h"
#include "task_display.h"
#include "task_input.h"
#include "task_measure.h"
#include "task_power.h"

QueueHandle_t g_cmdQueue = nullptr;
QueueHandle_t g_meterMailbox = nullptr;
QueueHandle_t g_batteryMailbox = nullptr;
QueueHandle_t g_calUpdateMailbox = nullptr;
QueueHandle_t g_nvsSaveQueue = nullptr;

void setup() {
    Serial.begin(115200);

    CalibrationData cal{};
    powerLoadCalibration(cal);

    g_cmdQueue = xQueueCreate(12, sizeof(AppCommand));
    g_meterMailbox = xQueueCreate(1, sizeof(MeterSnapshot));
    g_batteryMailbox = xQueueCreate(1, sizeof(BatteryStatus));
    g_calUpdateMailbox = xQueueCreate(1, sizeof(CalibrationData));
    g_nvsSaveQueue = xQueueCreate(4, sizeof(CalibrationData));

    BatteryStatus initBatt{};
    initBatt.voltage = 0.0f;
    initBatt.percent = 0;
    initBatt.iconLevel = 0;
    initBatt.criticalLow = false;

    MeterSnapshot initSnap{};
    initSnap.state = STATE_NORMAL;
    initSnap.mode = MODE_CONTINUOUS;
    initSnap.activeBank = BANK_100NF;
    initSnap.impedanceZ0 = 0.0f;
    initSnap.confidenceScore = 0.0;
    initSnap.toast = TOAST_NONE;
    initSnap.toastUntilMs = 0;
    initSnap.relayHighActive = false;
    initSnap.page = PAGE_MAIN;
    initSnap.validMeasurement = false;
    initSnap.singleMeasurementDone = false;
    initSnap.readingHeld = false;
    initSnap.cal = cal;
    initSnap.battery = initBatt;
    initSnap.lastActivityMs = static_cast<uint32_t>(millis());

    if (g_batteryMailbox != nullptr) {
        xQueueOverwrite(g_batteryMailbox, &initBatt);
    }
    if (g_meterMailbox != nullptr) {
        xQueueOverwrite(g_meterMailbox, &initSnap);
    }

    startMeasurementTask(cal);
    startInputTask();
    startDisplayTask();
    startPowerCliTask();
}

void loop() {
    vTaskDelete(nullptr);
}
