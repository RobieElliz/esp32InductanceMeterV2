#pragma once

#include "meter_types.h"

/**
 * @brief Spawns the measurement FreeRTOS task pinned to Core 1.
 *
 * @param initialCal Initial calibration values loaded from NVS/defaults.
 */
void startMeasurementTask(const CalibrationData &initialCal);
