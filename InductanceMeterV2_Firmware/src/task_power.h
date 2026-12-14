#pragma once

#include "meter_types.h"

/**
 * @brief Loads calibration data from NVS ("ind_meter") with sanity validation and defaults.
 */
void powerLoadCalibration(CalibrationData &cal);

/**
 * @brief Persists calibration data to NVS ("ind_meter").
 */
void powerSaveCalibration(const CalibrationData &cal);

/**
 * @brief Starts the power supervision, battery monitor, NVS save, and UART CLI task
 *        (Core 0, Priority 1, 4096 B stack).
 */
void startPowerCliTask();
