#pragma once

#include "meter_types.h"

/**
 * @brief Initialize excitation pulse pin and MCPWM capture channel on the calling core.
 * @note Must be called from MeasurementTask on Core 1 so MCPWM capture ISR binds to Core 1.
 * @return true on success, false if GPIO or MCPWM capture setup fails.
 */
bool halCaptureInit();

/**
 * @brief Excite the LC tank and capture ringdown comparator edges via MCPWM.
 *
 * @param excitePulseUs Excitation pulse width in microseconds.
 * @param highFreqGear  false = both edges, prescale 1; true = rising edges, prescale 8.
 * @param out           Populated with captured edge timestamps, polarities, and metadata.
 * @return true if hardware capture executed cleanly, false on initialization/config error.
 */
bool halCaptureRingdown(uint32_t excitePulseUs, bool highFreqGear, CaptureRawData &out);

/**
 * @brief Probe excitation pulse widths and auto-switch to prescaled high-frequency gear when needed.
 *
 * @param preferLongPulse true to probe [1200, 4500] us; false to probe [150, 1000, 4500] us.
 * @param out             Populated with the selected capture result.
 * @return true if usable capture edges were acquired, false otherwise.
 */
bool halPerformAdaptiveCapture(bool preferLongPulse, CaptureRawData &out);
