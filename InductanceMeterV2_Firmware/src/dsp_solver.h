#pragma once

#include "meter_types.h"

constexpr double APB_CLOCK_HZ = 80000000.0;

/**
 * @brief Solve resonant frequency, duty cycle, jitter, and Q estimate from captured ringdown edges.
 */
DspMetrics dspSolveRingdown(const CaptureRawData &raw);

/**
 * @brief Compute inductance in Henries from resonant frequency, reference capacitance, and optional Q damping correction.
 */
double dspComputeInductanceH(double freqHz, double capFarads, float qEstimate = 0.0f);

/**
 * @brief Compute LC tank characteristic impedance Z0 = sqrt(L / C) in Ohms.
 */
float dspComputeImpedanceZ0(double inductanceH, double capFarads);

/**
 * @brief Adaptive exponential moving average filter that snaps on >2.5% step changes.
 */
class AdaptiveFilter {
public:
    void reset();
    double update(double sample);
    bool hasValue() const;
    double value() const;

private:
    bool m_hasValue = false;
    double m_value = 0.0;
};
