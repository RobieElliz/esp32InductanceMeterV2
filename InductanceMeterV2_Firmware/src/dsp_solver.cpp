#include "dsp_solver.h"

#include <algorithm>
#include <cmath>
#include <stddef.h>
#include <stdint.h>

namespace {

constexpr double PI_VAL = 3.14159265358979323846;
constexpr double MIN_DUTY_RATIO = 0.38;
constexpr double MAX_DUTY_RATIO = 0.62;
constexpr double MIN_CHORD_RATIO = 0.82;
constexpr uint64_t MIN_BOTH_EDGE_PERIOD_TICKS = 20ULL;
constexpr double MIN_PRESCALED_PERIOD_TICKS = 4.0;
constexpr double MAX_JITTER_PPM = 80000.0;
constexpr double LN_10 = 2.302585;
constexpr double ADAPTIVE_SNAP_RATIO = 0.025;
constexpr double ADAPTIVE_EMA_ALPHA = 0.25;

} // namespace

DspMetrics dspSolveRingdown(const CaptureRawData &raw)
{
    DspMetrics metrics{};
    metrics.valid = false;
    metrics.prescaledMode = !raw.bothEdges;

    if (raw.count > CaptureRawData::MAX_CAPTURE_EDGES || raw.prescale == 0U) {
        return metrics;
    }

    double periods[CaptureRawData::MAX_CAPTURE_EDGES] = {};
    double duties[CaptureRawData::MAX_CAPTURE_EDGES] = {};
    size_t acceptedCount = 0U;

    if (raw.bothEdges) {
        if (raw.count < 4U) {
            return metrics;
        }
        const size_t startK = (raw.count >= 6U) ? 1U : 0U;
        for (size_t k = startK; k + 2U < raw.count; ++k) {
            const uint8_t e0 = raw.polarities[k];
            const uint8_t e1 = raw.polarities[k + 1U];
            const uint8_t e2 = raw.polarities[k + 2U];

            if ((e0 != 1U && e0 != 2U) || (e1 != 1U && e1 != 2U) || (e2 != 1U && e2 != 2U)) {
                continue;
            }
            if (e0 == e1 || e1 == e2) {
                continue;
            }

            const uint32_t ticksA = static_cast<uint32_t>(raw.timestamps[k + 1U] - raw.timestamps[k]);
            const uint32_t ticksB = static_cast<uint32_t>(raw.timestamps[k + 2U] - raw.timestamps[k + 1U]);
            const uint64_t periodTicks = static_cast<uint64_t>(ticksA) + static_cast<uint64_t>(ticksB);
            if (periodTicks < MIN_BOTH_EDGE_PERIOD_TICKS) {
                continue;
            }

            // MCPWM_POS_EDGE = 2 (BIT(1)), MCPWM_NEG_EDGE = 1 (BIT(0))
            const uint32_t highTicks = (e0 == 2U) ? ticksA : ticksB;
            const double duty = static_cast<double>(highTicks) / static_cast<double>(periodTicks);
            if (duty < MIN_DUTY_RATIO || duty > MAX_DUTY_RATIO) {
                continue;
            }

            periods[acceptedCount] = static_cast<double>(periodTicks);
            duties[acceptedCount] = duty * 100.0;
            ++acceptedCount;
        }
    } else {
        if (raw.count < 3U) {
            return metrics;
        }
        for (size_t k = 1U; k + 1U < raw.count; ++k) {
            const uint32_t deltaTicks = static_cast<uint32_t>(raw.timestamps[k + 1U] - raw.timestamps[k]);
            const double periodTicks = static_cast<double>(deltaTicks) / static_cast<double>(raw.prescale);
            if (periodTicks < MIN_PRESCALED_PERIOD_TICKS) {
                continue;
            }
            periods[acceptedCount++] = periodTicks;
        }
    }

    const size_t minRequired = raw.bothEdges ? 2U : 1U;
    // Drop trailing collapsed cycles caused by grazing comparator threshold before sorting.
    while (acceptedCount >= 2U &&
           periods[acceptedCount - 1U] < (MIN_CHORD_RATIO * periods[0])) {
        --acceptedCount;
    }
    if (acceptedCount < minRequired) {
        return metrics;
    }

    double dutySumPct = 0.0;
    if (raw.bothEdges) {
        for (size_t i = 0U; i < acceptedCount; ++i) {
            dutySumPct += duties[i];
        }
    }

    std::sort(periods, periods + acceptedCount);

    const size_t trim = (acceptedCount >= 5U) ? (acceptedCount / 5U) : 0U;
    const size_t lo = trim;
    const size_t hi = acceptedCount - trim;
    const size_t usedCount = hi - lo;
    if (usedCount == 0U) {
        return metrics;
    }

    double sum = 0.0;
    for (size_t i = lo; i < hi; ++i) {
        sum += periods[i];
    }
    const double meanTicks = sum / static_cast<double>(usedCount);
    if (!std::isfinite(meanTicks) || meanTicks <= 0.0) {
        return metrics;
    }

    double jitterPpm = 0.0;
    if (usedCount >= 2U) {
        double sumSq = 0.0;
        for (size_t i = lo; i < hi; ++i) {
            const double diff = periods[i] - meanTicks;
            sumSq += diff * diff;
        }
        const double stdDevTicks = std::sqrt(sumSq / static_cast<double>(usedCount - 1U));
        jitterPpm = (stdDevTicks / meanTicks) * 1.0e6;
        if (!std::isfinite(jitterPpm) || jitterPpm > MAX_JITTER_PPM) {
            return metrics;
        }
    }

    const double periodSec = meanTicks / APB_CLOCK_HZ;
    const double frequencyHz = 1.0 / periodSec;
    if (!std::isfinite(periodSec) || !std::isfinite(frequencyHz) || periodSec <= 0.0) {
        return metrics;
    }

    // Both-edge sliding window steps by 1 edge (half-cycle overlap), so convert back to physical cycles.
    const uint64_t estRingCycles = raw.bothEdges
                                       ? static_cast<uint64_t>((acceptedCount + 1U) / 2U)
                                       : static_cast<uint64_t>(acceptedCount) * static_cast<uint64_t>(raw.prescale);
    const uint16_t ringCycles = (estRingCycles > 65535ULL)
                                    ? static_cast<uint16_t>(65535U)
                                    : static_cast<uint16_t>(estRingCycles);

    metrics.valid = true;
    metrics.frequencyHz = frequencyHz;
    metrics.periodSec = periodSec;
    metrics.dutyCyclePct = raw.bothEdges ? (dutySumPct / static_cast<double>(acceptedCount)) : 0.0;
    metrics.jitterPpm = jitterPpm;
    metrics.validCycles = static_cast<uint16_t>(acceptedCount);
    metrics.ringCycles = ringCycles;
    metrics.qEstimate = static_cast<float>(PI_VAL * static_cast<double>(ringCycles) / LN_10);
    metrics.prescaledMode = !raw.bothEdges;

    const double effDuty = raw.bothEdges ? (metrics.dutyCyclePct * 0.01) : 0.50;
    const double dutyPenalty = std::max(0.1, 1.0 - 4.0 * std::fabs(effDuty - 0.50));
    metrics.confidenceScore =
        (static_cast<double>(ringCycles) * static_cast<double>(ringCycles) * dutyPenalty) /
        (1.0 + (jitterPpm / 500.0));
    return metrics;
}

double dspComputeInductanceH(double freqHz, double capFarads, float qEstimate)
{
    if (!std::isfinite(freqHz) || !std::isfinite(capFarads) || freqHz <= 0.0 || capFarads <= 0.0) {
        return 0.0;
    }
    const double L0 = 1.0 / (4.0 * PI_VAL * PI_VAL * freqHz * freqHz * capFarads);
    if (std::isfinite(qEstimate) && qEstimate >= 1.5f && qEstimate <= 12.0f) {
        const double q = static_cast<double>(qEstimate);
        double corr = 1.0 - (1.0 / (4.0 * q * q));
        corr = std::max(0.88, std::min(1.0, corr));
        return L0 * corr;
    }
    return L0;
}

float dspComputeImpedanceZ0(double inductanceH, double capFarads)
{
    if (!std::isfinite(inductanceH) || !std::isfinite(capFarads) ||
        inductanceH <= 0.0 || capFarads <= 0.0) {
        return 0.0f;
    }
    return static_cast<float>(std::sqrt(inductanceH / capFarads));
}

void AdaptiveFilter::reset()
{
    m_hasValue = false;
    m_value = 0.0;
}

double AdaptiveFilter::update(double sample)
{
    if (!std::isfinite(sample)) {
        return m_value;
    }

    if (!m_hasValue || std::fabs(sample - m_value) > ADAPTIVE_SNAP_RATIO * std::fabs(m_value)) {
        m_value = sample;
        m_hasValue = true;
    } else {
        m_value = ADAPTIVE_EMA_ALPHA * sample + (1.0 - ADAPTIVE_EMA_ALPHA) * m_value;
    }
    return m_value;
}

bool AdaptiveFilter::hasValue() const
{
    return m_hasValue;
}

double AdaptiveFilter::value() const
{
    return m_value;
}
