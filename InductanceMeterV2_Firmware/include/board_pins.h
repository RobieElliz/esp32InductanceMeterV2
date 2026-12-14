#pragma once

#include <Arduino.h>
#include <driver/gpio.h>

namespace BoardPins {

// LC Measurement Front-End (Schematic: U4 TLV3202AIDR + R20/D5 excitation)
constexpr uint8_t PIN_PULSE_OUT = 27;
constexpr gpio_num_t GPIO_PULSE_OUT = GPIO_NUM_27;
constexpr uint8_t PIN_COMP_IN = 25;
constexpr gpio_num_t GPIO_COMP_IN = GPIO_NUM_25;

// Reference Capacitor Relay Switching (Q2 SS8050 -> K1 G5V-1-DC3)
// LOW = 100nF bank active; HIGH = ~5uF bank active
constexpr uint8_t PIN_RELAY_CAP = 5;
constexpr gpio_num_t GPIO_RELAY_CAP = GPIO_NUM_5;

// User Button (SW3 ON-OFF, external 10K pull-up, ext0 wakeup on LOW)
constexpr uint8_t PIN_BUTTON = 26;
constexpr gpio_num_t GPIO_BUTTON = GPIO_NUM_26;

// Indicator LED (D6 via R26 150R, driven by LEDC PWM)
constexpr uint8_t PIN_LED = 2;
constexpr uint8_t LEDC_CHANNEL = 0;
constexpr uint32_t LEDC_FREQ_HZ = 5000;
constexpr uint8_t LEDC_RES_BITS = 8;

// Capacitive Touch Pads (J2, J3, J4) - 1:1 with 3-Softkey Bar on OLED
constexpr uint8_t PIN_TOUCH_VIEW = 4;    // J2 (Left):  Tap = VIEW (Cycle Page), Hold = ZERO/REL
constexpr uint8_t PIN_TOUCH_MODE = 33;   // J3 (Mid):   Tap = CONT / 1-SHOT, Hold = Home Page
constexpr uint8_t PIN_TOUCH_TRIG = 32;   // J4 (Right): Tap = HOLD / TRIG, Hold = ZERO/REL

// Battery Voltage Monitor (ADC1_CH6 via R21=40K / R22=50K voltage divider)
constexpr uint8_t PIN_BATT_ADC = 34;
constexpr float BATT_R1_OHMS = 40000.0f;
constexpr float BATT_R2_OHMS = 50000.0f;
constexpr float BATT_DIVIDER_RATIO = (BATT_R1_OHMS + BATT_R2_OHMS) / BATT_R2_OHMS; // 1.80f

// I2C OLED Display (2.4" SSD1309 128x64, U8)
constexpr uint8_t PIN_I2C_SDA = 21;
constexpr uint8_t PIN_I2C_SCL = 22;
constexpr uint32_t I2C_BUS_FREQ_HZ = 400000UL;

} // namespace BoardPins

namespace MeterConfig {

// Default reference capacitance values (Farads)
constexpr double DEFAULT_CAP_LOW_F = 100.0e-9;   // 100 nF
constexpr double DEFAULT_CAP_HIGH_F = 4.925e-6;  // Calibrated 5 uF bank

// Relay and measurement timing
constexpr uint32_t RELAY_SETTLE_MS = 15;
constexpr uint32_t POST_TURNOFF_BLANK_US = 3; // Wait for D5 (1N4007) reverse recovery
constexpr uint32_t CONTINUOUS_PERIOD_MS = 60;
constexpr uint32_t IDLE_POLL_MS = 100;
constexpr uint32_t HEAVY_CHOKE_PROBE_INTERVAL_MS = 1500;
constexpr uint8_t SINGLE_BURST_COUNT = 4;
constexpr uint8_t SINGLE_MIN_VALID_BURSTS = 3;

// Dual-Cap Auto-Range & Overlap Fusion thresholds
constexpr double OVERLAP_MIN_L_H = 800.0e-6;     // Start of overlap zone (800 uH)
constexpr double AUTORANGE_UP_L_H = 2.5e-3;      // Switch 100nF -> 5uF above 2.5 mH
constexpr double AUTORANGE_UP_FREQ_HZ = 3200.0;  // Or if freq < 3.2 kHz on 100nF
constexpr double AUTORANGE_DOWN_L_H = 1.0e-3;    // Switch 5uF -> 100nF below 1.0 mH
constexpr double FUSION_MIN_L_H = 400.0e-6;      // Min L for dual-cap weighted fusion
constexpr double FUSION_MAX_L_H = 8.0e-3;        // Max L for dual-cap weighted fusion
constexpr double FUSION_MAX_AGREEMENT_DIFF = 0.35; // Require <= 35% disagreement to fuse
constexpr float MIN_BANK_5UF_Z0_OHMS = 2.5f;     // Reject 5uF on low-Z0 tiny coils

// Button & touch gesture timings
constexpr uint32_t BUTTON_DEBOUNCE_MS = 35;
constexpr uint32_t BUTTON_LONG_PRESS_MS = 2500;
constexpr uint32_t TOUCH_TAP_MIN_MS = 35;
constexpr uint32_t TOUCH_HOLD_MS = 1000;
constexpr uint32_t TOUCH_COOLDOWN_MS = 150;

// Power & display timeouts
constexpr uint32_t TOAST_DURATION_MS = 900;
constexpr uint32_t OLED_DIM_TIMEOUT_MS = 45000;
constexpr uint32_t AUTO_SLEEP_TIMEOUT_MS = 180000; // 3 minutes
constexpr uint32_t BATT_LOW_GRACE_MS = 5000;

// 18650 Li-Ion battery thresholds (Volts)
constexpr float BATT_FULL_V = 4.20f;
constexpr float BATT_EMPTY_V = 3.05f;
constexpr float BATT_CUTOFF_V = 3.00f;
constexpr float BATT_HYST_V = 0.03f;

} // namespace MeterConfig
