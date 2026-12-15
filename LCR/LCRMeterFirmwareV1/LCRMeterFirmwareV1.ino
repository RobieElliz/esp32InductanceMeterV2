#include <U8g2lib.h>
#include <Wire.h>
#include <esp_sleep.h>
#include <Adafruit_ADS1X15.h>

// OLED configuration
U8G2_SSD1309_128X64_NONAME0_F_HW_I2C u8g2(U8G2_R0);
Adafruit_ADS1115 ads;

// Define pins
const int PIN_OUT = 27;      // ESP32 output pin to your circuit
const int PIN_IN = 25;       // ESP32 input pin from comparator/op-amp
const int BUTTON_PIN = 26;   // Button to toggle sleep mode
const int LED_PIN = 2;       // LED to indicate measurement in progress
const int TOUCH_PIN = 4;     // ESP32 touch pin (GPIO4) to toggle L/C/R mode
const int OUTPUT_PIN = 5;    // Output pin to control relay for switching measurement circuits
const int TOUCH_PIN2 = 33;   // ESP32 touch pin (GPIO33) to toggle continuous/single
const int TOUCH_PIN3 = 32;   // ESP32 touch pin (GPIO32) to trigger single measurement

// --- Measurement Mode State ---
enum MeasurementMode {
  MEASURE_INDUCTANCE,
  MEASURE_CAPACITANCE,
  MEASURE_RESISTANCE
};
MeasurementMode currentMeasurementMode = MEASURE_INDUCTANCE;
String refComponentStr = "C: 100nF"; // String to display the current reference component
String topLabelStr = "Ind:"; // String for the top-left label (Ind:/Cap:/Resistance)

// Continuous vs Single Mode state
String mode = "Continuous"; // "Continuous" or "Single"

// --- Reference Component Constants ---
const float C_REF = 100e-9;      // Reference Capacitor: 100nF
const float L_REF = 36e-6;       // Reference Inductor: 36uH
const float R1_VALUE = 5100.0; // Reference Resistor for Ohmmeter: 5.1kΩ

// Debounce parameters
const unsigned long DEBOUNCE_DELAY = 200;
bool lastTouchState = false;
unsigned long lastDebounceTime = 0;
bool lastTouchState2 = false;
unsigned long lastDebounceTime2 = 0;
bool lastTouchState3 = false;
unsigned long lastDebounceTime3 = 0;
bool lastButtonState = HIGH;
unsigned long lastButtonDebounceTime = 0;

// Flag for single measurement
bool singleMeasurementDone = false;

const int NUM_SAMPLES = 10;

//Voltage Read Inputs
const int ANALOG_PIN = 34;
const float ADC_RESOLUTION = 4095;
const float VREF = 3.3;
const float R1_BATT = 40000.0;
const float R2_BATT = 50000.0;

// Long press detection
unsigned long buttonPressStartTime = 0;
bool buttonHeld = false;
const unsigned long LONG_PRESS_DURATION = 3000;

// Battery voltage thresholds
const float BATTERY_FULL = 4.2;
const float BATTERY_EMPTY = 3.0;
const float HYSTERESIS = 0.05;

// Touch threshold
const int TOUCH_THRESHOLD = 40;

// --- Global variables to store measurement results ---
bool validMeasurement = false;
float frequency = 0.0;

// Inductance results
float inductance = 0.0;
float inductance_uH = 0.0;

// Capacitance results
float capacitance_F = 0.0;
float capacitance_uF = 0.0;
float capacitance_nF = 0.0;
float capacitance_pF = 0.0;

// Resistance results
float resistance_Ohms = 0.0;
// Special values for resistance measurement states
const float OPEN_CIRCUIT = -1.0;
const float SHORT_CIRCUIT = -2.0;


// --- Bitmaps (Images) ---
static const unsigned char image_battery_full_bits[] = {0x00,0x00,0x00,0xf0,0xff,0x7f,0x08,0x00,0x80,0x68,0xdb,0xb6,0x6e,0xdb,0xb6,0x61,0xdb,0xb6,0x61,0xdb,0xb6,0x61,0xdb,0xb6,0x61,0xdb,0xb6,0x61,0xdb,0xb6,0x6e,0xdb,0xb6,0x68,0xdb,0xb6,0x08,0x00,0x80,0xf0,0xff,0x7f,0x00,0x00,0x00,0x00,0x00,0x00};
static const unsigned char image_battery_83_bits[] = {0x00,0x00,0x00,0xf0,0xff,0x7f,0x08,0x00,0x80,0x08,0xdb,0xb6,0x0e,0xdb,0xb6,0x01,0xdb,0xb6,0x01,0xdb,0xb6,0x01,0xdb,0xb6,0x01,0xdb,0xb6,0x01,0xdb,0xb6,0x0e,0xdb,0xb6,0x08,0xdb,0xb6,0x08,0x00,0x80,0xf0,0xff,0x7f,0x00,0x00,0x00,0x00,0x00,0x00};
static const unsigned char image_battery_67_bits[] = {0x00,0x00,0x00,0xf0,0xff,0x7f,0x08,0x00,0x80,0x08,0xd8,0xb6,0x0e,0xd8,0xb6,0x01,0xd8,0xb6,0x01,0xd8,0xb6,0x01,0xd8,0xb6,0x01,0xd8,0xb6,0x01,0xd8,0xb6,0x0e,0xd8,0xb6,0x08,0xd8,0xb6,0x08,0x00,0x80,0xf0,0xff,0x7f,0x00,0x00,0x00,0x00,0x00,0x00};
static const unsigned char image_battery_50_bits[] = {0x00,0x00,0x00,0xf0,0xff,0x7f,0x08,0x00,0x80,0x08,0xc0,0xb6,0x0e,0xc0,0xb6,0x01,0xc0,0xb6,0x01,0xc0,0xb6,0x01,0xc0,0xb6,0x01,0xc0,0xb6,0x01,0xc0,0xb6,0x0e,0xc0,0xb6,0x08,0xc0,0xb6,0x08,0x00,0x80,0xf0,0xff,0x7f,0x00,0x00,0x00,0x00,0x00,0x00};
static const unsigned char image_battery_33_bits[] = {0x00,0x00,0x00,0xf0,0xff,0x7f,0x08,0x00,0x80,0x08,0x00,0xb6,0x0e,0x00,0xb6,0x01,0x00,0xb6,0x01,0x00,0xb6,0x01,0x00,0xb6,0x01,0x00,0xb6,0x01,0x00,0xb6,0x0e,0x00,0xb6,0x08,0x00,0xb6,0x08,0x00,0x80,0xf0,0xff,0x7f,0x00,0x00,0x00,0x00,0x00,0x00};
static const unsigned char image_battery_17_bits[] = {0x00,0x00,0x00,0xf0,0xff,0x7f,0x08,0x00,0x80,0x08,0x00,0xb0,0x0e,0x00,0xb0,0x01,0x00,0xb0,0x01,0x00,0xb0,0x01,0x00,0xb0,0x01,0x00,0xb0,0x01,0x00,0xb0,0x0e,0x00,0xb0,0x08,0x00,0xb0,0x08,0x00,0x80,0xf0,0xff,0x7f,0x00,0x00,0x00,0x00,0x00,0x00};
static const unsigned char image_battery_0_bits[] = {0x00,0x00,0x00,0xf0,0xff,0x7f,0x08,0x00,0x80,0x08,0x02,0x82,0x0e,0x04,0x81,0x01,0x88,0x80,0x01,0x50,0x80,0x01,0x20,0x80,0x01,0x50,0x80,0x01,0x88,0x80,0x0e,0x04,0x81,0x08,0x02,0x82,0x08,0x00,0x80,0xf0,0xff,0x7f,0x00,0x00,0x00,0x00,0x00,0x00};
static const unsigned char image_dolph_cry_bits[] = {0x00,0x00,0xf0,0x7f,0x00,0x00,0x00,0x00,0x00,0x0e,0x80,0x03,0x00,0x00,0x00,0x80,0x01,0x00,0x0c,0x00,0x00,0x00,0x60,0x00,0x00,0x30,0x00,0x00,0x00,0x10,0x00,0x00,0x40,0x00,0x00,0x00,0x08,0x00,0x00,0x80,0x00,0x00,0x00,0x04,0x00,0x00,0x00,0x01,0x00,0x00,0x02,0x00,0x00,0x00,0x02,0x00,0x00,0x01,0x00,0x00,0x00,0x04,0x00,0x80,0x00,0x00,0x00,0x00,0x08,0x00,0x80,0x00,0x00,0x00,0x00,0x08,0x00,0x40,0x00,0x00,0x00,0x00,0x10,0x00,0x40,0x00,0x00,0x00,0x00,0x10,0x00,0x20,0x00,0x00,0x00,0x00,0x20,0x00,0x20,0x00,0x00,0x00,0x00,0x20,0x00,0x10,0x00,0x00,0x00,0x00,0x20,0x00,0x10,0x00,0x00,0x00,0x00,0x40,0x00,0x10,0x00,0x00,0x20,0x00,0x40,0x00,0x08,0x00,0x00,0x1e,0x00,0x44,0x00,0x08,0x00,0x00,0x00,0x00,0x58,0x00,0x08,0x00,0x00,0x00,0x00,0x40,0x00,0x08,0x00,0x07,0x00,0x00,0x40,0x00,0x04,0x00,0x1f,0x00,0x00,0x40,0x00,0x04,0x00,0xff,0x07,0x00,0x66,0x00,0x04,0x80,0xff,0x07,0x00,0x7e,0x00,0x04,0x40,0xfd,0x07,0x00,0x7e,0x00,0x04,0x20,0xf9,0x01,0x70,0x7c,0x00,0x04,0x90,0x00,0x00,0x81,0x38,0x00,0x04,0x90,0x00,0x40,0x00,0x21,0x00,0x02,0x90,0x00,0x00,0x00,0x22,0x00,0x02,0x60,0x00,0x00,0x00,0x24,0x00,0x02,0x00,0x00,0x00,0x00,0x28,0x00,0x02,0x00,0x00,0x00,0x00,0x30,0x00,0x02,0x00,0x00,0x1e,0x00,0x60,0x00,0x02,0x00,0x00,0xe1,0x00,0xc0,0x00,0x02,0x00,0x08,0x00,0x03,0x80,0x00,0x01,0x00,0x08,0x00,0x0c,0x00,0x01,0x01,0x00,0x10,0x00,0x10,0x00,0x01,0x01,0x00,0x00,0x00,0x60,0x00,0x01,0x01,0x00,0x00,0x18,0x80,0x01,0x01,0x01,0x00,0x00,0x78,0x00,0xfe,0x00,0x01,0x00,0x00,0xf0,0x01,0x80,0x00,0x00,0x00,0x00,0xe0,0x0f,0x40,0x00,0x00,0x00,0x00,0xc0,0x7f,0x20,0x00,0x00,0x00,0x00,0x80,0xff,0x1f,0x00,0x00,0x00,0x00,0x00,0xff,0x0f,0x00,0x00,0x00,0x00,0x00,0xfe,0x07,0x00,0x00,0x00,0x00,0x00,0xf8,0x07,0x00,0x00,0x00,0x00,0x00,0xc0,0x07,0x00,0x00,0x00,0x00,0x00,0x00,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x02,0x00};
static const unsigned char image_cross_small_bits[] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x03,0x03,0x86,0x01,0xcc,0x00,0x78,0x00,0x30,0x00,0x78,0x00,0xcc,0x00,0x86,0x01,0x03,0x03,0x00,0x00,0x00,0x00,0x00,0x00};
static const unsigned char image_hour_glass_75_bits[] = {0xff,0x07,0x02,0x02,0x02,0x02,0x8a,0x02,0xfa,0x02,0x74,0x01,0xa8,0x00,0x50,0x00,0x50,0x00,0x88,0x00,0x24,0x01,0x22,0x02,0x72,0x22,0xfa,0x02,0xfe,0x03,0xff,0x07};
static const unsigned char image_DolphinCommon_bits[] = {
  0x00,0x00,0x00,0x00,0xff,0x07,0x00,0x00,0x00,0x00,0xe0,0x01,0x3c,0x00,0x00,0x00,
  0x00,0x3c,0x00,0xe0,0x00,0x00,0x00,0x00,0x07,0x00,0x80,0x03,0x00,0x00,0x80,0x01,
  0x00,0x00,0x06,0x00,0x00,0xc0,0x00,0x00,0x00,0x0c,0x00,0x00,0x60,0x00,0x00,0x00,
  0x18,0x00,0x00,0x20,0x00,0x00,0x00,0x10,0x00,0x00,0x30,0x00,0x00,0x00,0x30,0x00,
  0x00,0x10,0x00,0x00,0x00,0x20,0x00,0x00,0x10,0x00,0x00,0x00,0x60,0x00,0x00,0x18,
  0x00,0x00,0x00,0x40,0x00,0x00,0x08,0x00,0x00,0x3f,0xc0,0x00,0x00,0x08,0x00,0x80,
  0x40,0x80,0x00,0x00,0x08,0x00,0x40,0xfe,0x80,0x00,0x00,0x0c,0x00,0x20,0xff,0x81,
  0x00,0x00,0x04,0x00,0xa0,0xf3,0x01,0x00,0x00,0x04,0x00,0xa0,0xf3,0x01,0xc0,0x03,
  0x04,0x00,0xa0,0xff,0x01,0x40,0x06,0x04,0x00,0xa0,0xff,0x01,0x40,0x04,0x04,0x00,
  0xa0,0xff,0x01,0x40,0x0c,0x0c,0x00,0x20,0xff,0x01,0x40,0x08,0x08,0x00,0x40,0x06,
  0x02,0x40,0x18,0xf8,0x03,0x80,0x03,0x04,0x40,0x10,0x0f,0x00,0x00,0x01,0x00,0x70,
  0xb0,0x01,0x00,0x00,0x20,0x00,0x1c,0x66,0x00,0x00,0x00,0x20,0x00,0x06,0x28,0x00,
  0x00,0x00,0x20,0x00,0x03,0x28,0x00,0x00,0x00,0x10,0x00,0x01,0x10,0x00,0x00,0x00,
  0x08,0x00,0x01,0x90,0x0f,0x00,0x00,0x06,0x00,0x01,0x50,0xf0,0x00,0xf0,0x01,0x00,
  0x05,0x28,0x00,0xff,0x0f,0x00,0x00,0x05,0x24,0x00,0x00,0x00,0x00,0x00,0x09,0x43,
  0x00,0x00,0x00,0x00,0x00,0xf3,0x80,0x01,0x00,0x00,0x00,0x06,0x80,0x0f,0x00,0x00,
  0x00,0x00,0x0c,0x80,0xf9,0x03,0x00,0x00,0x00,0x18,0x00,0x81,0xff,0x0f,0x00,0x00,
  0x10,0x00,0x81,0xff,0x07,0x00,0x00,0x10,0x00,0x81,0xff,0x03,0x00,0x00,0x10,0x00,
  0xc3,0xff,0x01,0x00,0x00,0x10,0x00,0x62,0x7d,0x00,0x00,0x00,0x18,0x00,0x32,0x01,
  0x00,0x00,0x00,0x08,0x00,0x1e,0x01,0x00,0x00,0x00,0x08,0x00,0x04,0x02,0x00,0x00,
  0x00,0x08,0x00,0x04,0x02,0x00,0x00,0x00,0x08,0x00,0x00,0x02,0x00,0x00,0x00
};
 
const unsigned char* currentBatteryImage = image_battery_full_bits;

// Define device states
enum DeviceState {
  NORMAL,
  ABOUT
};
DeviceState currentState = NORMAL;

// Function Prototypes
void performLCMeasurement();
void performSingleLCMeasurement();
void performResistanceMeasurement();
void handleTouch1();
void handleTouch2();
void handleTouch3();
void toggleMeasurementMode();
void onToggleMode();
void handleButton();
void showAboutScreen();
void resetDevice();
void wakeUpDisplay();
void enterDeepSleep();


void formatFiveDigits(float value, char* buffer, size_t bufferSize) {
  if (value >= 1000.0) {
    snprintf(buffer, bufferSize, "%.0f", value);
  } else if (value >= 100.0) {
    snprintf(buffer, bufferSize, "%.2f", value);
  } else if (value >= 10.0) {
    snprintf(buffer, bufferSize, "%.3f", value);
  } else if (value >= 1.0) {
    snprintf(buffer, bufferSize, "%.4f", value);
  } else if (value > 0.0) {
    snprintf(buffer, bufferSize, "%.5f", value);
  } else {
    snprintf(buffer, bufferSize, "0.0000");
  }
}

void resetDevice() {
  ESP.restart();
}

void showAboutScreen() {
  u8g2.clearBuffer();
  u8g2.setFontMode(1);
  u8g2.setBitmapMode(1);
  u8g2.drawXBM(70, 1, 56, 48, image_DolphinCommon_bits);
  u8g2.setFont(u8g2_font_6x10_tr);
  u8g2.drawStr(5, 23, "Aycardo");
  u8g2.drawStr(5, 12, "Abareta");
  u8g2.drawStr(5, 35, "Fernandez");
  u8g2.drawStr(5, 46, "Morales");
  u8g2.drawStr(5, 57, "Tizon");
  u8g2.setFont(u8g2_font_t0_12b_tr);
  u8g2.drawStr(78, 59, "01-2025");
  u8g2.sendBuffer();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_OUT, OUTPUT);
  pinMode(PIN_IN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(OUTPUT_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  digitalWrite(OUTPUT_PIN, LOW); // Default to Inductance mode (Relay LOW)

  u8g2.begin();

  // Initialize ADS1115
  if (!ads.begin()) {
    Serial.println("Failed to find ADS1115 chip. Check wiring.");
    // Optionally, display an error on the OLED and halt
  } else {
    Serial.println("ADS1115 Initialized.");
  }
  ads.setGain(GAIN_ONE); // For 3.3V system

  esp_sleep_enable_ext0_wakeup(GPIO_NUM_26, 0);

  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
  if (wakeup_reason == ESP_SLEEP_WAKEUP_EXT0) {
    wakeUpDisplay();
    singleMeasurementDone = false;
  }

  analogReadResolution(12);

  // New text-based boot screen
  u8g2.clearBuffer();
  u8g2.setFontMode(1);
  u8g2.setBitmapMode(1);
  u8g2.setFont(u8g2_font_t0_22b_tr);
  u8g2.drawStr(47, 48, "Meter");
  u8g2.setFont(u8g2_font_profont29_tr);
  u8g2.drawStr(22, 32, "LCR");
  u8g2.sendBuffer();

  Serial.println("LCR Meter");
  delay(1000); // Keep delay to show the new screen
}

void handleButton() {
  int buttonState = digitalRead(BUTTON_PIN);

  if (currentState == NORMAL) {
    if (buttonState == LOW && lastButtonState == HIGH) {
      buttonPressStartTime = millis();
    } else if (buttonState == HIGH && lastButtonState == LOW) {
      unsigned long pressDuration = millis() - buttonPressStartTime;
      if (pressDuration >= LONG_PRESS_DURATION) {
        currentState = ABOUT;
        showAboutScreen();
      } else {
        u8g2.clearBuffer();
        u8g2.setFontMode(1);
        u8g2.setBitmapMode(1);
        u8g2.setFont(u8g2_font_6x13_tr);
        u8g2.drawStr(66, 29, "Shutting ");
        u8g2.drawStr(66, 43, "Down...");
        u8g2.drawXBM(5, 5, 49, 54, image_dolph_cry_bits);
        u8g2.sendBuffer();
        delay(1000);
        enterDeepSleep();
      }
    }
    lastButtonState = buttonState;
  } else if (currentState == ABOUT) {
    if (buttonState == LOW && lastButtonState == HIGH) {
      resetDevice();
    }
    lastButtonState = buttonState;
  }
}

void enterDeepSleep() {
  u8g2.clear();
  u8g2.sendBuffer();
  esp_deep_sleep_start();
}

void wakeUpDisplay() {
  u8g2.clearBuffer();
  u8g2.setFontMode(1);
  u8g2.setBitmapMode(1);
  u8g2.drawXBM(57, 12, 11, 16, image_hour_glass_75_bits);
  u8g2.setFont(u8g2_font_6x10_tr);
  u8g2.drawStr(29, 43, "Waking up...");
  u8g2.sendBuffer();
}

void handleTouch1() {
  int touchValue = touchRead(TOUCH_PIN);
  bool currentTouchState = (touchValue < TOUCH_THRESHOLD);
  if (currentTouchState && !lastTouchState && (millis() - lastDebounceTime > DEBOUNCE_DELAY)) {
    toggleMeasurementMode();
    lastDebounceTime = millis();
  }
  lastTouchState = currentTouchState;
}

void toggleMeasurementMode() {
  if (currentMeasurementMode == MEASURE_INDUCTANCE) {
    // Switching from Inductance to Capacitance
    currentMeasurementMode = MEASURE_CAPACITANCE;
    refComponentStr = "L: 36uH";
    topLabelStr = "Cap:";
    digitalWrite(OUTPUT_PIN, HIGH); // Relay HIGH for Capacitance mode (L_REF)
    Serial.println("Mode: Capacitance. Relay: HIGH");

  } else if (currentMeasurementMode == MEASURE_CAPACITANCE) {
    // Switching from Capacitance to Resistance
    currentMeasurementMode = MEASURE_RESISTANCE;
    refComponentStr = "R: 5.1k";
    topLabelStr = "Resistance";
    digitalWrite(OUTPUT_PIN, LOW); // Relay LOW for Resistance mode
    Serial.println("Mode: Resistance. Relay: LOW");

  } else { // MEASURE_RESISTANCE
    // Switching from Resistance to Inductance
    currentMeasurementMode = MEASURE_INDUCTANCE;
    refComponentStr = "C: 100nF";
    topLabelStr = "Ind:";
    digitalWrite(OUTPUT_PIN, LOW); // Relay LOW for Inductance mode (C_REF)
    Serial.println("Mode: Inductance. Relay: LOW");
  }
  singleMeasurementDone = false; 
  validMeasurement = false;
}

void handleTouch2() {
  int touchValue2 = touchRead(TOUCH_PIN2);
  bool currentTouchState2 = (touchValue2 < TOUCH_THRESHOLD);
  if (currentTouchState2 && !lastTouchState2 && (millis() - lastDebounceTime2 > DEBOUNCE_DELAY)) {
    mode = (mode == "Continuous") ? "Single" : "Continuous";
    onToggleMode();
    singleMeasurementDone = false;
    lastDebounceTime2 = millis();
  }
  lastTouchState2 = currentTouchState2;
}

void onToggleMode() {
  Serial.print("Display mode set to ");
  Serial.println(mode);
}

void handleTouch3() {
  int touchValue3 = touchRead(TOUCH_PIN3);
  bool currentTouchState3 = (touchValue3 < TOUCH_THRESHOLD);
  if (currentTouchState3 && !lastTouchState3 && (millis() - lastDebounceTime3 > DEBOUNCE_DELAY)) {
    if (mode == "Single") {
      if(currentMeasurementMode == MEASURE_RESISTANCE) {
        performResistanceMeasurement();
      } else {
        performSingleLCMeasurement();
      }
      singleMeasurementDone = true;
    }
    lastDebounceTime3 = millis();
  }
  lastTouchState3 = currentTouchState3;
}

void performLCMeasurement() {
  digitalWrite(LED_PIN, HIGH);
  validMeasurement = false;
  frequency = 0.0;
  inductance_uH = 0.0;
  capacitance_pF = 0.0;

  float sumHighTime = 0.0;
  float sumLowTime = 0.0;
  int validSamples = 0;

  for (int i = 0; i < 2; i++) {
    digitalWrite(PIN_OUT, HIGH); delay(1); digitalWrite(PIN_OUT, LOW);
    unsigned long highTime = pulseIn(PIN_IN, HIGH, 30000);
    unsigned long lowTime = pulseIn(PIN_IN, LOW, 30000);
    if (highTime > 0 && lowTime > 0) {
      sumHighTime += highTime; sumLowTime += lowTime; validSamples++;
    } else if (i == 0) {
      digitalWrite(LED_PIN, LOW); return;
    }
    delay(20);
  }

  if (validSamples > 0) {
    float avgPeriod = (sumHighTime + sumLowTime) / validSamples;
    frequency = 1.0e6 / avgPeriod;
    if (currentMeasurementMode == MEASURE_INDUCTANCE) {
      inductance = 1.0 / (4.0 * M_PI * M_PI * frequency * frequency * C_REF);
      inductance_uH = inductance * 1e6;
    } else {
      capacitance_F = 1.0 / (4.0 * M_PI * M_PI * frequency * frequency * L_REF);
      capacitance_uF = capacitance_F * 1e6;
      capacitance_nF = capacitance_F * 1e9;
      capacitance_pF = capacitance_F * 1e12;
    }
    validMeasurement = true;
  }
  digitalWrite(LED_PIN, LOW);
}

void performSingleLCMeasurement() {
  digitalWrite(LED_PIN, HIGH);
  validMeasurement = false;
  frequency = 0.0;
  inductance_uH = 0.0;
  capacitance_pF = 0.0;

  float sumHighTime = 0.0;
  float sumLowTime = 0.0;
  int validSamples = 0;

  for (int i = 0; i < NUM_SAMPLES; i++) {
    digitalWrite(PIN_OUT, HIGH); delay(5); digitalWrite(PIN_OUT, LOW);
    unsigned long highTime = pulseIn(PIN_IN, HIGH, 10000);
    unsigned long lowTime = pulseIn(PIN_IN, LOW, 10000);
    if (highTime > 0 && lowTime > 0) {
      sumHighTime += highTime; sumLowTime += lowTime; validSamples++;
    }
    delay(20);
  }

  if (validSamples >= NUM_SAMPLES * 0.8) {
    float avgPeriod = (sumHighTime + sumLowTime) / validSamples;
    frequency = 1.0e6 / avgPeriod;
    if (currentMeasurementMode == MEASURE_INDUCTANCE) {
      inductance = 1.0 / (4.0 * M_PI * M_PI * frequency * frequency * C_REF);
      inductance_uH = inductance * 1e6;
    } else {
      capacitance_F = 1.0 / (4.0 * M_PI * M_PI * frequency * frequency * L_REF);
      capacitance_uF = capacitance_F * 1e6;
      capacitance_nF = capacitance_F * 1e9;
      capacitance_pF = capacitance_F * 1e12;
    }
    validMeasurement = true;
  } else {
    validMeasurement = false;
  }
  digitalWrite(LED_PIN, LOW);
}

void performResistanceMeasurement() {
    digitalWrite(LED_PIN, HIGH);
    
    const int NUM_R_SAMPLES = 8;
    float v_out_sum = 0;
    float v_in_sum = 0;

    for (int i = 0; i < NUM_R_SAMPLES; i++) {
        v_out_sum += ads.computeVolts(ads.readADC_SingleEnded(0));
        v_in_sum += ads.computeVolts(ads.readADC_SingleEnded(1));
        delay(10);
    }

    float v_out_avg = v_out_sum / NUM_R_SAMPLES;
    float v_in_avg = v_in_sum / NUM_R_SAMPLES;

    if (v_out_avg >= (v_in_avg * 0.995)) {
        resistance_Ohms = OPEN_CIRCUIT;
    } else if (v_out_avg <= 0.0015) {
        resistance_Ohms = SHORT_CIRCUIT;
    } else {
        resistance_Ohms = (v_out_avg * R1_VALUE) / (v_in_avg - v_out_avg);
        if (resistance_Ohms > 20000000) { // Cap at 20 MOhms
             resistance_Ohms = OPEN_CIRCUIT;
        }
    }
    validMeasurement = true; // Measurement is always considered "valid" now
    digitalWrite(LED_PIN, LOW);
}


void loop() {
  handleButton();

  if (currentState == NORMAL) {
    // --- Battery Handling ---
    int adcValue = analogRead(ANALOG_PIN);
    float voltageAtPin = (adcValue / ADC_RESOLUTION) * VREF;
    float batteryVoltage = (voltageAtPin * (R1_BATT + R2_BATT) / R2_BATT) + 0.4;
    float batteryPercentage = constrain((batteryVoltage - BATTERY_EMPTY) / (BATTERY_FULL - BATTERY_EMPTY) * 100, 0, 100);

    const unsigned char* newBatteryImage;
    if (batteryPercentage >= 83) newBatteryImage = image_battery_full_bits;
    else if (batteryPercentage >= 67) newBatteryImage = image_battery_83_bits;
    else if (batteryPercentage >= 50) newBatteryImage = image_battery_67_bits;
    else if (batteryPercentage >= 33) newBatteryImage = image_battery_50_bits;
    else if (batteryPercentage >= 17) newBatteryImage = image_battery_33_bits;
    else if (batteryPercentage > 0) newBatteryImage = image_battery_17_bits;
    else newBatteryImage = image_battery_0_bits;
    currentBatteryImage = newBatteryImage;

    // --- Input and Measurement Handling ---
    handleTouch1();
    handleTouch2();
    handleTouch3();

    if (mode == "Continuous") {
      if(currentMeasurementMode == MEASURE_RESISTANCE){
        performResistanceMeasurement();
      } else {
        performLCMeasurement();
      }
      singleMeasurementDone = false;
    } else { // Single Mode
      if (!singleMeasurementDone) {
        frequency = 0.0;
        inductance_uH = 0.0;
        capacitance_pF = 0.0;
        resistance_Ohms = 0.0;
        validMeasurement = false;
      }
    }

    // --- Display Update ---
    u8g2.clearBuffer();
    u8g2.setFontMode(1);
    u8g2.setBitmapMode(1);

    // --- Common UI Elements ---
    u8g2.setFont(u8g2_font_6x10_tr);
    u8g2.drawStr(65, 59, mode.c_str());
    u8g2.drawStr(4, 59, refComponentStr.c_str());
    u8g2.drawLine(0, 47, 128, 47);
    u8g2.drawLine(58, 63, 58, 48);
    u8g2.drawLine(128, 23, 0, 23);
    u8g2.drawXBM(98, 3, 24, 16, currentBatteryImage);

    char valueStr[10];
    char frequencyStr[10];
    const char* valueUnit;

    // --- Mode-Specific UI ---
    if (currentMeasurementMode == MEASURE_RESISTANCE) {
        u8g2.setFont(u8g2_font_t0_12_tr);
        u8g2.drawStr(4, 16, topLabelStr.c_str());

        if (mode == "Single" && !singleMeasurementDone) {
            u8g2.setFont(u8g2_font_t0_22b_tr);
            u8g2.drawStr(25, 43, "Ready");
        } else if (resistance_Ohms == OPEN_CIRCUIT) {
            u8g2.setFont(u8g2_font_t0_14b_tr);
            u8g2.drawStr(35, 40, "Open Ckt");
        } else if (resistance_Ohms == SHORT_CIRCUIT) {
            u8g2.setFont(u8g2_font_t0_14b_tr);
            u8g2.drawStr(32, 40, "Short Ckt");
        }
        else {
            float displayValue = resistance_Ohms;
            if (resistance_Ohms >= 1000000) {
                displayValue = resistance_Ohms / 1000000.0;
                valueUnit = "M";
            } else if (resistance_Ohms >= 1000) {
                displayValue = resistance_Ohms / 1000.0;
                valueUnit = "k";
            } else {
                valueUnit = ""; // No prefix for ohms
            }
            formatFiveDigits(displayValue, valueStr, sizeof(valueStr));
            u8g2.setFont(u8g2_font_t0_22b_tr);
            u8g2.drawStr(25, 43, valueStr);
            u8g2.setFont(u8g2_font_t0_22_tr);
            u8g2.drawStr(98, 42, valueUnit);
            u8g2.drawGlyph(110, 42, 0x03A9); // Omega symbol
        }
    } else { // LC Measurement modes
        u8g2.setFont(u8g2_font_t0_12_tr);
        u8g2.drawStr(4, 16, topLabelStr.c_str());
        
        if (frequency > 999.99) {
            snprintf(frequencyStr, sizeof(frequencyStr), "%.2fkHz", frequency / 1000.0);
        } else {
            snprintf(frequencyStr, sizeof(frequencyStr), "%.2fHz", frequency);
        }
        u8g2.drawStr(36, 16, frequencyStr);

        if ((mode == "Single" && !singleMeasurementDone)) {
            u8g2.setFont(u8g2_font_t0_22b_tr);
            u8g2.drawStr(25, 43, "Ready");
        } else if (!validMeasurement) {
            u8g2.setFont(u8g2_font_t0_14b_tr);
            u8g2.drawStr(41, 40, "Pls Retry");
            u8g2.drawXBM(22, 27, 10, 16, image_cross_small_bits);
        } else {
            float displayValue;
            if (currentMeasurementMode == MEASURE_INDUCTANCE) {
                if (inductance_uH >= 1000.0) { displayValue = inductance_uH / 1000.0; valueUnit = "mH"; }
                else if (inductance_uH < 1.0 && inductance_uH > 0.0) { displayValue = inductance_uH * 1000.0; valueUnit = "nH"; }
                else { displayValue = inductance_uH; valueUnit = "uH"; }
            } else { // MEASURE_CAPACITANCE
                if (capacitance_uF >= 1.0) { displayValue = capacitance_uF; valueUnit = "uF"; }
                else if (capacitance_nF >= 1.0) { displayValue = capacitance_nF; valueUnit = "nF"; }
                else { displayValue = capacitance_pF; valueUnit = "pF"; }
            }
            formatFiveDigits(displayValue, valueStr, sizeof(valueStr));
            u8g2.setFont(u8g2_font_t0_22b_tr);
            u8g2.drawStr(25, 43, valueStr);
            u8g2.setFont(u8g2_font_t0_22_tr);
            u8g2.drawStr(98, 42, valueUnit);
        }
    }
    u8g2.sendBuffer();
  } else if (currentState == ABOUT) {
    // Do nothing in the loop
  }
}

// End of Code
