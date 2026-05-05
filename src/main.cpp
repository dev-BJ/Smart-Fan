
/*
 * Smart Fan Controller Firmware
 * Arduino UNO (ATmega328P) - PlatformIO compatible
 *
 * Features:
 * - LM35 temperature sensor reading
 * - I2C LCD display (16x2)
 * - PWM fan control via MOSFET
 * - Manual/Automatic mode switching with EEPROM persistence
 * - Relay control for mode switching
 * - Status LEDs (Red=Manual, Yellow=Auto)
 * - Button debouncing
 * - Error handling
 */

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <EEPROM.h>

// ============================================
// PIN CONFIGURATION
// ============================================
const uint8_t PIN_LM35 = A0;       // Temperature sensor
const uint8_t PIN_MOSFET_PWM = 9;  // Fan PWM control
const uint8_t PIN_MODE_BUTTON = 7; // Mode switch button
const uint8_t PIN_RELAY = 8;       // Relay control
const uint8_t PIN_LED_RED = 6;     // Manual mode indicator
const uint8_t PIN_LED_GREEN = 5;   // Auto mode indicator

// ============================================
// CONSTANTS
// ============================================
const uint8_t EEPROM_MODE_ADDR = 0; // EEPROM address for mode storage
const uint8_t MODE_MANUAL = 0;
const uint8_t MODE_AUTO = 1;

// LCD I2C address (common: 0x27 or 0x3F)
const uint8_t LCD_ADDR = 0x27;
const uint8_t LCD_COLS = 16;
const uint8_t LCD_ROWS = 2;

// Temperature thresholds (in tenths of degree C for integer math)
// Using integer math: 25.0°C = 250, 30.0°C = 300, etc.
const int16_t TEMP_THRESHOLD_LOW = 25.0;  // 25.0°C
const int16_t TEMP_THRESHOLD_MID = 30.0;  // 30.0°C
const int16_t TEMP_THRESHOLD_HIGH = 35.0; // 35.0°C
const int16_t TEMP_THRESHOLD_MAX = 40.0;  // 40.0°C

// PWM values for temperature ranges
const uint8_t PWM_OFF = 0;
const uint8_t PWM_LOW = 80;
const uint8_t PWM_MID = 120;
const uint8_t PWM_HIGH = 180;
const uint8_t PWM_MAX = 255;

// Timing constants (milliseconds)
const uint32_t WELCOME_DELAY = 2000;
const uint32_t LCD_UPDATE_INTERVAL = 500;
const uint32_t BUTTON_DEBOUNCE_MS = 200;
const uint32_t EEPROM_WRITE_INTERVAL = 500; // Min time between EEPROM writes
const uint32_t SENSOR_READ_INTERVAL = 250;

// ============================================
// GLOBAL STATE VARIABLES
// ============================================
LiquidCrystal_I2C lcd(LCD_ADDR, LCD_COLS, LCD_ROWS);

uint8_t currentMode = MODE_MANUAL; // Current operating mode
float currentTemp = 0;             // Temperature in tenths of degree C
uint8_t currentPWM = 0;            // Current fan PWM value

// Timing variables (using millis())
uint32_t lastLcdUpdate = 0;
uint32_t lastSensorRead = 0;
uint32_t lastButtonPress = 0;
uint32_t lastEepromWrite = 0;
uint32_t welcomeStartTime = 0;

// Button state
uint8_t lastButtonState = LOW;
bool welcomeComplete = false;

// Error flags
bool sensorError = false;
bool lcdError = false;

// ============================================
// FUNCTION PROTOTYPES
// ============================================
void initHardware(void);
void initLCD(void);
void readTemperature(void);
void displayStatus(void);
void updateLEDs(void);
void controlFanPWM(void);
void handleButton(void);
void switchMode(void);
void loadModeFromEEPROM(void);
void saveModeToEEPROM(void);
void showWelcome(void);
void showError(const char *line1, const char *line2);
uint8_t calculatePWM(int16_t temp);
int16_t adcToTemp(uint16_t adcValue);

// ============================================
// SETUP
// ============================================
void setup()
{
  Serial.begin(9600);
  // Serial.println("Starting Smart Fan Controller...");
  initHardware();
  initLCD();
  loadModeFromEEPROM();
  showWelcome();
  // Serial.println("Initialization complete.");
}

// ============================================
// MAIN LOOP
// ============================================
void loop()
{
  uint32_t currentMillis = millis();

  // Handle welcome screen timing
  if (!welcomeComplete)
  {
    if (currentMillis - welcomeStartTime >= WELCOME_DELAY)
    {
      welcomeComplete = true;
      lcd.clear();
    }
    else
    {
      return; // Skip rest of loop during welcome
    }
  }

  // Read temperature at intervals
  if (currentMillis - lastSensorRead >= SENSOR_READ_INTERVAL)
  {
    lastSensorRead = currentMillis;
    readTemperature();
  }

  // Handle button press
  handleButton();

  // Update display at intervals (to reduce flicker/I2C traffic)
  if (currentMillis - lastLcdUpdate >= LCD_UPDATE_INTERVAL)
  {
    lastLcdUpdate = currentMillis;
    displayStatus();
  }

  // Update outputs
  updateLEDs();
  controlFanPWM();
}

// ============================================
// HARDWARE INITIALIZATION
// ============================================
void initHardware(void)
{
  // Configure GPIO pins
  pinMode(PIN_MODE_BUTTON, INPUT);
  pinMode(PIN_RELAY, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_MOSFET_PWM, OUTPUT);

  // Initialize outputs to safe state
  digitalWrite(PIN_RELAY, HIGH); // Relay ON in manual mode
  digitalWrite(PIN_LED_RED, LOW);
  digitalWrite(PIN_LED_GREEN, LOW);
  analogWrite(PIN_MOSFET_PWM, 0);

  // Initialize timing
  welcomeStartTime = millis();
}

// ============================================
// LCD INITIALIZATION
// ============================================
void initLCD(void)
{
  Wire.begin();
  lcd.init();
  // lcd.backlight();

  // Check if LCD is responding
  Wire.beginTransmission(LCD_ADDR);
  uint8_t error = Wire.endTransmission();

  if (error != 0)
  {
    lcdError = true;
    // Blink LEDs to indicate LCD error
    for (uint8_t i = 0; i < 5; i++)
    {
      digitalWrite(PIN_LED_RED, HIGH);
      digitalWrite(PIN_LED_GREEN, HIGH);
      delay(100);
      digitalWrite(PIN_LED_RED, LOW);
      digitalWrite(PIN_LED_GREEN, LOW);
      delay(100);
    }
  }
  else
  {
    lcd.backlight();
    lcdError = false;
  }
}

// ============================================
// WELCOME SCREEN
// ============================================
void showWelcome(void)
{
  if (!lcdError)
  {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Smart Fan System");
    lcd.setCursor(0, 1);
    lcd.print("Initializing...");
  }
}

// ============================================
// TEMPERATURE READING
// ============================================
void readTemperature(void)
{
  // Read ADC value
  uint16_t adcValue = analogRead(PIN_LM35);

  // Sanity check: ADC should be in valid range
  // LM35 outputs 0-1.5V (0-150°C), so ADC should be 0-307
  // Allow some margin: 0-400 (0-1.95V)
  // if (adcValue > 400)
  // {
  //   sensorError = true;
  //   currentTemp = 0;
  //   return;
  // }

  // Convert ADC to temperature (tenths of degree C)
  // Formula: temp_C = (ADC * 5.0 / 1023) * 100
  // For integer math: temp = (ADC * 500) / 1023
  currentTemp = (float)((adcValue * 500UL) / 1023);
  // Serial.print("Current Temp: ");
  // Serial.println(currentTemp);

  // Additional sanity check: -10°C to 80°C range
  if (currentTemp < -10.0 || currentTemp > 80.0)
  {
    sensorError = true;
  }
  else
  {
    sensorError = false;
  }
}

// ============================================
// DISPLAY STATUS
// ============================================
void displayStatus(void)
{
  if (lcdError)
    return;

  lcd.clear();

  // Line 1: Temperature
  if (currentMode == MODE_MANUAL)
  {
    lcd.setCursor(0, 0);
    lcd.print("Temp: ");
  }
  if (sensorError)
  {
    lcd.print("Error");
  }
  else
  {
    // Print temperature with one decimal place
    // currentTemp is in tenths, so 295 = 29.5
    // lcd.print(currentTemp / 10);
    lcd.print(currentTemp, 1); // Print with 1 decimal place
    // lcd.print(".");
    // lcd.print(currentTemp % 10);
    lcd.print(" C");
  }

  // Line 1: Mode
  if (currentMode == MODE_MANUAL)
  {
    lcd.setCursor(0, 1);
    lcd.print("Mode: ");
  }
  else
  {
    lcd.setCursor(10, 0);
  }
  // lcd.print("Mode: ");
  lcd.print(currentMode == MODE_AUTO ? "AUTO" : "MANUAL");

  // Line 2: Fan Status
  lcd.setCursor(0, 1);
  if (currentMode == MODE_AUTO)
  {
    if (sensorError)
    {
      lcd.print("Fan: Error");
    }
    else
    {
      lcd.print("Fan: ");
      lcd.print(currentPWM / 255.0 * 100, 1); // Show PWM as percentage with 1 decimal place
      lcd.print("%");
    }
  }
  // else
  // {
  //   lcd.print("Fan: OFF");
  // }
}

// ============================================
// UPDATE LEDS
// ============================================
void updateLEDs(void)
{
  if (currentMode == MODE_AUTO)
  {
    digitalWrite(PIN_LED_GREEN, HIGH);
    digitalWrite(PIN_LED_RED, LOW);
  }
  else
  {
    digitalWrite(PIN_LED_RED, HIGH);
    digitalWrite(PIN_LED_GREEN, LOW);
  }
}

// ============================================
// CALCULATE PWM BASED ON TEMPERATURE
// ============================================
uint8_t calculatePWM(float temp)
{
  // temp is in tenths of degree C

  if (temp < TEMP_THRESHOLD_LOW)
  {
    return PWM_OFF;
  }
  else if (temp >= TEMP_THRESHOLD_MAX)
  {
    return PWM_MAX;
  }
  else if (temp >= TEMP_THRESHOLD_HIGH)
  {
    // 35°C to 40°C: map 180-255
    // Linear interpolation
    int32_t range = TEMP_THRESHOLD_MAX - TEMP_THRESHOLD_HIGH; // 50
    int32_t offset = temp - TEMP_THRESHOLD_HIGH;              // 0-50
    return PWM_HIGH + (uint8_t)((offset * (PWM_MAX - PWM_HIGH)) / range);
  }
  else if (temp >= TEMP_THRESHOLD_MID)
  {
    // 30°C to 35°C: map 120-180
    int32_t range = TEMP_THRESHOLD_HIGH - TEMP_THRESHOLD_MID; // 50
    int32_t offset = temp - TEMP_THRESHOLD_MID;               // 0-50
    return PWM_MID + (uint8_t)((offset * (PWM_HIGH - PWM_MID)) / range);
  }
  else
  {
    // 25°C to 30°C: map 80-120
    int32_t range = TEMP_THRESHOLD_MID - TEMP_THRESHOLD_LOW; // 50
    int32_t offset = temp - TEMP_THRESHOLD_LOW;              // 0-50
    return PWM_LOW + (uint8_t)((offset * (PWM_MID - PWM_LOW)) / range);
  }
}

// ============================================
// CONTROL FAN PWM
// ============================================
void controlFanPWM(void)
{
  if (currentMode == MODE_AUTO && !sensorError)
  {
    uint8_t targetPWM = calculatePWM(currentTemp);
    Serial.print("Target PWM: ");
    Serial.println(targetPWM);

    // Clamp PWM to valid range
    if (targetPWM > 255)
      targetPWM = 255;

    // Simple ramping: limit change rate to avoid sudden jumps
    int16_t pwmDiff = (int16_t)targetPWM - (int16_t)currentPWM;
    if (pwmDiff > 10)
    {
      currentPWM += 10;
    }
    else if (pwmDiff < -10)
    {
      currentPWM -= 10;
    }
    else
    {
      currentPWM = targetPWM;
    }

    analogWrite(PIN_MOSFET_PWM, currentPWM);
    digitalWrite(PIN_RELAY, LOW); // Relay OFF in auto mode
  }
  else
  {
    // Manual mode or sensor error
    currentPWM = 0;
    analogWrite(PIN_MOSFET_PWM, 0);
    digitalWrite(PIN_RELAY, HIGH); // Relay ON in manual mode
  }
}

// ============================================
// HANDLE BUTTON PRESS
// ============================================
void handleButton(void)
{
  uint32_t currentMillis = millis();
  uint8_t buttonState = digitalRead(PIN_MODE_BUTTON);

  // Check for button press (LOW because of INPUT_PULLUP)
  if (buttonState == HIGH && lastButtonState == LOW)
  {
    // Debounce check
    if (currentMillis - lastButtonPress >= BUTTON_DEBOUNCE_MS)
    {
      lastButtonPress = currentMillis;
      switchMode();
    }
  }

  lastButtonState = buttonState;
}

// ============================================
// SWITCH MODE
// ============================================
void switchMode(void)
{
  // Toggle mode
  currentMode = (currentMode == MODE_AUTO) ? MODE_MANUAL : MODE_AUTO;

  // Reset PWM when switching
  currentPWM = 0;
  analogWrite(PIN_MOSFET_PWM, 0);

  // Show confirmation on LCD
  if (!lcdError)
  {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Mode Changed");
    lcd.setCursor(0, 1);
    lcd.print(currentMode == MODE_AUTO ? "AUTO MODE" : "MANUAL MODE");
  }

  // Update relay immediately
  digitalWrite(PIN_RELAY, (currentMode == MODE_AUTO) ? HIGH : LOW);

  // Update LEDs immediately
  updateLEDs();

  // Save to EEPROM (with rate limiting)
  saveModeToEEPROM();

  // Reset LCD update timer to show confirmation for a moment
  lastLcdUpdate = millis();
}

// ============================================
// LOAD MODE FROM EEPROM
// ============================================
void loadModeFromEEPROM(void)
{
  uint8_t savedMode = EEPROM.read(EEPROM_MODE_ADDR);
  // Serial.print("Saved mode from EEPROM: ");
  // Serial.println(savedMode);

  // Validate saved mode
  if (savedMode == MODE_AUTO || savedMode == MODE_MANUAL)
  {
    currentMode = savedMode;
  }
  else
  {
    // Invalid value, reset to manual and save
    currentMode = MODE_MANUAL;
    EEPROM.write(EEPROM_MODE_ADDR, MODE_MANUAL);

    // Show EEPROM reset warning
    if (!lcdError)
    {
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("EEPROM Reset");
      lcd.setCursor(0, 1);
      lcd.print("Default Mode");
      delay(1500);
    }
  }
}

// ============================================
// SAVE MODE TO EEPROM
// ============================================
void saveModeToEEPROM(void)
{
  uint32_t currentMillis = millis();

  // Rate limiting to prevent EEPROM wear
  if (currentMillis - lastEepromWrite >= EEPROM_WRITE_INTERVAL)
  {
    Serial.print("Saving mode to EEPROM: ");
    Serial.println(currentMode);
    lastEepromWrite = currentMillis;
    EEPROM.write(EEPROM_MODE_ADDR, currentMode);
  }
}

// ============================================
// SHOW ERROR MESSAGE
// ============================================
void showError(const char *line1, const char *line2)
{
  if (!lcdError)
  {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print(line1);
    lcd.setCursor(0, 1);
    lcd.print(line2);
  }
}