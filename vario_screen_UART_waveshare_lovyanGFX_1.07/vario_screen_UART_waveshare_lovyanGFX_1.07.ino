// File: vario_screen_UART_waveshare_LGFX.ino
// Adapted for LovyanGFX (LGFX) on ESP32-C6
// Version: 1.07

// --- LGFX Inclusions ---
#include "LGFX_Config.hpp"
static LGFX lcd;

// --- Other Libraries ---
#include <Wire.h>
#include <EEPROM.h>
#include <SPI.h>
#include <HardwareSerial.h>
#include <ArduinoJson.h>
#include <cmath>
#include <cstring>
#include <algorithm> // For std::min/max

// --- Firmware Version ---
const char* FIRMWARE_VERSION = "1.07";

// Buttons
#define BUTTON_MODE 18
#define BUTTON_PLUS 19
#define BUTTON_MINUS 20

// UART Serial Initialization
HardwareSerial SerialPort(0); // UART0 default

// EEPROM
#define EEPROM_SIZE 5 

// Configuration Variables
const bool screenOrientationPortrait = false; 

// Flight Variables
float Altitude = 0.0; 
float takeOffAltitude = 0.0; 
float altitudeDifference = 0.0; 
float displayAltitudeDifference = 0.0; 
float lastDisplayedAltitude = 0.0; 
float maxPositiveDifference = 0.0; 
float maxNegativeDifference = 0.0; 
float lastDPlus = -1.0; 
float lastDMinus = -1.0; 
float seaLevelPressure = 1013.0; 
float pressure = 0;
float climbRate= 0; 
float displayClimbRate = 0.0; 
float lastclimbRate = 0;

// totalFlightTimeMillis accumulates total flight time
unsigned long totalFlightTimeMillis = 0; 
unsigned long prevMillis = 0;

// --- 20ms OPTIMIZATION ---
const unsigned long interval = 20; // 20ms (50Hz) loop

// Climb Rate Limits 
const float climbRateMin = -5.0; 
const float climbRateMax = 5.0;  

unsigned long lastMinutes = 0;
int volSel = 0;

// Smoothing Factors
const float SMOOTHING_FACTOR_VARIO = 0.2; 
const float SMOOTHING_FACTOR_ALT = 0.05; 

// --- Standard LGFX Colors ---
#define TFT_BLACK     0x0000
#define TFT_WHITE     0xFFFF
#define TFT_RED       0xF800
#define TFT_LIME      0x09FF 
#define TFT_GREEN     0x07E0
#define TFT_CYAN      0x07FF 
#define TFT_MAGENTA   0xF81F 
#define TFT_YELLOW    0xFFE0 
#define TFT_GRAY      0x8410
#define TFT_VL_GRAY   0xE71C

// Re-mapping (for compatibility)
#define ST77XX_BLACK  TFT_BLACK
#define ST77XX_WHITE  TFT_WHITE
#define ST77XX_LIME   TFT_LIME
#define ST77XX_GREEN  TFT_GREEN 
#define ST77XX_MAGENTA TFT_MAGENTA
#define ST77XX_GRAY   TFT_GRAY
#define ST77XX_VL_GRAY TFT_VL_GRAY
#define ST77XX_YELLOW TFT_YELLOW
#define ST77XX_CYAN   TFT_CYAN 
#define ST77XX_RED    TFT_RED 

// --- VERTICAL BARGRAPH DEFINITIONS (Right side) ---
#define V_BARGRAPH_WIDTH  64  
#define V_BARGRAPH_HEIGHT 102 
#define V_BARGRAPH_X      244 
#define V_BARGRAPH_Y      43  
#define V_SEGMENT_COUNT   51  
#define V_MIDDLE_SEGMENT  25 
#define V_SEGMENT_HEIGHT  (V_BARGRAPH_HEIGHT / V_SEGMENT_COUNT) 

float sensitivity = 0.2; // 0.2 m/s per segment

// Takeoff Detection Variables
#define VSPEECH_HISTORY_SIZE 250 
float vSpeedsHistory[VSPEECH_HISTORY_SIZE] = {0.0};
int vSpeedsIndex = 0;
bool isFlying = false; 
bool lastIsFlying = false; 
bool initialAltitudeSet = false; 
const float TAKE_OFF_VARIANCE_THRESHOLD = 0.5; 
const float LANDING_VARIANCE_THRESHOLD = 0.1; 
const float LANDING_MEAN_THRESHOLD = 0.5;      
int lastActiveVSegment = V_MIDDLE_SEGMENT; 

// --- SELECTIVE REFRESH STATE VARIABLES ---
// Stores the previously displayed string (Altitude: 5 slots)
char lastAltString[6] = "     ";      
// Stores the previously displayed string (Vario: 4 slots)
char lastVarioString[5] = "    ";    
// Stores the last Vario color (to force redraw on color change)
static uint16_t lastVarioColor = ST77XX_BLACK; 

// --- Alignment Constants for Large Digits ---
const int ALIGN_X_END_DIGIT = 135;   
const int UNIT_X_START = 205; 
const int CLEAR_STOP_X = 200;

// Estimated Character Width (Size 6 for Alt, Size 5 for Vario)
const int CHAR_WIDTH_6_EST = 36; // LGFX size 6 (approx)
const int CHAR_WIDTH_5_EST = 30; // LGFX size 5 (approx)

const int INDICATOR_X = 230; 
const int INDICATOR_Y = 10; 
const int INDICATOR_HEIGHT = 18; 
const int INDICATOR_WIDTH = 1; 

const int FRAME_RIGHT_X = 309; 
const int FRAME_RIGHT_CLEAR_LIMIT = FRAME_RIGHT_X - 1; 

// --- KEY FUNCTION FOR FLICKER OPTIMIZATION ---
// Draws only characters that have changed to avoid screen flickering
void optimizedDigitDraw(LGFX& l, const char* newStr, char* lastStr, int totalSlots, 
                        int charWidth, int textSize, uint16_t color, 
                        int alignXEndDigit, int yPos, bool forceAllRedraw) 
{
    // Determine START X position for all slots
    int startX = alignXEndDigit - (totalSlots * charWidth); 
    
    // Apply manual offset adjustments based on text size
    if (textSize == 6) { // Altitude
        startX += 59; 
    } else if (textSize == 5) { // Vario (Centered)
        startX += 40; 
    }
    
    int currentX = startX;
    const int TEXT_HEIGHT = textSize * 8;
    
    // Default margin for clearing (for digits 1 to N-1)
    const int CLEAR_MARGIN = 2; 

    // Iterate through all defined slots
    for (int i = 0; i < totalSlots; i++) {
        
        char newChar = (i < (int)strlen(newStr)) ? newStr[i] : ' ';
        char lastChar = (i < (int)strlen(lastStr)) ? lastStr[i] : ' ';
        
        // Redraw if character changes OR if global color change forces redraw
        if (newChar != lastChar || forceAllRedraw) {
            
            // 1. SELECTIVE CLEARING
            int currentClearMargin = CLEAR_MARGIN;
            int clearWidth = charWidth + 2 * CLEAR_MARGIN;
            int clearX = currentX - CLEAR_MARGIN;

            // Specific handling for Vario sign (first slot)
            if (textSize == 5 && i == 0) {
                // For the first char (Vario sign), reduce clearing to the right
                // Keep left margin (clearance), but remove right margin
                currentClearMargin = 1;
                clearWidth = charWidth + currentClearMargin; 
                clearX = currentX - currentClearMargin; 
            }
            
            l.fillRect(clearX, yPos - CLEAR_MARGIN, 
                       clearWidth, TEXT_HEIGHT + 2 * CLEAR_MARGIN, 
                       ST77XX_BLACK);
            
            // 2. DRAW NEW CHARACTER
            if (newChar != ' ') {
                l.setTextSize(textSize);
                l.setCursor(currentX, yPos);
                l.setTextColor(color); 
                
                char temp[2] = {newChar, '\0'}; 
                l.print(temp);
            }
        }
        
        // 3. Advance X position
        currentX += charWidth;
    }
    
    // 4. Update the previous state string
    memset(lastStr, ' ', totalSlots); 
    lastStr[totalSlots] = '\0'; 
    strncpy(lastStr, newStr, std::min((int)strlen(newStr), totalSlots)); 
}

void setup() {
  // Debug Serial Init
  Serial.begin(115200);
  while (!Serial) { delay(10); }  
  Serial.println("Serial OK");
  Serial.printf("Firmware Version: %s\n", FIRMWARE_VERSION);
  
  // Communication UART Init
  SerialPort.begin(250000, SERIAL_8N1);
  
  // Button Configuration
  pinMode(BUTTON_MODE, INPUT_PULLUP);
  pinMode(BUTTON_PLUS, INPUT_PULLUP);
  pinMode(BUTTON_MINUS, INPUT_PULLUP);

  // EEPROM Initialization
  if (!EEPROM.begin(EEPROM_SIZE)) {
    Serial.println("EEPROM Init Error");
    while (1);
  }
  
  // --- Screen Initialization with LGFX ---
  lcd.init(); 
  lcd.setRotation(screenOrientationPortrait ? 0 : 3); 
  lcd.fillScreen(ST77XX_BLACK);

  // Initial Display
  drawStaticUI();
}

// Convert Pressure (hPa) to Altitude (m). Always uses seaLevelPressure=1013.0
float pressureToAltitude(float pressure) {
    return 44330.0 * (1.0 - pow(pressure / seaLevelPressure, 0.1903));
}

// Handles JSON reception and parsing. Called every loop.
void handleSerialReception() {
  if (SerialPort.available()) {
    String data = SerialPort.readStringUntil('\n');
    data.trim();
    if (data.isEmpty()) return;

    StaticJsonDocument<300> doc;
    DeserializationError error = deserializeJson(doc, data);

    if (error) {
      Serial.println("JSON Error, frame ignored!");
      return;
    }

    float newPressure = doc["pressure"] | 0.0;
    float newClimb = doc["climbRate"] | 0.0;
    int newVolSel = doc["volSel"] | 0;

    if (newPressure > 300 && newPressure < 1100) {
      pressure = newPressure;
      climbRate = newClimb; 
      volSel = newVolSel;
      
      if (!initialAltitudeSet) {
          takeOffAltitude = pressureToAltitude(pressure); 
          displayAltitudeDifference = 0.0; 
          maxPositiveDifference = 0.0;
          maxNegativeDifference = 0.0;
          initialAltitudeSet = true;
          drawAltitude(0.0);
          Serial.printf("Takeoff Altitude (0m ref) initialized at %.0f m\n", takeOffAltitude);
      }
    } else {
      Serial.println("⚠️ Invalid pressure received, ignored!");
    }
  }
}

// Button handler (Currently empty, reserved for future QNH or Menu logic)
void handleButtons(unsigned long currentMillis) {
    // No logic yet
}


void loop() {
  unsigned long currentMillis = millis();
  handleSerialReception();
  handleButtons(currentMillis);

  if (currentMillis - prevMillis >= interval) {
    unsigned long timeElapsed = currentMillis - prevMillis; 
    prevMillis = currentMillis;

    if (!initialAltitudeSet) {
        return; 
    }

    // Vario Smoothing
    displayClimbRate = displayClimbRate + (climbRate - displayClimbRate) * SMOOTHING_FACTOR_VARIO;

    // Calculate Real Altitude
    Altitude = pressureToAltitude(pressure); 
    
    // Calculate Altitude Difference (Agl or Relative)
    altitudeDifference = Altitude - takeOffAltitude;

    // Altitude Smoothing for display
    displayAltitudeDifference = displayAltitudeDifference + (altitudeDifference - displayAltitudeDifference) * SMOOTHING_FACTOR_ALT;

    // Update D+ and D- (Max gain/loss)
    if (altitudeDifference > maxPositiveDifference) {
      maxPositiveDifference = altitudeDifference;
    }
    if (altitudeDifference < maxNegativeDifference) {
      maxNegativeDifference = altitudeDifference;
    }
    
    lastIsFlying = isFlying; 
    updateFlightStatus(climbRate, currentMillis);

    if (isFlying) {
      totalFlightTimeMillis += timeElapsed;
    } 

    drawVerticalBarGraph(displayClimbRate); 
    updateUI();
  }
}

// Takeoff and Landing detection logic based on variance
void updateFlightStatus(float vSpeed, unsigned long currentMillis) {
    vSpeedsHistory[vSpeedsIndex] = vSpeed;
    vSpeedsIndex = (vSpeedsIndex + 1) % VSPEECH_HISTORY_SIZE; 

    float sum = 0.0;
    for (int i = 0; i < VSPEECH_HISTORY_SIZE; i++) {
        sum += vSpeedsHistory[i];
    }
    float mean = sum / VSPEECH_HISTORY_SIZE;

    float sumOfSquares = 0.0;
    for (int i = 0; i < VSPEECH_HISTORY_SIZE; i++) {
        sumOfSquares += pow(vSpeedsHistory[i] - mean, 2);
    }
    float variance = sumOfSquares / VSPEECH_HISTORY_SIZE; 

    if (!isFlying) {
        if (variance > TAKE_OFF_VARIANCE_THRESHOLD) {
            Serial.printf("🚀 TAKEOFF DETECTED! Var: %.3f > %.1f (m/s)^2\n", variance, TAKE_OFF_VARIANCE_THRESHOLD);
            isFlying = true;
        }
    } 
    else { 
        bool isStable = (variance < LANDING_VARIANCE_THRESHOLD);
        bool isStationary = (std::abs(mean) < LANDING_MEAN_THRESHOLD); 

        if (isStable && isStationary) {
            Serial.printf("🛬 LANDING DETECTED! Var: %.3f < %.1f and Mean: %.3f < %.1f\n", 
                          variance, LANDING_VARIANCE_THRESHOLD, std::abs(mean), LANDING_MEAN_THRESHOLD);
            isFlying = false; 
        }
    }
}


void drawStaticUI() {
  lcd.fillScreen(ST77XX_BLACK);
  lcd.setTextSize(1);
  lcd.setTextColor(ST77XX_WHITE);
  
  // Main Frame 
  lcd.drawRect(10, 10, 300, 152, ST77XX_WHITE); 

  // TITLE
  lcd.setTextSize(1);
  lcd.setTextColor(ST77XX_WHITE);
  lcd.setCursor(15, 15); 
  lcd.print("PARAGLIDING VARIOMETER v");
  lcd.print(FIRMWARE_VERSION);

  // Separator Lines
  lcd.drawLine(10, 27, 309, 27, ST77XX_WHITE); 
  
  // Vertical Bargraph: Center Line
  int centerLineY = V_BARGRAPH_Y + V_BARGRAPH_HEIGHT - V_SEGMENT_HEIGHT * (V_MIDDLE_SEGMENT + 1) + V_SEGMENT_HEIGHT/2;
  lcd.drawLine(V_BARGRAPH_X, centerLineY, V_BARGRAPH_X + V_BARGRAPH_WIDTH, centerLineY, ST77XX_GRAY);
  
  // DRAW STATIC UNITS (Altitude 'm' and Vario 'm/s')
  // These are drawn only once.

  // 1. Unit 'm' for Altitude (Size 2)
  lcd.setTextSize(2);
  lcd.setCursor(UNIT_X_START, 65); 
  lcd.setTextColor(ST77XX_VL_GRAY, ST77XX_BLACK); 
  lcd.print("m");
  
  // 2. Unit 'm/s' for Vario (Size 2)
  lcd.setTextSize(2);
  lcd.setCursor(UNIT_X_START, 117); 
  lcd.setTextColor(ST77XX_WHITE, ST77XX_BLACK); 
  lcd.print("m/s");
}

// Draws differential altitude with digit optimization
void drawAltitude(float value) {
  
  const int TOTAL_ALT_DIGITS = 5; 
  char newAltString[TOTAL_ALT_DIGITS + 1];
  char value_str[TOTAL_ALT_DIGITS + 1]; 
  
  int alt_value = round(value); 

  // Format value (max 4 digits, with sign if negative, no sign if positive)
  if (alt_value < 0) {
      // Negative: Sign + max 4 digits (ex: -1234)
      snprintf(value_str, sizeof(value_str), "%+d", alt_value); 
  } else {
      // Positive or zero: max 4 digits, no sign (ex: 1234 or 0)
      snprintf(value_str, sizeof(value_str), "%d", alt_value);
  }
  
  // 1. Create final 5-char string RIGHT ALIGNED with padding spaces
  int len = strlen(value_str);
  int padding = TOTAL_ALT_DIGITS - len;

  // Fill with spaces first
  memset(newAltString, ' ', TOTAL_ALT_DIGITS); 
  newAltString[TOTAL_ALT_DIGITS] = '\0'; 

  // Copy numeric value to the end of string
  if (padding >= 0) {
    strncpy(newAltString + padding, value_str, len);
  } else {
    // Overflow protection (ex: >9999 or <-999)
    strncpy(newAltString, value_str + (len - TOTAL_ALT_DIGITS), TOTAL_ALT_DIGITS);
  }
  
  // 2. Call optimized draw
  optimizedDigitDraw(
      lcd, 
      newAltString, 
      lastAltString, // Previous state
      TOTAL_ALT_DIGITS, 
      CHAR_WIDTH_6_EST, // Estimated width (36px)
      6, // Text Size
      ST77XX_VL_GRAY, // Color
      ALIGN_X_END_DIGIT, // Ref X Position
      35, // Y Position
      false // No forced redraw
  );
  
  lastDisplayedAltitude = value; 
}


// Displays D- (Bottom Right, secondary zone)
void PrintD_Minus_V2(){
  char buffer[32];
  
  const int TEXT_SIZE = 2;
  const int X_POS = 205; 
  const int Y_POS = 145; 
  
  float d_minus_display = std::abs(maxNegativeDifference);
  
  if (std::abs(lastDMinus - d_minus_display) >= 1.0 || lastDMinus == -1.0) {
     
     lcd.setTextSize(TEXT_SIZE);
     
     uint16_t D_label_width = lcd.fontWidth() * 3; 
     int value_start_x = X_POS + D_label_width;

     const int CLEAR_DMINUS_VALUE_WIDTH = FRAME_RIGHT_CLEAR_LIMIT - value_start_x + 1; 
     
     if (CLEAR_DMINUS_VALUE_WIDTH > 0) {
        lcd.fillRect(value_start_x, Y_POS, CLEAR_DMINUS_VALUE_WIDTH, TEXT_SIZE * 8, ST77XX_BLACK);
     }
     
     lcd.setCursor(X_POS, Y_POS);
     lcd.setTextColor(ST77XX_RED, ST77XX_BLACK); 
     lcd.print("D-:");
     
     lcd.setCursor(value_start_x, Y_POS);
     lcd.setTextColor(ST77XX_WHITE); 
     
     snprintf(buffer, sizeof(buffer), " %.0f", d_minus_display); 
     lcd.print(buffer);
     
     int m_x_pos = lcd.getCursorX() + 1; 
     lcd.setCursor(m_x_pos, Y_POS);
     lcd.print("m");
     
     lastDMinus = d_minus_display;
  }
}


void updateUI() {
  char buffer[32];
  
  // --- Top Right : Flight Status (GROUND / FLIGHT / LANDED) ---
  const int STATUS_TEXT_SIZE = 2; 
  const int STATUS_X = INDICATOR_X + INDICATOR_WIDTH + 4; 
  const int STATUS_Y = 12; 
  const int INDICATOR_CLEAR_X = INDICATOR_X; 
  const int CLEAR_STATUS_WIDTH = FRAME_RIGHT_X - INDICATOR_X + 2; 
  const int CLEAR_STATUS_HEIGHT = STATUS_TEXT_SIZE * 8 + 6; 
  
  const char* statusText;
  
  if (isFlying) {
      statusText = "FLIGHT";
  } else {
      if (totalFlightTimeMillis > 0) {
          statusText = "LANDED";
      } else {
          statusText = "GROUND";
      }
  }
  
  uint16_t textColor = isFlying ? ST77XX_LIME : ST77XX_MAGENTA;
  uint16_t indicatorColor = ST77XX_WHITE; 
  
  static const char* lastStatusText = "";
  if (isFlying != lastIsFlying || strcmp(statusText, lastStatusText) != 0) {
      lcd.setTextSize(STATUS_TEXT_SIZE); 
      
      lcd.fillRect(INDICATOR_CLEAR_X, 10, CLEAR_STATUS_WIDTH, CLEAR_STATUS_HEIGHT, ST77XX_BLACK); 
      
      lcd.fillRect(INDICATOR_X, INDICATOR_Y, INDICATOR_WIDTH, INDICATOR_HEIGHT, indicatorColor);
      
      lcd.setCursor(STATUS_X, STATUS_Y);
      lcd.setTextColor(textColor); 
      lcd.print(statusText);
      
      lastStatusText = statusText;

      lcd.drawLine(INDICATOR_CLEAR_X, 10, FRAME_RIGHT_X, 10, ST77XX_WHITE);
      lcd.drawLine(FRAME_RIGHT_X, 10, FRAME_RIGHT_X, 27, ST77XX_WHITE); 
      lcd.drawLine(FRAME_RIGHT_X, 28, FRAME_RIGHT_X, 161, ST77XX_WHITE);
      lcd.drawLine(INDICATOR_CLEAR_X, 27, FRAME_RIGHT_X, 27, ST77XX_WHITE);
  }
  
  
  // --- Flight Chrono (MM:SS) - Bottom Center --- 
  unsigned long seconds = totalFlightTimeMillis / 1000;
  unsigned long minutes = seconds / 60;
  seconds %= 60;
  
  const int CHRONO_TEXT_SIZE = 2; // Size 2
  const int CHAR_WIDTH_2_EST = 12;
  const int CHAR_HEIGHT_2_EST = 16;
  const int CHRONO_X = 125; 
  const int CHRONO_Y = 145; 

  static unsigned long lastDisplayedSeconds = 0; 
  
  if (seconds != lastDisplayedSeconds || minutes != lastMinutes) {
      
      // Clear zone must match 5 chars (MM:SS)
      const int CHRONO_WIDTH = 5 * CHAR_WIDTH_2_EST + 4; 
      const int CHRONO_HEIGHT = CHRONO_TEXT_SIZE * 8; 

      lcd.fillRect(CHRONO_X, CHRONO_Y, CHRONO_WIDTH, CHRONO_HEIGHT, ST77XX_BLACK); 
      
      lcd.setTextSize(CHRONO_TEXT_SIZE);
      lcd.setCursor(CHRONO_X, CHRONO_Y);
      lcd.setTextColor(ST77XX_CYAN); 
      
      snprintf(buffer, sizeof(buffer), "%02lu:%02lu", minutes, seconds); 
      lcd.print(buffer);
  } else if (totalFlightTimeMillis == 0 && lastDisplayedSeconds > 0) {
      // Clear if timer resets
      const int CHRONO_WIDTH = 5 * CHAR_WIDTH_2_EST + 4; 
      const int CHRONO_HEIGHT = CHRONO_TEXT_SIZE * 8; 
      lcd.fillRect(CHRONO_X, CHRONO_Y, CHRONO_WIDTH, CHRONO_HEIGHT, ST77XX_BLACK); 
  }
  lastDisplayedSeconds = seconds;
  lastMinutes = minutes;


  
  // --- Display Smoothed Differential Altitude ---
  if (round(lastDisplayedAltitude) != round(displayAltitudeDifference)) {
    drawAltitude(displayAltitudeDifference);
  }
  
  // --- Display Optimized Climb Rate ---
  
  // Use smoothed value
  float valueToDisplay = displayClimbRate; 
  
  // Display 0.0 when close to zero
  if (std::abs(valueToDisplay) < 0.05f) {
    valueToDisplay = 0.0f;
  }
  
  uint16_t newVarioColor = getColorFromClimbRate(valueToDisplay);
  
  char tempVarioStr[5]; // Max: ±X.X (4 chars)
  
  // Basic formatting: "%+1.1f" results in "+1.2" or "-1.2" or "+0.0"
  snprintf(tempVarioStr, sizeof(tempVarioStr), "%+1.1f", valueToDisplay); 
  
  char newVarioString[5]; // Final string for display
  
  // RULE: Show '-' sign only. Replace '+' with ' '.
  if (tempVarioStr[0] == '+') {
      newVarioString[0] = ' '; // Replace '+' with space
  } else {
      newVarioString[0] = tempVarioStr[0]; // Keep '-'
  }
  
  // Copy rest of value (X.X)
  strncpy(newVarioString + 1, tempVarioStr + 1, 3);
  newVarioString[4] = '\0';
  
  // FLICKER CORRECTION: Force redraw of ALL vario digits if color changes
  bool forceRedraw = (newVarioColor != lastVarioColor);
  
  // Display zone is 4 positions (Sign/Space, Unit, Dot, Decimal).
  const int TOTAL_VARIO_DIGITS = 4;
  
  // Update if digit changes OR color changes
  if (lastclimbRate != climbRate || forceRedraw) {
      optimizedDigitDraw(
          lcd, 
          newVarioString, 
          lastVarioString, // Previous state
          TOTAL_VARIO_DIGITS, 
          CHAR_WIDTH_5_EST, // Estimated width (30px)
          5, // Text Size
          newVarioColor, // New Color
          ALIGN_X_END_DIGIT, // Ref X Pos
          95, // Y Pos
          forceRedraw // Force all redraw if color changed
      );
  }
  
  lastclimbRate = climbRate; 
  lastVarioColor = newVarioColor; // Store new color for next iteration
  
  // --- D+ (Bottom Left, aligned with Chrono) ---
  const int D_PLUS_TEXT_SIZE = 2; 
  
  if (std::abs(lastDPlus - maxPositiveDifference) >= 1.0 || lastDPlus == -1.0){
    
    lcd.setTextSize(D_PLUS_TEXT_SIZE);
    const int X_POS = 15;
    const int Y_POS = 145; 
    
    uint16_t D_label_width = lcd.fontWidth() * 3; 
    int value_start_x = X_POS + D_label_width;

    const int CLEAR_DPLUS_VALUE_END_X = 120; 
    const int CLEAR_DPLUS_VALUE_WIDTH = CLEAR_DPLUS_VALUE_END_X - value_start_x; 
    
    if (CLEAR_DPLUS_VALUE_WIDTH > 0) {
      lcd.fillRect(value_start_x, Y_POS, CLEAR_DPLUS_VALUE_WIDTH, D_PLUS_TEXT_SIZE * 8, ST77XX_BLACK);
    }
    
    lcd.setCursor(X_POS, Y_POS); 
    lcd.setTextColor(ST77XX_GREEN, ST77XX_BLACK); 
    lcd.print("D+:");
    
    lcd.setCursor(value_start_x, Y_POS);
    lcd.setTextColor(ST77XX_WHITE); 
    
    snprintf(buffer, sizeof(buffer), " %.0f", maxPositiveDifference); 
    lcd.print(buffer);
    
    int m_x_pos = lcd.getCursorX() + 1; 
    lcd.setCursor(m_x_pos, Y_POS);
    lcd.print("m");
    
    lastDPlus = maxPositiveDifference;
  }
  
  // --- D- (Bottom Right, aligned with Chrono) ---
  PrintD_Minus_V2(); 
}

// Color Gradient Vertical Bargraph
void drawVerticalBarGraph(float verticalSpeed) {
    int midSegment = V_MIDDLE_SEGMENT; 
    int activeSegment = constrain((int)(verticalSpeed / sensitivity) + midSegment, 0, V_SEGMENT_COUNT - 1);
    
    int startUpdate = std::min(activeSegment, lastActiveVSegment);
    int endUpdate = std::max(activeSegment, lastActiveVSegment);

    if ((activeSegment < midSegment && lastActiveVSegment > midSegment) || 
        (activeSegment > midSegment && lastActiveVSegment < midSegment) ||
        (activeSegment == midSegment) || (lastActiveVSegment == midSegment)) 
    {
        startUpdate = std::min(startUpdate, midSegment);
        endUpdate = std::max(endUpdate, midSegment);
    }

    for (int i = startUpdate; i <= endUpdate; i++) {
        
        int segmentY = V_BARGRAPH_Y + V_BARGRAPH_HEIGHT - V_SEGMENT_HEIGHT * (i + 1);
        
        float segmentVario = (i - midSegment) * sensitivity;

        uint16_t color;

        if (i == midSegment) { 
            if (i == activeSegment) {
                color = ST77XX_YELLOW; 
            } else if (activeSegment > midSegment) {
                color = getColorFromClimbRate(0.01); 
            } else { 
                color = getColorFromClimbRate(-0.01); 
            }
            
        } else if (i > midSegment) { 
            if (i <= activeSegment) {
                color = getColorFromClimbRate(segmentVario);
            } else {
                color = ST77XX_BLACK; 
            }
            
        } else { 
            if (i >= activeSegment) {
                color = getColorFromClimbRate(segmentVario);
            } else {
                color = ST77XX_BLACK; 
            }
        }
        
        lcd.fillRect(V_BARGRAPH_X, segmentY, V_BARGRAPH_WIDTH, V_SEGMENT_HEIGHT, color);
    }
    
    lastActiveVSegment = activeSegment;
}


uint16_t getColorFromClimbRate(float climbRate) {
  
  if (climbRate < climbRateMin) climbRate = climbRateMin;
  if (climbRate > climbRateMax) climbRate = climbRateMax;

  float ratio = (climbRate - climbRateMin) / (climbRateMax - climbRateMin);
  uint8_t r, g, b;

  if (ratio <= 0.5) {
    r = 255;                       
    g = (uint8_t)(255 * (2 * ratio));  
    b = 0;                        
  }
  else {
    r = (uint8_t)(255 * (2 * (1 - ratio)));  
    g = 255;                       
    b = 0;                        
  }

  return lcd.color565(r, g, b);
}
