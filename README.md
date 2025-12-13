🪂 Paragliding Variometer System (Dual ESP32)

This repository contains the full source code for a dual-unit paragliding variometer system built on the ESP32 platform.

The system consists of two main components communicating via UART:

    Vario Core (Transmitter): Reads the MS5611 barometric sensor, filters the vertical speed, manages the acoustic buzzer, and sends data via UART (JSON) and Bluetooth LE (LK8EX1).

    Display Unit (Receiver): Receives data via UART (JSON) and renders a flicker-free, highly optimized user interface on a Waveshare 1.47" ST7789 screen using the LovyanGFX library.

📁 Repository Structure
File / Folder	Description	Microcontroller
Vario_blue_5.0.ino	Vario Core Code: Sensor reading, filtering, buzzer control, BLE (XCTrack/LK8EX1), and UART data transmission (JSON).	ESP32 (e.g., ESP32-WROOM)
vario_ecran_UART_waveshare_LGFX.ino	Display Unit Code: UART reception, JSON parsing, UI logic (D+/D-, Flight Time), and screen drawing (LGFX).	ESP32-C6
LGFX_Config.hpp	Custom configuration file for the Waveshare 1.47" ST7789 display using the LovyanGFX library.	ESP32-C6
README.md	This documentation file.	N/A
⚙️ Hardware & Connections
1. Components
Component	Vario Core Unit	Display Unit
Microcontroller	ESP32 (e.g., WROOM)	ESP32-C6
Baro Sensor	MS5611 (I2C)	N/A
Buzzer	Piezo Buzzer (PWM Pin 4)	N/A
Display	N/A	Waveshare 1.47" ST7789
Communication	BLE / UART TX/RX 21/20	UART RX/TX 20/21
2. UART Interconnection

The two units communicate via their respective hardware serial ports (SerialPort(0) or equivalent, at 250000 baud).
Vario Core (Transmitter)	↔	Display Unit (Receiver)
TX Pin 21	⟶	RX Pin 20
RX Pin 20	⟵	TX Pin 21
GND	−−−	GND
🚀 Sub-Project 1: Vario Core (Vario_blue_5.0.ino)

This unit is the "brain" responsible for data acquisition and transmission.
1. Key Functionality

    Baro Reading: Reads the MS5611 sensor at 50 Hz (20ms interval).

    Vario Calculation: Calculates raw climbRate.

    Filtering: Applies dynamic exponential smoothing to climbRate for stability (ALPHA_SMOOTH/ALPHA_QUICK_DECAY).

    Acoustic Output: Manages a pulsed piezo buzzer based on the filtered climb rate (active only when BLE is disconnected and in mode 0).

    BLE Transmission: Sends data in LK8EX1 format (standard protocol for XCTrack, XCMajor, etc.) at 10 Hz (100ms interval).

    UART Transmission: Sends baro, vario, and volume settings to the Display Unit in a JSON format at 50 Hz (20ms interval).

2. Required Libraries

    Wire.h (I2C)

    MS5611.h

    BLEDevice.h, BLEServer.h, etc. (for ESP32 BLE support)

    driver/ledc.h (for ESP32 PWM buzzer control)

3. Data Protocol (JSON Output)

The Vario Core sends the following JSON string over UART:
JSON

{"pressure":1013.25,"climbRate":1.2,"volSel":3}

🖥️ Sub-Project 2: Display Unit (vario_ecran_UART_waveshare_LGFX.ino)

This unit is dedicated entirely to rendering the flight data on the screen.
1. Key Functionality

    UART Reception: Reads the JSON data stream from the Vario Core.

    Data Processing: Parses the JSON using ArduinoJson.

    Altitude Tracking: Calculates and displays altitude difference relative to takeoff (takeOffAltitude).

    Optimized UI: Uses LovyanGFX and a custom optimizedDigitDraw function to ensure zero-flicker display updates for large digits.

    Vario Bar Graph: Draws a real-time vertical bar graph with a color gradient (Red → Yellow → Green).

    Flight Status: Tracks Takeoff/Landing status using variance analysis of the incoming climbRate.

    Statistics: Displays Max Positive (D+) and Max Negative (D-) altitude gain/loss.

2. Required Libraries

    LovyanGFX (LGFX)

    ArduinoJson

    EEPROM.h (for configuration)

3. LGFX Configuration (LGFX_Config.hpp)

This file contains the mandatory custom configuration for LGFX to correctly initialize the screen on the ESP32-C6.
Parameter	Value
Screen Size	172x320 px
SPI Freq.	40 MHz
Display Chip	ST7789
Pin SCK	7
Pin MOSI	6
Pin CS	14
🛠️ Installation Guide
Step 1: Install Libraries

Open the Arduino IDE / PlatformIO and install the necessary libraries: LovyanGFX, ArduinoJson, MS5611, and EEPROM.
Step 2: Configure the Display Unit

    Open LGFX_Config.hpp and ensure the pin assignments for the display (SPI, DC, CS, RST, BL) match your ESP32-C6 board wiring.

    Compile and upload vario_ecran_UART_waveshare_LGFX.ino to the ESP32-C6.

Step 3: Configure the Vario Core

    Open Vario_blue_5.0.ino.

    Verify the I2C address for the MS5611 sensor (0x77 by default).

    Compile and upload Vario_blue_5.0.ino to the Vario Core ESP32.

Step 4: Connect the Units

Connect the UART pins (TX ↔ RX and RX ↔ TX) and shared ground (GND) between the two microcontrollers.

The system should now start, and the Display Unit will show the flight data received from the Vario Core.
