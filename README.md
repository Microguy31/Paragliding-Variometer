# 🪂 Paragliding Variometer System (Dual ESP32)

This repository contains the full source code for a dual-unit paragliding variometer system built on the ESP32 platform.

The system consists of two main components communicating via UART:

1.  **Vario Core (Transmitter):** Reads the MS5611 barometric sensor, filters the vertical speed, manages the acoustic buzzer, and sends data via **UART (JSON)** and **Bluetooth LE (LK8EX1)**.
2.  **Display Unit (Receiver):** Receives data via **UART (JSON)** and renders a flicker-free, highly optimized user interface on a Waveshare 1.47" ST7789 screen using the LovyanGFX library.

## 🌟 System Features

### Vario Core (ESP32-C3 SuperMini)
<p align="center">
  <img src="Pictures/esp32-c3_supermini.webp" width="200">
</p>

* **High-Rate Sensing:** MS5611 barometric sensor reading at 50 Hz.
* **Acoustic Vario:** Pulsed piezo buzzer control based on filtered climb rate.
* **BLE Output:** Transmits flight data in **LK8EX1 protocol** (compatible with XCTrack,TheFlightVario, etc.).
* **UART Output:** Real-time data transmission (pressure, climb rate) to the Display Unit via JSON.
* **Watch Broadcast (5.1):** Climb rate and altitude broadcast 25 times per second in the BLE advertising, for a watch that only listens (see [below](#-ble-broadcast-51)).

### Display Unit (ESP32-C6 Waveshare with 1.47" screen)
<p align="center">
  <img src="Pictures/esp32-c6_1.47.webp" width="200">
</p>

* **Flicker-Free UI:** Uses LovyanGFX with custom `optimizedDigitDraw` for selective, high-speed digit updates.
* **Vario and Altitude:** Large, easy-to-read display of Climb Rate (m/s) and Altitude Difference (m).
* **Graphical Vario:** Real-time vertical bar graph with color gradient (red/yellow/green). 
* **Flight Tracking:** Automatic detection of Takeoff/Landing and tracking of total flight time (MM:SS).
* **Statistics:** Records Max Positive Altitude (D+) and Max Negative Altitude (D-).

## 📁 Repository Structure

| File / Folder | Description | Microcontroller |
| :--- | :--- | :--- |
| `Vario_blue_5.0.ino` | **Vario Core Code:** Sensor reading, acoustic vario logic, and BLE/UART transmission. | ESP32-C3 Super mini |
| `Vario_blue_5.1.ino` | Same, with a Kalman filter for the climb rate and the broadcast for a watch. | ESP32-C3 Super mini |
| `vario_screen_UART_waveshare_LGFX.ino` | **Display Unit Code:** UART reception, JSON parsing, UI rendering (LGFX), and flight logic. | ESP32-C6 |
| `LGFX_Config.hpp` | Custom hardware configuration for the LovyanGFX library, defining SPI and display pins on the ESP32-C6. | ESP32-C6 |

## ⚙️ Setup and Installation

### 1. Prerequisites

* Arduino IDE
* ESP32-C3 and ESP32-C6 board cores installed.

### 2. Library Installation

Install the required libraries via the Arduino Library Manager:

* **LovyanGFX (LGFX)**
* **ArduinoJson**
* **MS5611** (for Vario Core)
* **EEPROM**

### 3. Wiring and Connections

#### Display Unit Wiring (ESP32-C6 + ST7789 1.47")

The pinout below is defined in `LGFX_Config.hpp`.

| Function | Pin (ESP32-C6) |
| :--- | :--- |
| **SCK** | `7` |
| **MOSI** | `6` |
| **DC** (Data/Command) | `15` |
| **CS** (Chip Select) | `14` |
| **RST** (Reset) | `21` |
| **Backlight (BL)** | `22` |
| **Button Mode** | `18` |
| **Button Plus** | `19` |
| **Button Minus** | `20` |

#### UART Interconnection

Connect the two microcontrollers directly via their serial pins. The baud rate is set to **250000**.

| Vario Core (Transmitter) | $\leftrightarrow$ | Display Unit (Receiver) |
| :--- | :--- | :--- |
| **TX Pin 21** | $\longrightarrow$ | **RX Pin 20** |
| **RX Pin 20** | $\longleftarrow$ | **TX Pin 21** |
| **GND** | $---$ | **GND** |

### 4. Flashing the Code

1.  **Vario Core:** Open and upload `Vario_blue_5.0.ino` to your **ESP32-C3 super mini** .
2.  **Display Unit:** Open and upload `vario_screen_UART_waveshare_LGFX.ino`+`LGFX_Config.hpp` to your **ESP32-C6**.

## 🔌 Data Protocol (UART JSON)

The Vario Core sends data every 20ms (50Hz) in the following structure:

```json
{"pressure":1013.25,"climbRate":1.2,"volSel":3}
```

## 📡 BLE Broadcast (5.1)

The climb rate travels in the BLE advertising itself, so a watch follows the vario without connecting to it: nothing to pair, nothing to reconnect in flight, and XCTrack can stay connected at the same time. It is the service data (AD type `0x16`) of the 16-bit UUID `0xFFE0`, little endian:

| Offset | Type | Value |
| :--- | :--- | :--- |
| 0 | u8 | `0x56` (`V`) |
| 1 | u8 | Version (`1`) in the high nibble, flags in the low one (bit 0: simulated climb rate) |
| 2 | u8 | Sequence number, one more at each value |
| 3 | i16 | Climb rate (cm/s) |
| 5 | i32 | Altitude in the standard atmosphere (cm) |
| 9 | u8 | Battery (%), `255` if unknown |

To try it on the ground, send `VARIO` on the USB serial port: the climb rate then goes up and down between -4 and +4 m/s. `CALIB` returns to the sensor.

## 💡 Key Implementation Details

### 1. Vario Core (Transmitter - `Vario_blue_5.0.ino`)

| Technical Detail | Description |
| :--- | :--- |
| **Sampling Frequency** | Pressure is read and processed at a high frequency of **50 Hz** (20ms interval) by the MS5611 sensor, ensuring maximum responsiveness. |
| **Dynamic Filtering** | The climb rate is subjected to an exponential smoothing filter to stabilize the measurement without introducing too much latency, which is essential for acoustic output and transmission. |
| **Multiple Output** | The system maintains two parallel data outputs: **Bluetooth LE (LK8EX1 protocol)** for flight applications (XCTrack, XCSoar) and **UART (JSON)** for the display module. |
| **Acoustic Management** | Sound generation (PWM) is managed by the ESP32's `driver/ledc.h`, allowing for precise control of the buzzer's frequency and duty cycle. |

### 2. Display Module (Receiver - `vario_screen_UART_waveshare_LGFX.ino`)

| Technical Detail | Description |
| :--- | :--- |
| **Flicker-Free Rendering** | The key function `optimizedDigitDraw()` is used for the large digits (Altitude and Vario). It implements a **selective screen update** by only redrawing the *characters* that have changed, thus reducing flicker and maximizing the refresh rate. |
| **Color Change Correction** | A mechanism forces a redraw of *all* Vario digits if its color changes (e.g., from neutral to ascending), ensuring the black background is correctly rewritten and preventing visual artifacts. |
| **Display Smoothing** | Additional smoothing (with different factors, `SMOOTHING_FACTOR_VARIO=0.2` and `SMOOTHING_FACTOR_ALT=0.05`) is applied to the final display values (`displayClimbRate`, `displayAltitudeDifference`) for better visual readability, distinct from the filtering done in the Core unit. |
| **Flight Detection** | Flight status (Takeoff/Landing) is determined by analyzing the **variance** (for stability) and the **mean** (for stillness) of the climb rate over a historical window (`VSPEECH_HISTORY_SIZE=250`), allowing for precise automatic transitions. |
```mermaid
graph LR
    %% Le graph va de Gauche (L) à Droite (R) pour suivre le flux des données

    subgraph VARIO ["MODULE_VARIO<br/>(ESP32-C3 Super mini)"]
        direction TB
        HW291["HW-291 / MS5611<br/>Baro sensor"] -- "I2C (SDA/SCL)" --> ESP1["ESP Vario (Code 1)"]
        ESP1 -- "GPIO 4 (PWM)" --> R1K["Res 1k + 2N2222<br/>+ Buzzer"]
    end

    subgraph ECRAN_BOX["MODULE_AFFICHAGE (ESP32-C6 Waveshare)"]
        direction TB
        %% Le nouveau noeud demandé
        RX_PORT["RX20 (JSON)"]
        
        RX_PORT --> ESP2["ESP Ecran (Code 2)"]
        ESP2["ESP Screen (code 2)"] -- "Ecran LGFX" --> AFFICHAGE["Affichage Vario<br/>et Alt"]
    end

    subgraph ANDROID ["ANDROID"]
        %% Correction des guillemets imbriqués ici avec des simples quotes ' '
        SOFT["Android :<br/>'XCTrack / TheFlightVario'"]
    end

    %% Connexions entre les modules
    ESP1 -- "TX 21<br/>(JSON Data)" --> RX_PORT
    ESP1 -. "BLE (LK8EX1)" .-> SOFT

    %% Styles
    style ESP1 fill:#f0f,stroke:#333,color:#fff
    style ESP2 fill:#cfc,stroke:#333
    style RX_PORT fill:#ff9,stroke:#333,stroke-dasharray: 5 5
```
