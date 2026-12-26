#include <Wire.h>
#include <MS5611.h>
#include "driver/ledc.h" // Library for PWM control via LEDC (ESP32 hardware peripheral)
#include <HardwareSerial.h>

// --- BLE ADDITIONS ---
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <string>
#include <cmath>

// --- BLE Constants for XCTrack (LK8EX1) ---
#define SERVICE_UUID "0000ffe0-0000-1000-8000-00805f9b34fb"
#define CHARACTERISTIC_UUID "0000ffe1-0000-1000-8000-00805f9b34fb"
#define BLE_NAME "XCTracerSim"
const char* FIRMWARE_VERSION = "VarioSim 5.1 (Baro+BLE+Watch)";

// --- BLE Variables ---
BLEServer* pServer = NULL;
BLECharacteristic* pCharacteristic = NULL;
bool deviceConnected = false;
int connectedPhones = 0;

// Variables for Simulated Vario Test Mode
float currentVarioSimu = 0.0;
float targetVario = 2.0;
bool isWaiting = false;
unsigned long waitStartMillis = 0;
int cycleStep = 0;
const float SIMU_STEP = 0.05;
const float ALT_CALIB_SIMU = 1000.0;
unsigned long prevBLEMillis = 0;
const unsigned long intervalBLE = 100; // BLE sending rate: 10 Hz

// --- Broadcast for the watch (Pebble Time 2) ---
// The climb rate travels in the advertising itself: the watch only listens, it never connects.
// Nothing to pair, nothing to reconnect in flight, and a phone (XCTrack) can stay connected.
unsigned long prevWatchMillis = 0;
const unsigned long intervalWatch = 40; // New value for the watch: 25 Hz
const unsigned long SENSOR_TIMEOUT = 700000; // us without a measurement before the sensor is lost

// --- EXISTING CODE DECLARATIONS ---

// Function prototypes
void playStartupMelody();

// Pin Definitions
#define BUZZER_PIN 4
#define BUTTON_PLUS 6  // Button to increase volume
#define BUTTON_MINUS 7 // Button to decrease volume

// Initialize MS5611 Sensor
MS5611 MS5611(0x77);

// Initialize Serial Port
HardwareSerial SerialPort(0); // UART0 default

// Altitude and Time Storage
float altitude = 0.0; // Altitude from the filter
float maxAltitude = 0.0;
float climbRate = 0.0; // Climb rate from the filter
float filteredClimbRate = 0.0; // Same, 0 in the dead zone

// CLIMB RATE FILTER
// Kalman filter: estimates the altitude and the climb rate together from the raw altitude
const float ACCEL_NOISE = 0.7;    // m/s2. Higher = quicker but more nervous, lower = smoother but later
const float ALTITUDE_NOISE = 0.1; // m. Noise of the MS5611 at OSR_ULTRA_HIGH (0.012 mbar)
float covAltAlt = 0.01;           // Covariances of the estimate
float covAltClimb = 0.0;
float covClimbClimb = 1.0;
unsigned long prevMeasureMicros = 0;

// Zero Clamping Threshold (Digital Dead Zone), on the value given out only
const float ZERO_CLAMP_THRESHOLD = 0.05; // 0.05 m/s

float seaLevelPressure = 1013.0; // Default setting (hPa)
unsigned long prevMillis = 0;
const unsigned long interval = 20; // Measurement interval (ms)
unsigned long prevRSMillis= 0;
const unsigned long intervalSend = 20; // Serial Send interval (20ms, 50Hz)
float pressure = 0;

// Variometer Thresholds (m/s)
const float climbThreshold = 0.2; // Threshold for climb (start beeping)
const float sinkThreshold = -0.5; // Threshold for sink

// Pulsed Buzzer Control Variables
unsigned long dernierTemps = 0;
const int bipDuration = 50;
const int sinkBipDuration = 150;
const int sinkBipInterval = 2000;
unsigned long bipInterval = 0;
bool buzzerState = false;

// VOLUME SETTINGS
int volume = 16;
int volumeArray[8]={2,4,8,16,32,64,128,255};
int volSel = 3;

// 🎵 MARIO MELODY DEFINITIONS
#define NOTE_C6 1047
#define NOTE_E6 1319
#define NOTE_G6 1568
#define NOTE_G5 784
#define NOTE_SHORT 200
#define NOTE_MED 400
const int MELODY_VOLUME = 16;
const unsigned long STARTUP_DURATION = 4000;
const unsigned long JSON_SEND_INTERVAL = 20;

// Mode Management: 0=REAL BARO, 1=SIMULATED VARIO TEST
int mode = 0;


// ***************************************************************
// BLE FUNCTIONS
// ***************************************************************

class MyServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
        connectedPhones++;
        deviceConnected = true;
        // Mute buzzer immediately when an app connects
        analogWrite(BUZZER_PIN, 0);
        Serial.println("BLE Client connected. Buzzer muted.");
        // A connection ends the advertising: start it again, the watch listens to it
        BLEDevice::startAdvertising();
    }

    void onDisconnect(BLEServer* pServer) {
        // The vario still advertises when a phone is connected, so there can be two
        if (connectedPhones > 0) connectedPhones--;
        deviceConnected = (connectedPhones > 0);
        Serial.println("BLE Client disconnected. Restarting advertising.");
        BLEDevice::startAdvertising();
    }
};

// Calculate checksum for LK8EX1 protocol
uint8_t calculateChecksum(const char* data) {
    uint8_t checksum = 0;
    if (data[0] != '$') return 0;
    for (int i = 1; i < (int)strlen(data); i++) {
        if (data[i] == '*') break;
        checksum ^= data[i];
    }
    return checksum;
}

// Put the current climb rate and altitude in the advertising, for the watch.
// Service data of the UUID 0xFFE0, little endian:
//   u8 'V' | u8 version (1) << 4 + flags (1 = simulation) | u8 sequence | i16 climb rate (cm/s)
//   i32 altitude (cm) | u8 battery (%, 255 = unknown)
void updateWatchBroadcast(float climb, float altitudeM) {
    static uint8_t sequence = 0;
    int16_t climbCmS = (int16_t)lroundf(constrain(climb, -99.0f, 99.0f) * 100.0f);
    int32_t altitudeCm = lroundf(altitudeM * 100.0f);
    uint8_t adv[] = {
        2, 0x01, 0x06,         // Flags: general discoverable, BLE only
        3, 0x03, 0xE0, 0xFF,   // Service UUID 0xFFE0, the one flight apps look for
        13, 0x16, 0xE0, 0xFF,  // Service data of 0xFFE0
        'V', (uint8_t)((1 << 4) | (mode == 1 ? 1 : 0)), sequence++,
        (uint8_t)climbCmS, (uint8_t)(climbCmS >> 8),
        (uint8_t)altitudeCm, (uint8_t)(altitudeCm >> 8),
        (uint8_t)(altitudeCm >> 16), (uint8_t)(altitudeCm >> 24),
        255
    };

    BLEAdvertisementData data;
    data.addData((char*)adv, sizeof(adv));
    BLEDevice::getAdvertising()->setAdvertisementData(data);
}

// Read VARIO/CALIB commands via Serial
void readSerialCommands() {
    if (Serial.available()) {
        String command = "";
        while (Serial.available()) {
            char incomingChar = Serial.read();
            if (incomingChar != '\n' && incomingChar != '\r') command += incomingChar;
        }
        command.toUpperCase();
        delay(5);

        if (command.equals("VARIO")) {
            mode = 1; // Switch to simulation mode
            currentVarioSimu = 0.0;
            targetVario = 2.0;
            cycleStep = 0;
            isWaiting = false;
            // Force reference altitude for simulation
            altitude = ALT_CALIB_SIMU;
            Serial.println("--- MODE: VARIO TEST (Simulated) ---");
        } else if (command.equals("CALIB")) {
            mode = 0; // Return to real baro mode
            currentVarioSimu = 0.0;
            // Altitude and vario are now managed by MS5611
            MS5611.read();
            resetClimbFilter(pressureToAltitude(MS5611.getPressure()));
            Serial.println("--- MODE: REAL BARO (MS5611) ---");
        }
    }
}

// ***************************************************************
// SIMULATION LOGIC
// ***************************************************************

void updateSimulatedVario(unsigned long currentMillis) {
    if (isWaiting) {
        if (currentMillis - waitStartMillis >= 5000) {
            isWaiting = false;
            cycleStep = (cycleStep + 1) % 8;
            float targets[] = {2.0, 4.0, 2.0, 0.0, -2.0, -4.0, -2.0, 0.0};
            targetVario = targets[cycleStep];
        }
    } else {
        if (abs(currentVarioSimu - targetVario) < (SIMU_STEP + 0.01)) {
            currentVarioSimu = targetVario;
            isWaiting = true;
            waitStartMillis = currentMillis;
        } else {
            if (currentVarioSimu < targetVario) currentVarioSimu += SIMU_STEP;
            else currentVarioSimu -= SIMU_STEP;
        }
    }

    // Update simulated altitude
    altitude += (currentVarioSimu * (intervalBLE / 1000.0));
    if (altitude < 0) altitude = 0;
}

// ***************************************************************
// SETUP (with BLE initialization)
// ***************************************************************

void setup() {
    // Debug Serial
    Serial.begin(115200);
    // Communication Serial with ESP32-C6
    SerialPort.begin(250000, SERIAL_8N1, 20, 21); // RX=20, TX=21

    // Button Init
    pinMode(BUTTON_PLUS, INPUT_PULLUP);
    pinMode(BUTTON_MINUS, INPUT_PULLUP);

    // Start sound
    analogWrite(BUZZER_PIN, volume);

    // MS5611 Init
    Wire.begin();
    if (!MS5611.begin()) {
        Serial.println("Error connecting to MS5611!");
        while (1);
    }
    Serial.println("MS5611 Sensor initialized.");

    // Initial Calibration
    MS5611.setOversampling(OSR_ULTRA_HIGH);
    MS5611.read();
    pressure = MS5611.getPressure();
    resetClimbFilter(pressureToAltitude(pressure));

    // --- BLE INITIALIZATION ---
    Serial.println("Initializing BLE...");
    BLEDevice::init(BLE_NAME);

    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());

    BLEService *pService = pServer->createService(SERVICE_UUID);
    pCharacteristic = pService->createCharacteristic(
                                     CHARACTERISTIC_UUID,
                                     BLECharacteristic::PROPERTY_READ |
                                     BLECharacteristic::PROPERTY_NOTIFY
                                   );
    pCharacteristic->addDescriptor(new BLE2902());
    pService->start();

    BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);
    pAdvertising->setMinInterval(32); // 20 ms (unit: 0.625 ms), so that the watch hears each value
    pAdvertising->setMaxInterval(48); // 30 ms
    updateWatchBroadcast(0.0, altitude);
    // The library no longer adds the name once the advertising is ours: put it back for the phone
    BLEAdvertisementData scanResponse;
    scanResponse.setName(BLE_NAME);
    pAdvertising->setScanResponseData(scanResponse);
    BLEDevice::startAdvertising();
    Serial.println("BLE in 'Advertising' mode.");
    // --- END BLE INIT ---

    // Start Melody
    playStartupMelody();
}

void loop() {

    readSerialCommands(); // Check for VARIO/CALIB commands
    unsigned long currentMillis = millis();

    // --- BLOCK 1: REAL BARO MEASUREMENT (Priority) OR SIMULATION ---
    if (currentMillis - prevMillis >= interval) { // 20ms interval
        prevMillis = currentMillis;

        if (mode == 0) {
            // *** REAL BARO MODE ***
            if (MS5611.read() == MS5611_READ_OK) {
                float pressure_new = MS5611.getPressure();
                pressure = ((pressure*10)+pressure_new)/11; // Smoothed, for the display unit

                if (sensorLost()) {
                    // After the melody, or a sensor that is back: start again from here
                    resetClimbFilter(pressureToAltitude(pressure_new));
                } else {
                    // The time really elapsed: a measurement takes about as long as the interval
                    unsigned long nowMicros = micros();
                    updateClimbFilter(pressureToAltitude(pressure_new), (nowMicros - prevMeasureMicros) / 1000000.0f);
                    prevMeasureMicros = nowMicros;
                }

                if (altitude > maxAltitude) {
                    maxAltitude = altitude;
                }

                filteredClimbRate = (abs(climbRate) < ZERO_CLAMP_THRESHOLD) ? 0.0 : climbRate;
            } else if (sensorLost()) {
                // No sound rather than the one of an old measurement
                climbRate = 0.0;
                filteredClimbRate = 0.0;
            }
        }
        // Simulation logic is in the BLE block for timing
    }

    // --- BLOCK 2: BUZZER MANAGEMENT (Only if Real Mode AND BLE Disconnected) ---
    if (mode == 0 && !deviceConnected) {
        handlePulsedBuzzer(filteredClimbRate);
    } else {
        // Mute buzzer if in Simu Mode or BLE connected
        analogWrite(BUZZER_PIN, 0);
        buzzerState = false;
    }

    // --- BLOCK 3: SERIAL SEND (JSON) EVERY 20ms ---
    if (currentMillis - prevRSMillis >= intervalSend) {
        prevRSMillis = currentMillis;

        // If SIMU mode, send simulated values
        float jsonVario = (mode == 1) ? currentVarioSimu : filteredClimbRate;

        String data = "{\"pressure\":" + String(pressure) +
                      ",\"climbRate\":" + String(jsonVario) +
                      ",\"volSel\":" + String(volSel) + "}";
        SerialPort.println(data);
        Serial.println(data);
    }

    // --- BLOCK 4: BLE SEND (LK8EX1) EVERY 100ms ---
    bool sendBLE = false;
    if (currentMillis - prevBLEMillis >= intervalBLE) {
        prevBLEMillis = currentMillis;
        sendBLE = deviceConnected;

        // The simulation also runs without a phone, to try the watch on the ground
        if (mode == 1) updateSimulatedVario(currentMillis);
    }

    if (sendBLE) {
        float varioToSend;
        float altitudeToSend;

        if (mode == 1) {
            // 4a. Vario Test Mode
            varioToSend = currentVarioSimu;
            altitudeToSend = altitude;
        } else {
            // 4b. Real Baro Mode (Uses MS5611 values)
            varioToSend = filteredClimbRate;
            altitudeToSend = altitude;
        }

        // Build LK8EX1 Frame
        // Note: Assuming altitudeToPressurePa is defined
        float pressurePa = altitudeToPressurePa(altitudeToSend);
        int varioCmS = (int)(varioToSend * 100);

        char frameBuffer[100];
        // Format: $LK8EX1,Pressure(Pa),Altitude(m),Vario(cm/s),Temp,Batt,*Checksum
        sprintf(frameBuffer, "$LK8EX1,%.0f,%.0f,%d,20,999,*",
                             pressurePa,
                             altitudeToSend,
                             varioCmS);

        uint8_t checksum = calculateChecksum(frameBuffer);

        char finalFrame[105];
        sprintf(finalFrame, "%s%02X\r\n", frameBuffer, checksum);

        pCharacteristic->setValue(finalFrame);
        pCharacteristic->notify();

        Serial.printf("BLE: Vario: %.2f m/s | Alt: %.0f m\n", varioToSend, altitudeToSend);
    }

    // --- BLOCK 5: BROADCAST FOR THE WATCH EVERY 40ms ---
    if (currentMillis - prevWatchMillis >= intervalWatch) {
        prevWatchMillis = currentMillis;
        // Nothing new without the sensor: the watch then says that the vario is lost
        if (mode == 1 || !sensorLost()) {
            updateWatchBroadcast((mode == 1) ? currentVarioSimu : filteredClimbRate, altitude);
        }
    }

    handleButtons();
}

// ***************************************************************
// UTILITY FUNCTIONS
// ***************************************************************

// No measurement for a while
bool sensorLost() {
    return micros() - prevMeasureMicros > SENSOR_TIMEOUT;
}

// Start the filter again from an altitude, at rest
void resetClimbFilter(float startAltitude) {
    altitude = startAltitude;
    climbRate = 0.0;
    covAltAlt = ALTITUDE_NOISE * ALTITUDE_NOISE;
    covAltClimb = 0.0;
    covClimbClimb = 1.0;
    prevMeasureMicros = micros();
}

// One step of the Kalman filter, dt seconds after the last one: updates altitude and climbRate
void updateClimbFilter(float measuredAltitude, float dt) {
    // Prediction: the altitude follows the climb rate, which changes by the acceleration
    const float q = ACCEL_NOISE * ACCEL_NOISE;
    altitude += climbRate * dt;
    covAltAlt += dt * (2 * covAltClimb + dt * covClimbClimb) + q * dt * dt * dt * dt / 4;
    covAltClimb += dt * covClimbClimb + q * dt * dt * dt / 2;
    covClimbClimb += q * dt * dt;

    // Correction by the measurement
    float innovation = measuredAltitude - altitude;
    float innovationCov = covAltAlt + ALTITUDE_NOISE * ALTITUDE_NOISE;
    float gainAltitude = covAltAlt / innovationCov;
    float gainClimb = covAltClimb / innovationCov;
    altitude += gainAltitude * innovation;
    climbRate += gainClimb * innovation;
    covClimbClimb -= gainClimb * covAltClimb;
    covAltClimb -= gainAltitude * covAltClimb;
    covAltAlt -= gainAltitude * covAltAlt;
}

// Convert pressure (hPa) to altitude (m)
float pressureToAltitude(float pressure) {
    // 1 hPa = 100 Pa. Formula uses seaLevelPressure in hPa.
    return 44330.0 * (1.0 - pow(pressure / seaLevelPressure, 0.1903));
}

// Utility for BLE frame (Standard implementation)
float altitudeToPressurePa(float altitude) {
    // Sea Level Pressure (seaLevelPressure) is in hPa. Convert to Pa.
    float P0_Pa = seaLevelPressure * 100.0;
    // Inverse Barometric Formula (ISA)
    return P0_Pa * pow(1.0 - (altitude / 44330.0), (1.0 / 0.1903));
}

// Handle pulsed buzzer logic (BIP)
void handlePulsedBuzzer(float climbRateValue) {
    unsigned long currentMillis = millis();

    // --- Climbing Phase (Lift) ---
    if (climbRateValue > climbThreshold) {

        if (buzzerState) {
            if (currentMillis - dernierTemps >= bipDuration) {
                analogWrite(BUZZER_PIN, 0);
                buzzerState = false;
                dernierTemps = currentMillis;
            }
        } else {
            int maxInterval = 800;
            int minInterval = 100;
            float maxClimb = 5.0;
            bipInterval = map(constrain(climbRateValue * 100, (int)(climbThreshold * 100), (int)(maxClimb * 100)),
                              (int)(climbThreshold * 100), (int)(maxClimb * 100),
                              maxInterval, minInterval);

            if (currentMillis - dernierTemps >= (bipInterval - bipDuration)) {
                int frequency = map(climbRateValue * 100, (int)(climbThreshold * 100), (int)(maxClimb * 100), 800, 1800);
                frequency = constrain(frequency, 800, 1800);

                analogWriteFrequency(BUZZER_PIN, frequency);
                analogWrite(BUZZER_PIN, volume);

                buzzerState = true;
                dernierTemps = currentMillis;
            }
        }

    // --- Sinking Phase (Negative Vario) ---
    } else if (climbRateValue < sinkThreshold) {
        // Slow and fixed pulsing logic for sink
        if (buzzerState) {
            if (currentMillis - dernierTemps >= sinkBipDuration) {
                analogWrite(BUZZER_PIN, 0);
                buzzerState = false;
                dernierTemps = currentMillis;
            }
        } else {
            if (currentMillis - dernierTemps >= (sinkBipInterval - sinkBipDuration)) {
                analogWriteFrequency(BUZZER_PIN, 400); // Fixed low frequency
                analogWrite(BUZZER_PIN, volume);

                buzzerState = true;
                dernierTemps = currentMillis;
            }
        }

    // --- Dead Zone (Silence) ---
    } else {
        analogWrite(BUZZER_PIN, 0);
        buzzerState = false;
    }
}


// Handle volume buttons
void handleButtons() {
    if (digitalRead(BUTTON_PLUS) == LOW) {
        volSel += 1;
        volSel = constrain(volSel, 0, 7);
        volume = volumeArray[volSel];

        analogWriteFrequency(BUZZER_PIN,1000);
        analogWrite(BUZZER_PIN, volume);
        delay(500);
        analogWrite(BUZZER_PIN, 0);
    }
    if (digitalRead(BUTTON_MINUS) == LOW) {
        volSel -= 1;
        volSel = constrain(volSel, 0, 7);
        volume = volumeArray[volSel];

        analogWriteFrequency(BUZZER_PIN,1000);
        analogWrite(BUZZER_PIN, volume);
        delay(500);
        analogWrite(BUZZER_PIN, 0);
    }
}

// Play startup melody (Mario)
void playStartupMelody() {
    int melody[] = {
      NOTE_E6, NOTE_E6, NOTE_E6, NOTE_C6, NOTE_E6, NOTE_G6, NOTE_G5
    };
    int noteDurations[] = {
      NOTE_SHORT, NOTE_SHORT, NOTE_SHORT, NOTE_SHORT, NOTE_MED, NOTE_MED, NOTE_MED
    };
    int notes = sizeof(melody) / sizeof(melody[0]);

    unsigned long startMelodyTime = millis();
    unsigned long lastJsonTime = startMelodyTime;

    for (int i = 0; i < notes; i++) {
        int frequency = melody[i];
        int duration = noteDurations[i];

        if (frequency > 0) {
            analogWriteFrequency(BUZZER_PIN, frequency);
            analogWrite(BUZZER_PIN, MELODY_VOLUME);
        } else {
            analogWrite(BUZZER_PIN, 0);
        }

        unsigned long startNoteTime = millis();
        while (millis() - startNoteTime < duration) {
              // Send null JSON frame every 20 ms to keep connection alive
            if (millis() - lastJsonTime >= JSON_SEND_INTERVAL) {
                String data = "{\"pressure\":0.0,\"climbRate\":0.0,\"volSel\":0}";
                SerialPort.println(data);
                Serial.println(data);
                updateWatchBroadcast(0.0, altitude); // Same for the watch
                lastJsonTime = millis();
            }
            delay(1);
        }

        analogWrite(BUZZER_PIN, 0);
        delay(5);
    }

    // Wait until total startup duration is reached (4 seconds)
    while (millis() - startMelodyTime < STARTUP_DURATION) {
        if (millis() - lastJsonTime >= JSON_SEND_INTERVAL) {
            String data = "{\"pressure\":0.0,\"climbRate\":0.0,\"volSel\":0}";
            SerialPort.println(data);
            Serial.println(data);
            updateWatchBroadcast(0.0, altitude);
            lastJsonTime = millis();
        }
        delay(1);
    }

    analogWrite(BUZZER_PIN, 0);
}
