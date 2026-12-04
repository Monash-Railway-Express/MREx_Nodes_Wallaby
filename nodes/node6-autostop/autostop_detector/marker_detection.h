#include <stdint.h>

#ifndef MARKER_DETECTION
#define MARKER_DETECTION

#include "../../../shared/MREx.h"

// NODE_ID must NOT be const — task takes &NODE_ID as pvParameters.
uint8_t NODE_ID = AUTOSTOP_ID;

//Defining Preferences object to store current location for location announcement
//docs: https://docs.espressif.com/projects/arduino-esp32/en/latest/tutorials/preferences.html
Preferences locAnnouncePrefs;

// --- CAN transceiver pins ---
#define TX_GPIO_NUM GPIO_NUM_14
#define RX_GPIO_NUM GPIO_NUM_13

// --- SENSOR GPIO pins --- TODO - WTF THIS ISN"T THE  SAME WTFFFFFFFF
const uint8_t SENSOR_A_PIN = 1;  // Reflector detected (ADC1_CH4)
const uint8_t SENSOR_B_PIN = 2;  // Inverse output (ADC1_CH5)

// Defining Function prototypes
void loop();


bool ReadSensor(bool *aHigh, bool *bHigh);
void CheckSensorCircuit();

void HandleAutostop();

uint8_t ChangeLocation();
void SendPassing();
void SendStandStill();
void HandleLocationAnnoucement();



// --- Location Announce Definitions ---
#define LOC_ANN1_START 1
#define LOC_ANN2_AUTOSTOP 4
#define LOC_ANN3_COMFORT 5
#define LOC_ANN4_COMFORT_END 6
#define LOC_ANN5_HAVEN 7
#define LOC_ANN6_TCN 8
#define LOC_ANN7_TCN_END 9
#define LOC_ANN8_END 10


//TODO - go through these globals!!

#define LOC_ANN_CD 1000 //cooldown between location annoucement changes 5s
#define LOC_ANN_MAX_COUNT 10
bool overrideIncrement = LOW; //this is set when a challenge mode (eg. Autostop, Energy Recovery, Traction) is selected, to override the normal incrementing
bool standstillFlag = LOW; //flag for when a standstill announcement is triggered (eg. ride comfort start)

// ADC threshold for treating a sensor output as logic HIGH.
// 200 / 4095 * 3.3V ~ 0.16V — safely above noise, well below the 1V minimum
// HIGH voltage. Adjust if noise floor is higher on the physical board.
static const uint16_t SENSOR_DETECT_THRESHOLD_ADC = 200;

// --- Timing constants (all in milliseconds) ---
static const uint32_t SENSOR_POLL_MS = 20;   // Sensor read interval

// --- Safety threshold ---
// Number of consecutive SENSOR_POLL_MS reads that must all be HIGH before the
// autostop triggers. Prevents transient reflections or EMI from causing a
// false stop. At 20 ms interval: 3 reads = minimum 60 ms of continuous
// detection required.
static const uint8_t AUTOSTOP_CONFIRM_COUNT   = 2;

// --- EMCY error codes (Node 6 range: 0x0006xxxx) ---
// Priority 0 = major (halts system), priority 1 = minor (logged warning, no halt).
static const uint32_t EMCY_SENSOR_CIRCUIT_FAULT = 0x00060601;  // A == B (circuit open/short)
static const uint32_t EMCY_AUTOSTOP_TRIGGERED   = 0x00060602;  // Marker detected, alert sent


// --- Misc ---
static const uint32_t SERIAL_BAUD_RATE = 115200;
static const uint32_t STARTUP_DELAY_MS = 1000;

// --- Internal node state ---
// These are reset on every entry to StoppedMode so state does not carry
// across NMT cycles.
static bool    autostopLatched    = false; // True once marker confirmed; stays until mode changes
static uint8_t sensorConfirmCount = 0U;   // Consecutive positive sensor reads

#endif // MARKER_DETECTION
