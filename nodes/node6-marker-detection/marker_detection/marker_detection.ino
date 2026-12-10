/**
 * @file marker_detection.ino
 * @brief Marker Detection node — QS18VP6LP photoelectric sensor interface and 
 * marker-triggered motor stop for the MREx autostop and location annoucement challenge.
 *  
 * @details When the lineside marker is observed by the photoelectric sensor, ReadSensor() confirms a detection if the THRESHOLD is met. 
 * Marker detection is used in 2 challenges: Autostop and Lineside Announcement
 * 
 * For Autostop - whilst in autostop challenge mode, latch and send to motor node - once the marker has been detected 
 * For Location Annoucement - for 2 types of positions (passing and standing) send to audio and driver control - once detected and under the correct conditions
 * 
 * @author Patrick McCarthy
 * @author Audrey Tasevski
 * @author Aung Hpone Thant
 * @author Nhan Nguyen
 *
 * @date_created DD/02/2026
 * @date_modified 10/12/2026
 *
 * @version 1.3.2
 *
 * @organisation MREX
 */

#include "../../../shared/MREx.h"
#include <CAN_MREx.h>
#include <Preferences.h>
#include <marker_detection.h>

// TODO(Audrey): remove cooldown by changing confirm count for changelocation function
// TODO(Audrey): Magic number 1 used when setting od_autostop_detection


void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(STARTUP_DELAY_MS);
    Serial.println("Serial Coms started at 115200 baud");

    // Initialise CAN MREx and start the FreeRTOS CAN task.
    InitCANMREx(TX_GPIO_NUM, RX_GPIO_NUM, NODE_ID);

    xTaskCreatePinnedToCore(
        CanTask,
        "CAN Task",
        6144,
        &NODE_ID,
        3,
        NULL,
        0
    );

    // --- Register OD entries ---
    RegisterODEntry(OD_CHALLENGE_MODE_INDEX, OD_CHALLENGE_MODE_SUBINDEX, 2, sizeof(od_challenge_mode), &od_challenge_mode);

    RegisterODEntry(OD_AUTOSTOP_DETECTION_INDEX, OD_AUTOSTOP_DETECTION_SUBINDEX, 2, sizeof(od_autostop_detection), &od_autostop_detection);

    RegisterODEntry(OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, 2, sizeof(od_location_counter), &od_location_counter);

    RegisterODEntry(OD_TRUE_SPEED_INDEX, OD_TRUE_SPEED_SUBINDEX, 2, sizeof(od_true_speed), &od_true_speed);

    // --- Set pin modes ---
    // Sensor pins are analog inputs. analogRead does not require pinMode but
    // INPUT is set explicitly to prevent accidental driving of the pins.
    pinMode(SENSOR_A_PIN, INPUT);
    pinMode(SENSOR_B_PIN, INPUT);

    //Set up RPDO (True Speed)
    ConfigureRPDO(0, PDO_TS_COB_ID, 255, 0);
    MapRPDO(0, PDO_TS_MAP, PDO_TS_COUNT);

    //Initialise Preferences object - To remember previous location after loco restart
    locAnnouncePrefs.begin("myPrefs", false);
    bool doesLocationValueExist = locAnnouncePrefs.isKey("Location");

    if(!doesLocationValueExist) {
        locAnnouncePrefs.putUChar("Location", 0);
    } else {
        od_location_counter = locAnnouncePrefs.getUChar("Location");
    }
}

void loop() {
    switch (od_node_operating_mode) {
        case MODE_STOPPED:      StoppedMode();      break;
        case MODE_PREOP:        PreOpMode();        break;
        case MODE_OPERATIONAL:  OperationalMode();  break;
        default:                StoppedMode();      break;  // fail-safe
    }
}

// =============================================================================
// Operating mode handlers
// =============================================================================

/**
 * @brief Stopped state 
 */
void StoppedMode(void) {
    Serial.println("Stopped Mode");
    //Do nothing in stopped mode
}

/**
 * @brief Pre-operational state — monitor sensor circuit for faults only.
 */
void PreOpMode() {
    Serial.println("Pre-Op Mode");
    CheckSensorCircuit();
}

/**
 * @brief Operational state — full detection functionality.
 */
void OperationalMode() {
    Serial.println("Op Mode");
    CheckSensorCircuit();
    HandleAutostop();
    HandleLocationAnnoucement();
}


// =============================================================================
// Marker Detection Functions
// =============================================================================

/**
 * @brief Read both sensor outputs and classify each as HIGH or LOW.
 *
 * @param[out] aHigh  True if Sensor A output is above detection threshold.
 * @param[out] bHigh  True if Sensor B output is above detection threshold.
 * @return If the Circuit is healthy (A != B).
 */
bool ReadSensor(bool *aHigh, bool *bHigh) {
    int aAdc = analogRead(SENSOR_A_PIN);
    int bAdc = analogRead(SENSOR_B_PIN);

    *aHigh = (aAdc >= SENSOR_DETECT_THRESHOLD_ADC);
    *bHigh = (bAdc >= SENSOR_DETECT_THRESHOLD_ADC);

    // A and B are wired to complementary sensor outputs. They must always
    // be logical opposites. Equality means a wire is open or shorted.
    return (*aHigh != *bHigh);
}

/**
 * @brief Non-blocking sensor circuit health check. Sends minor EMCY on fault onset.
 */
void CheckSensorCircuit() {
    //Initally assume not faultly
    static bool circuitFaultLatch  = false;

    static uint32_t lastSensorMs = 0;
    uint32_t nowMs = millis();

    //Makes sure there is 'sufficent' gap between ReadSensor readings
    if ((nowMs - lastSensorMs) < SENSOR_POLL_MS) return;
    lastSensorMs = nowMs;

    bool aHigh, bHigh;
    bool valid = ReadSensor(&aHigh, &bHigh);
    

    if (!valid) {
        // Send a minor EMCY once per fault onset — logs the warning on the CAN
        // bus without halting the system. Priority 1 = minor 
        if (!circuitFaultLatch) {
            SendEMCY(1, NODE_ID, EMCY_SENSOR_CIRCUIT_FAULT);
            circuitFaultLatch = true;
            Serial.println("[Autostop] WARN: Sensor circuit fault — A == B.");
        }
    } else {
        if (circuitFaultLatch) {
            Serial.println("[Autostop] INFO: Sensor circuit recovered.");
        }
        circuitFaultLatch = false;
    }
}

// =============================================================================
// Autostop Functions
// =============================================================================


/**
 * @brief Handles autostop marker detection using sensor readings.
 * 
 * 2 Checks of challenge mode and autostopLatch 
 * Requires SENSOR_POLL_MS poll between sensor detections
 * Requires DETECTION_CONFIRM_COUNT consecutive HIGH readings on
 * Sensor A (with a valid circuit) before sending an SDO to Node 1 (motor).
 */
void HandleAutostop() {
    static bool autostopLatched = false;
    static uint8_t sensorConfirmCount = 0;

    // Check in correct od_challenge_mode 
    if (od_challenge_mode != CHALLENGE_AUTO_STOP) {
        //Reset all detection variables for new autostop dection poll
        autostopLatched = false;
        od_autostop_detection = 0;
        sensorConfirmCount = 0;
        return;
    }

    // Has autosstop been triggered before? Latch prevents the send of multiple SDO sends
    if (autostopLatched) return;

    static uint32_t lastSensorMs = 0;
    uint32_t nowMs = millis();
    // Poll sensor at SENSOR_POLL_MS interval - Makes sure there is 'sufficent' gap between ReadSensor readings
    if ((nowMs - lastSensorMs) < SENSOR_POLL_MS) return;
    lastSensorMs = nowMs;

    bool aHigh, bHigh;
    bool valid = ReadSensor(&aHigh, &bHigh);

    // If Circuit fault — reset counter - EMCY sent in CheckSensorCircuit
    if (!valid) {
        sensorConfirmCount = 0;
        return;
    }

    //Marker Detection when aHigh == 1
    if (aHigh) {
        sensorConfirmCount++;

        if (sensorConfirmCount >= DETECTION_CONFIRM_COUNT) {
            Serial.println("[Autostop] TRIGGERED — marker confirmed");
            autostopLatched = true;
            od_autostop_detection = 1;
            ExecuteSDOWrite(NODE_ID, MOTOR_ID, OD_AUTOSTOP_DETECTION_INDEX, OD_AUTOSTOP_DETECTION_SUBINDEX, sizeof(od_autostop_detection), &od_autostop_detection);
        }

    } else {
        //Not successive count - reset counter
        sensorConfirmCount = 0;
    }
}

// =============================================================================
// Location Announcement Functions
// =============================================================================

/**
 * @brief Handles train location updates and triggers the corresponding location announcements.
 *
 * Updates and saves the location counter when a new location is detected.
 * Passing announcements are sent immediately, while standstill announcements
 * are held until the train has stopped.
 */
void HandleLocationAnnouncement() {
    //Check the location counter and update 

    uint8_t newLocation = ChangeLocation();
    
    //Flag for when a standstill announcement is triggered
    static bool standstillFlag = false; 

    if(newLocation != od_location_counter){
        od_location_counter = newLocation;
        Serial.print("At location: " );
        Serial.println(od_location_counter);
        locAnnouncePrefs.putUChar("Location", od_location_counter);
        switch (od_location_counter) {
            case LOC_ANN1_START: SendPassing(); break; //Point 1
            case LOC_ANN2_AUTOSTOP: SendPassing(); break; //Point 2
            case LOC_ANN3_COMFORT: standstillFlag = true;; break; //Point 3
            case LOC_ANN4_COMFORT_END: standstillFlag = true;; break; //Point 4
            case LOC_ANN5_HAVEN: SendPassing(); break; //Point 5
            case LOC_ANN6_TCN: standstillFlag = true;; break; //Point 6
            case LOC_ANN7_TCN_END: SendPassing(); break; //Point 7
            case LOC_ANN8_END: standstillFlag = true;; break; //Point 8
            default: break;  // fail-safe
        }   
    }
    //Check if can SendStandStill when flag is updated
    SendStandStill(standstillFlag);
}

/**
 * @brief List of SDO messages to send for PASSING location 
 */
void SendPassing() {
    Serial.println("[Location] Sending PASSING Message to Nodes");
    ExecuteSDOWrite(NODE_ID, AUDIO_ID,  OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, sizeof(od_location_counter), &od_location_counter);
    ExecuteSDOWrite(NODE_ID, DRIVER_ID, OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, sizeof(od_location_counter), &od_location_counter);
}

/**
 * @brief List of SDO messages to send for STOPPING location 
 * 
 * @param[out] standstillFlag Flag for when a standstill announcement is triggered when location updates
 * Checks true speed and standStillFlag when location has been met
 */
void SendStandStill(bool &standstillFlag) {
    if(od_true_speed<=0 && standstillFlag){
        Serial.println("[Location] Sending STOPPING Message to Nodes");
        ExecuteSDOWrite(NODE_ID, AUDIO_ID,  OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, sizeof(od_location_counter), &od_location_counter);
        ExecuteSDOWrite(NODE_ID, DRIVER_ID, OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, sizeof(od_location_counter), &od_location_counter);
        standstillFlag = false;
    }
}

/**
 * @brief Updates the train's location counter based on sensor marker detection.
 *
 * Polls Sensor A at the configured interval and requires consecutive HIGH
 * readings with a valid sensor circuit before confirming a marker.
 *
 * Applies a cooldown between accepted marker detections and prevents the
 * same marker from triggering multiple location updates without first
 * detecting a LOW sensor reading.
 *
 * @return The updated location counter, or the existing counter if no valid marker detection has occurred.
 */
uint8_t ChangeLocation() {
    static uint8_t sensorConfirmCount = 0;
    uint32_t nowMs = millis();
    
    //Challenge check
    static bool autostopArmed;
    static bool tractionArmed;
    ChallengeCheck(autostopArmed, tractionArmed); //Set flag for autostop and traction announcement start.

    //Sensor Polling Check 
    static uint32_t lastSensorMs = 0;
    if ((nowMs - lastSensorMs) < SENSOR_POLL_MS) return od_location_counter; //Makes sure there is 'sufficent' gap between ReadSensor readings
    lastSensorMs = nowMs;

    //Read Sensor
    bool aHigh, bHigh;
    bool valid = ReadSensor(&aHigh, &bHigh);

    // Circuit fault check - EMCY is handled by CheckSensorCircuit.
    if (!valid) {
        sensorConfirmCount = 0;
        return od_location_counter;
    }
    
    //Marker Detection when aHigh == HIGH
    if (aHigh) {
        sensorConfirmCount++;

        //Prevents multiple location updates on single marker
        static uint32_t lastValidLoc = 0;

        //Above threshold and cooldown check
        if (sensorConfirmCount >= DETECTION_CONFIRM_COUNT && (nowMs - lastValidLoc) >= LOC_ANN_COOLDOWN) {
            Serial.println("[Location Annoucement] TRIGGERED — marker confirmed, location updated");
            lastValidLoc = nowMs;
            sensorConfirmCount = 0;

            //Location Number Updates
            if(autostopArmed){
                return LOC_ANN2_AUTOSTOP;
            } else if(tractionArmed){
                return LOC_ANN6_TCN;
            } else {
                return (od_location_counter < LOC_ANN_MAX_COUNT)? od_location_counter + 1 : 0;
            }
        }     
    } else {
        //Not successive count - reset counter
        sensorConfirmCount = 0;
    }
    //Fail-safe - when sensor and dection confirm counts not met
    return od_location_counter;
}

/**
 * @brief Upon Change in Challenge Mode - Set Challenge Flags
 * 
 * @param[out] autostopArmed setting autostop flag 
 * @param[out] tractionArmed setting traction flag
 */
void ChallengeCheck(bool &autostopArmed, bool &tractionArmed){
    static uint8_t challengeModePrev = 0;
    if(challengeModePrev != od_challenge_mode){
        challengeModePrev = od_challenge_mode;
        Serial.print("CHALLENGE VALUE: ");
        Serial.println(od_challenge_mode);
        switch(od_challenge_mode){
            case CHALLENGE_AUTO_STOP:
                autostopArmed = HIGH;
                tractionArmed = LOW;
                break;
            
            case CHALLENGE_TRACTION:
                autostopArmed = LOW;
                tractionArmed = HIGH;
                break;

            default:
                autostopArmed = LOW;
                tractionArmed = LOW;
                break;
        }
    }
}
