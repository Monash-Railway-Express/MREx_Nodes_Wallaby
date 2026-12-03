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
 * @date_created 2/2026
 * @date_modified 3/12/2026
 *
 * @version 1.1.4
 *
 * @organisation MREX
 */

#include "../../../shared/MREx.h"
#include <CAN_MREx.h>
#include <Preferences.h>
#include <marker_detection.h>

void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(STARTUP_DELAY_MS);
    Serial.println("Serial Coms started at 115200 baud");

    // Initialise CAN MREx and start the FreeRTOS CAN task.
    // NODE_ID must NOT be const — task takes &NODE_ID as pvParameters.
    initCANMREX(TX_GPIO_NUM, RX_GPIO_NUM, NODE_ID);

    xTaskCreatePinnedToCore(
        CAN_Task,
        "CAN Task",
        4096,
        &NODE_ID,
        3,
        NULL,
        0
    );

    // User code Setup Begin: -----------------------------------------------

    // --- Register OD entries ---
    // od_challenge_mode: written by Node 3 (driver controls) via SDO on switch
    // change. Registered as RW so the CAN library accepts incoming SDO writes.
    registerODEntry(OD_CHALLENGE_MODE_INDEX, OD_CHALLENGE_MODE_SUBINDEX,
                    2, sizeof(od_challenge_mode), &od_challenge_mode);

    // od_autostop_detection: written by this node; readable by others via SDO.
    registerODEntry(OD_AUTOSTOP_DETECTION_INDEX, OD_AUTOSTOP_DETECTION_SUBINDEX,
                    2, sizeof(od_autostop_detection), &od_autostop_detection);

    registerODEntry(OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, 2, sizeof(od_location_counter), &od_location_counter);

    registerODEntry(OD_TRUE_SPEED_INDEX, OD_TRUE_SPEED_SUBINDEX, 2, sizeof(od_true_speed), &od_true_speed);
    //map speed rpdo
    configureRPDO(0, PDO_TS_COB_ID, 255, 0);
    mapRPDO(0, PDO_TS_MAP, PDO_TS_COUNT);

    // --- Set pin modes ---
    // Sensor pins are analog inputs. analogRead does not require pinMode but
    // INPUT is set explicitly to prevent accidental driving of the pins.
    pinMode(SENSOR_A_PIN, INPUT);
    pinMode(SENSOR_B_PIN, INPUT);

    //TO DO - set up PDO


    //initialise Preferences object
    locAnnouncePrefs.begin("myPrefs", false);
    bool doesLocationValueExist = locAnnouncePrefs.isKey("Location");

    if(!doesLocationValueExist){
      locAnnouncePrefs.putUChar("Location", 0);
    }else{
      od_location_counter = locAnnouncePrefs.getUChar("Location");
    }

    // User code Setup end --------------------------------------------------
}

void loop() {
    switch (nodeOperatingMode) {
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
 * @brief Stopped state — reset all autostop state. No CAN writes.
 */
void StoppedMode(void) {
    //TODO - remove all this possibly
    autostopLatched       = false;
    od_autostop_detection = 0;
    sensorConfirmCount    = 0;
}

/**
 * @brief Pre-operational state — monitor sensor circuit for faults only.
 */
void PreOpMode() {
    CheckSensorCircuit();
}

/**
 * @brief Operational state — full detection functionality.
 */
void OperationalMode() {

    CheckSensorCircuit();

    HandleLocationAnnoucement();

    // Release latch if Node 3 has written a new challenge mode that is not autostop. 
    if (autostopLatched && (od_challenge_mode != CHALLENGE_AUTO_STOP)) {
        Serial.println("[Autostop] INFO: Challenge mode changed — latch released.");
        autostopLatched       = false;
        od_autostop_detection = 0;
        sensorConfirmCount    = 0;
    }

    // Only run autostop when in the correct mode
    if (od_challenge_mode == CHALLENGE_AUTO_STOP) {
        HandleAutostop();
    }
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
void CheckSensorCircuit(void) {
    //Initally assume not faultly
    static bool circuitFaultLatch  = false;

    static uint32_t lastMs = 0;
    uint32_t nowMs = millis();

    if ((nowMs - lastMs) < SENSOR_POLL_MS) {
        return;
    }
    lastMs = nowMs;

    bool aHigh, bHigh;
    bool valid = ReadSensor(&aHigh, &bHigh);
    

    if (!valid) {
        // Send a minor EMCY once per fault onset — logs the warning on the CAN
        // bus without halting the system. Priority 1 = minor 
        if (!circuitFaultLatch) {
            sendEMCY(1, NODE_ID, EMCY_SENSOR_CIRCUIT_FAULT);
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
 * @brief Requires AUTOSTOP_CONFIRM_COUNT consecutive HIGH readings on Sensor A (with valid circuit) before sending SDO to Node 3. 
 */
void HandleAutostop() {
    static uint32_t lastSensorMs = 0;
    static uint32_t lastSDOWrite = 0;
    uint32_t nowMs = millis();

    // Latch holds until Node 3 writes a new od_challenge_mode != 3.
    // OperationalMode() detects that change and resets the latch.
    if (autostopLatched) {
        return;
    }

    // Poll sensor at SENSOR_POLL_MS interval.
    if ((nowMs - lastSensorMs) < SENSOR_POLL_MS) {
        return;
    }
    lastSensorMs = nowMs;

    bool aHigh, bHigh;
    bool valid = ReadSensor(&aHigh, &bHigh);

    if (!valid) {
        // Circuit fault — do not trigger. EMCY is handled by _CheckSensorCircuit.
        sensorConfirmCount = 0;
        return;
    }

    if (aHigh) {
        sensorConfirmCount++;

        if (sensorConfirmCount >= AUTOSTOP_CONFIRM_COUNT) {
            autostopLatched       = true;
            od_autostop_detection = 1;

            // SDO write od_autostop_detection to Node 3 so it knows the
            // marker was detected. Node 3 must register 0x1050:00 as a
            // writable uint8_t OD entry to receive this.
            if((nowMs-lastSDOWrite)>500){
                executeSDOWrite(NODE_ID, MOTOR_ID,
                                OD_AUTOSTOP_DETECTION_INDEX, OD_AUTOSTOP_DETECTION_SUBINDEX,
                                sizeof(od_autostop_detection), &od_autostop_detection);
                lastSDOWrite = millis();
                // _SendDetectionAlert();
                // sendEMCY(1, NODE_ID, EMCY_AUTOSTOP_TRIGGERED);
                Serial.println("[Autostop] TRIGGERED — marker confirmed, detection sent to Node 1 - Motor.");
            }
        }
    } else {
        sensorConfirmCount = 0;
    }
}

// =============================================================================
// Location Annoucement Functions
// =============================================================================

/**
 * @brief Iterates the location of the train per the technical specifications
 */
void HandleLocationAnnoucement() {
    //Check the location counter and update 
    uint8_t newLocation = ChangeLocation();
    
    
    
    if(od_true_speed<=0 && standstillFlag){
        executeSDOWrite(NODE_ID, AUDIO_ID,  OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, sizeof(od_location_counter), &od_location_counter);
        executeSDOWrite(NODE_ID, DRIVER_ID, OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, sizeof(od_location_counter), &od_location_counter);
        standstillFlag = LOW;
    }

    if(newLocation != od_location_counter){
        od_location_counter = newLocation;
        Serial.print("At location: " );
        Serial.println(od_location_counter);
        locAnnouncePrefs.putUChar("Location", od_location_counter);
        switch (od_location_counter) {
            case LOC_ANN1_START: SendPassing()   ; break; //Point 1
            //Have traction markers here in circuit
            case LOC_ANN2_AUTOSTOP: SendPassing()   ; break; //Point 2
            case LOC_ANN3_COMFORT: SendStandStill(); break; //Point 3
            case LOC_ANN4_COMFORT_END: SendStandStill(); break; //Point 4
            case LOC_ANN5_HAVEN: SendPassing()   ; break; //Point 5
            case LOC_ANN6_TCN: SendStandStill(); break; //Point 6
            case LOC_ANN7_TCN_END: SendPassing()   ; break;
            case LOC_ANN8_END: SendStandStill(); break;
            default: break;  // fail-safe
        }   
    }
}


void SendPassing() {
    executeSDOWrite(NODE_ID, AUDIO_ID,  OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, sizeof(od_location_counter), &od_location_counter);
    executeSDOWrite(NODE_ID, DRIVER_ID, OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, sizeof(od_location_counter), &od_location_counter);
}

/*
@brief function to call a standstill announcement to be sent. Sets a flag when called, and only sends location announcement when loco stops
*/
void SendStandStill() {
    if(!standstillFlag){
      standstillFlag = HIGH;
    }
}

uint8_t ChangeLocation() {
    static uint32_t lastMs      = 0;
    static uint32_t lastValidLoc = 0; //the last time a valid location was detected
    static uint8_t prev_challenge_mode = 0;

    static bool autostopArmed;
    static bool tractionArmed;

    //change detection
    //set flag for autostop and traction announcement start.
    if(prev_challenge_mode != od_challenge_mode){
      prev_challenge_mode = od_challenge_mode;
      switch(od_challenge_mode){
        Serial.print("CHALLENGE VALUE:");
        Serial.println(od_challenge_mode);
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
    
    uint32_t nowMs = millis();
    uint8_t newLocation = od_location_counter;
    if ((nowMs - lastMs) < SENSOR_POLL_MS) return od_location_counter;
    lastMs = nowMs;

    bool aHigh, bHigh;
    bool valid = ReadSensor(&aHigh, &bHigh);

    if (!valid) {
        // Circuit fault — do not trigger. EMCY is handled by _CheckSensorCircuit.
        sensorConfirmCount = 0;
        return od_location_counter;

    }

    if (aHigh) {
        sensorConfirmCount++;


        if (sensorConfirmCount >= AUTOSTOP_CONFIRM_COUNT) {
            if((nowMs - lastValidLoc) >= LOC_ANN_CD){
              if(od_location_counter < LOC_ANN_MAX_COUNT){
                if(autostopArmed){
                  newLocation = LOC_ANN2_AUTOSTOP;
                }else if(tractionArmed){
                  newLocation = LOC_ANN6_TCN;
                }else{
                  newLocation = od_location_counter + 1;
                }
                
              }else{
                newLocation = 0;
              }
              
              lastValidLoc = nowMs;
              Serial.println("Sensor TRIGGERED — marker confirmed, location updated" );
            }
           

        
        }
    }else {
        sensorConfirmCount = 0;
    }

    return newLocation;
}
