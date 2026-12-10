# MREx_Nodes

## Node Overview

This is a table summarising all of the data arriving and leaving from each node as a reference.
https://docs.google.com/spreadsheets/d/1OaXG5B06xnvpNkGQIkrtbM_n-pCCqvnd99yezD7YYoQ/edit?gid=0#gid=0

## Node 1: Motor Controller

The motor controller node connects the Motor Controller and reversing contactors to the wider CAN Bus network.

## Node 2: Brakes

## Node 3: Driver Controller

The Driver Controller node handles all communication of external inputs and outputs to control the train. This comprises of 2 main functionalities: the controller inputs through buttons and switches as well as the display of the train vitals through the LCD screen.

All analogue inputs are constantly being read into a buffer via core 0 on the 'InputTask'.

Core 1 polls the current 'mode of operation functionality' - see the following paragraph for specfic mode functions - all SDO communication only happens when a variable state UPDATES as to avoid flooding the CANbus network.

### Mode operation fucntionality

- Stopped Mode
  - No read functionality from any input
- Pre Operational
  - HandleDirection();
    - Sends the direction of the train
  - HandleChallenge();
    - Send the current challenge mode (i.e energy recovery, autostop)
  - HandleParking();
    - Changes the state of the service brake
  - HandleHorn();
    - Sounds the horn
  - HandleLocation();
    - Clears the current location counter for location annoucment challenge
  - HandleEmcyClear();
    - Clears the DISPLAY emergency buffer - to observe new EMCY calls
- Operational
  - HandleInputs();
    - Average the buffer and send the values of both REGEN and THROTTLE potentiometer inputs
  - HandleChallenge();
  - HandleParking();
  - HandleHorn();
  - HandleLocation();
  - HandleEmcyClear();

### Controller Inputs

There are several inputs that need to be recorded and communicated to other nodes of the train inlcuding:

| Input Variable      | Brief Description                                        | Node Communication  |
| ------------------- | -------------------------------------------------------- | ------------------- |
| od_regen_brake      | The regenerative braking value from a variable pot input | a TPDO message      |
| od_motor_command    | The desired speed value from a variable pot input        | a TPDO message      |
| od_service_brake_dc | The apply/release of the parking (service) brake         | a SDO to NODE 2     |
| od_direction_mode   | The direction of travel (i.e Forward, Backward, Neutral) | a SDO to NODE 1 & 4 |
| od_challenge_mode   | The desired challenge mode of the train                  | a SDO to NODE 1 & 6 |
| od_horn_toggle      | Sound horn upon STATE change (press to sound)            | a SDO to NODE 5     |

The change of operation mode is a sendNMT message that is commmunicated to ALL connected nodes. This directly changes each nodes nodeOperatingMode. If communication to ANY node is UNSUCCESSFUL - an major EMCY is called.

### LCD Screen

The updateNextion function is handled after 'mode operation fucntionalities' has been completed.

The LCD screen displays the following information to the train driver including ALL PREVIOUS controller input states (as listed above) as well as ADDITIONALLY the RPDO values of:

| Variable            | Transmision NODE | Brief Description                                 |
| ------------------- | ---------------- | ------------------------------------------------- |
| od_true_speed       | 1                | The actual speed of the train - not the requested |
| od_tractive_effort  | 1                | Value requaired from Technical Spec - Equation    |
| od_current          | 7                | Current through locomotive                        |
| od_voltage          | 7                | Voltage through locomotive                        |
| od_soc              | 7                | State of charge of batteries                      |
| od_power            | 7                | Power through the locomotive                      |
| od_recovered_energy | 7                | Energy recovered from regen braking               |

The location annoucment challenge is handled as a POP-UP on the screen with od_location_counter

TEMPERATURE - IN PROGRESS

## Node 4: Lights

## Node 5: Audio

## Node 6: Lineside Marker Detection

This node reads a QS18VP6LP photoelectric sensor whose two complementary voltage-divided outputs are wired to SENSOR_A_PIN (positive detection, HIGH when object present) and SENSOR_B_PIN (inverse/negative output, must always equal logical-NOT of A). Both outputs are checked each poll cycle; if they are identical the circuit is considered faulty and a minor EMCY is sent once per fault onset.

Marker detection is used in 2 challenges: Autostop and Lineside Announcement

### Marker Trigger Sequence

NOTE: Marker detection is only allowed in OPERATIONAL mode.

When the lineside marker is observed by the photoelectric sensor ReadSensor() confirms a detection if the THRESHOLD is met. As lighting on the rails and the use of analogRead can't distinguish subtle changes, the marker itself influences this threshold value.

### Autostop Challenge

This node recieves od_challenge_mode from NODE 3. If this value is **NOT** 3 - indicitive of the autostop challenge, the HandleAutostop() function is **EXITED**.

HandleAutostop() includes:
1. A check of a challenge latch
  - This makes sure we haven't already completed autostop and send another message to the motor
2. A check of SENSOR_POLL_MS 
  - To make sure there is 'sufficent' gap between ReadSensor readings
3. Actually reading the sensor with ReadSensor
  - When sensor returns HIGH iterate sensorConfirmCount
  - If sensorConfirmCount is above DETECTION_CONFIRM_COUNT
     - Latch the challage - as we have 'completed' the challenge
     - update the variable od_autostop_detection
     - send SDO with od_autostop_detection to NODE 1

Whilst not in od_challenge_mode == 3, the challenge latch is reconfigured to 0, ready again for another autostop attempt.

### Location Announcement Challenge

The annoucement is implemented as a counter - od_location_counter - which is iterated on when the marker is detected with ReadSensor() regardless of CHALLENGE mode.
The ChangeLocation() function employs helper function ChallengeCheck() - this safegaurds to autostop and traction flags to ensure the announcement of these challenges are only when in the correct challenge mode.

| Point Positions per RULES                 |
| ----------------------------------------- |
| 1 - Past station Box (Passing)            |
| // Have 2 traction markers here           |
| 2 - Autostop activation (Passing)         |
| 3 - Ready for Ride comfort (Stand still)  |
| 4 - Completing Ride comfort (Stand Still) |
| 5 - Haven on return (Passing)             |
| 6 - Ready for traction (Stand Still)      |
| 7 - Completion traction (Passing)         |
| 8 - Before Head Shunt (Stand Still)       |

There are 2 different types of announcements. Passing & Stopping.
HandleLocationAnnoucement() implements the decision of what location to send as SDO.

Upon detection of a passing marker: 
- Send the SDO to NODE 3 & 5 to announce with function SendPassing().

Upon detection of a stopping marker:
- HandleLocationAnnouncement() sets standStillFlag and always calls SendStandStill().
- SendStandStill() checks RPDO od_true_speed == 0 and sends SDO to NODE 3 & 5 to announce
- SendStandStill() also latchs standstillFlag to not send multiple SDO when stopped

The change in location counter via ReadSensor is though function ChangeLocation() which contains:
1. A challenge check with helper ChallengeCheck()
  - Sets flags for autostop and traction challenge modes 
2. A check of SENSOR_POLL_MS 
  - To make sure there is 'sufficent' gap between ReadSensor readings
3. Actually reading the sensor with ReadSensor
- When sensor returns HIGH iterate sensorConfirmCount
  - If sensorConfirmCount is above DETECTION_CONFIRM_COUNT and a LOC_ANN_COOLDOWN 
     - RETURN the variable the location counter based on challenge flags checks otherwise (+1)

The LOC_ANN_COOLDOWN is implemented to prevent **multiple** location updates on a **single** marker

## Node 7: Battery Logger

## Node 8: CANMREx Logger
