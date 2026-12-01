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

There are 3 'mode operation fucntionalities':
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

| Input Variable | Brief Description | Node Communication |
| --- | --- | --- |
| od_regen_brake | The regenerative braking value from a variable pot input | a TPDO message |
| od_motor_command | The desired speed value from a variable pot input | a TPDO message |
| od_service_brake_dc | The apply/release of the parking (service) brake | a SDO to NODE 2 |
| od_direction_mode | The direction of travel (i.e Forward, Backward, Neutral) | a SDO to NODE 1 & 4 |
| od_challenge_mode | The desired challenge mode of the train | a SDO to NODE 1 & 6 |
| od_horn_toggle | Sound horn upon STATE change (press to sound) | a SDO to NODE 5 | 

The change of operation mode is a sendNMT message that is commmunicated to ALL connected nodes. This directly changes each nodes nodeOperatingMode. If communication to ANY node is UNSUCCESSFUL - an major EMCY is called.

### LCD Screen
The updateNextion function is handled after 'mode operation fucntionalities' has been completed.  

The LCD screen displays the following information to the train driver including ALL PREVIOUS controller input states (as listed above) as well as ADDITIONALLY the RPDO values of:

| Variable | Transmision NODE | Brief Description | 
| --- | --- | --- |
| od_true_speed | 1 | The actual speed of the train - not the requested | 
| od_tractive_effort | 1 | Value requaired from Technical Spec - Equation |
| od_current | 7 | Current through motor | 
| od_voltage | 7 | Voltage through motor | 
| od_soc | 7 | State of charge of batteries |
| od_power | 7 | Power through the motors | 
| od_recovered_energy | 7 | Energy recovered from regen braking | 

TEMPERATURE - IN PROGRESS

## Node 4: Lights

## Node 5: Audio

## Node 6: Lineside Marker Detection

## Node 7: Battery Logger 

## Node 8: CANMREx Logger



