#include <CAN_MREx.h>
#include "ROBOTOIC_ARM.h"
#include "../../../shared/MREx.h"
#include <robot_arm_ip.h>

uint8_t NODE_ID = ROBOT_ARM_ID;

Robot robot;


void setup() {
  
  Serial.begin(115200);

  delay(1000); // wait to help connection


  Serial.println("Hello from Robotic Arm (Node 11)");


  InitCANMREx(TX_GPIO_NUM, RX_GPIO_NUM, NODE_ID);


  pinMode(ROBOT_ARM_PIN_R, INPUT);
  pinMode(ROBOT_ARM_PIN_W, OUTPUT);


  RegisterODEntry(OD_SERVICE_BRAKE_DC_INDEX, OD_SERVICE_BRAKE_DC_SUBINDEX, 0, sizeof(od_service_brake_dc), &od_service_brake_dc);
  RegisterODEntry(OD_ROBOT_SINGAL_INDEX, OD_ROBOT_SINGAL_SUBINDEX, 0, sizeof(od_robot_signal), &od_robot_signal);
  RegisterODEntry(OD_ROBOT_STATE_INDEX, OD_ROBOT_STATE_SUBINDEX, 2, sizeof(od_robot_state), &od_robot_state);


  RegisterODEntry(OD_ROBOT_X_INDX, OD_ROBOT_X_SUBINDEX, 2, sizeof(od_robot_x), &od_robot_x);
  RegisterODEntry(OD_ROBOT_Y_INDX, OD_ROBOT_Y_SUBINDEX, 2, sizeof(od_robot_y), &od_robot_y);
  RegisterODEntry(OD_ROBOT_Z_INDX, OD_ROBOT_Z_SUBINDEX, 2, sizeof(od_robot_z), &od_robot_z);

  ConfigureTPDO(0, PDO_ROBOT_XYZ_COB_ID, 255, 100, 100);

  PdoMapEntry tpdoEntries[] = {
    {0x1060, 0x00, 8},  // Example: index 0x2000, subindex 1, 16 bits
    {0x1060, 0x01, 8},
    {0x1060, 0x02, 8}     // Example: index 0x2001, subindex 0, 8 bits
  };

  MapTPDO(0, tpdoEntries, 3);

  xTaskCreatePinnedToCore(
    CAN_Task,
    "CAN Task",
    6144,
    &NODE_ID,
    3,
    NULL,
    0
  )


  robot = robot_arm_ip.SetupRobot(ROBOT_ARM_PIN_R, ROBOT_ARM_PIN_W);

  od_robot_state = ROBOT_WAITING;

}  

void loop() {
  OperatingMode mode = static_cast<OperatingMode>(nodeOperatingMode); // Uses nodeOperatingMode to decode what operating mode we're in

  switch (mode) {
    case MODE_STOPPED:
      StoppedMode();
      break;


    case MODE_PREOP:
      PreOpMode();
      break;


    case MODE_OPERATIONAL:
      OperationalMode();
      break;


    default:
      StoppedMode(); // fail-safe
      break;
  }
}


StoppedMode(){
  od_robot_state = ROBOT_WAITING;
  if (!robot.isRetracted){
    robot.Retract();
  }
}



PreOpMode(){

  if ((od_robot_state == ROBOT_WAITING) && od_robot_signal){
    if (od_service_brake_dc != APPLIED){
      sendEMCY(EMCY_PRIORITY_MINOR, NODE_ID, 0x606)
    }
    else{
      od_robot_state = ROBOT_CALIBRATING;
      robot.Callibrate();
    }
  }

  if (robot.isCalibrated && (od_robot_state == ROBOT_CALIBRATING)){
    od_robot_state = ROBOT_WAITING;
    robot.Retract();
  }

}

OperatingMode(){
  od_robot_x = robot.GetX();
  od_robot_y = robot.GetY();
  od_robot_z = robot.GetZ();


  if ((od_robot_state == ROBOT_WAITING) && od_robot_signal){
    if (od_service_brake_dc != APPLIED){
      sendEMCY(EMCY_PRIORITY_MINOR, NODE_ID, 0x606)
    }
    else{
      od_robot_state = ROBOT_CLEARING;
      robot.ClearObstacle();
    }
  }

  if (robot.isObstacleCleared && (od_robot_state == ROBOT_CLEARING)){
    od_robot_state = ROBOT_DANCING;
    robot.Dance();
  }

  if (robot.FinishedDance && (od_robot_state == ROBOT_DANCING))}{
    robot.ResetObstacleDetection();
    robot.Retract();
    od_robot_state == ROBOT_WAITING;
  }


}