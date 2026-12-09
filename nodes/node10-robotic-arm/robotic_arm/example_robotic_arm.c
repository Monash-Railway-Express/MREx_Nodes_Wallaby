#include <CAN_MREx.h>
#include <ROBOTIC_ARM.h>
#include "../../../shared/MREx.h"
#include <robot_arm_ip.h>

uint8_t NODE_ID = ROBOT_ARM_ID;

Robot robot;

void setup() {
  
  // Baudrate 
  Serial.begin(115200);
  
  delay(1000); // wait to help connection

  // Hello World!
  Serial.println("Robotic Arm node started (Node 11)");

  // Innitialise CANMREx
  initCANMREX(TX_GPIO_NUM, RX_GPIO_NUM, NODE_ID);

  pinMode(ROBOT_ARM_READ_PIN, INPUT);
  pinMode(ROBOT_ARM_WRITE_PIN, OUTPUT);

  
  // register od entries
  registerODEntry(OD_ROBOT_SIGNAL_INDEX,      OD_ROBOT_SIGNAL_SUBINDEX,     0, sizeof(od_robot_operate_signal), &od_robot_operate_signal); // od robot operate signal
  registerODEntry(OD_SERVICE_BRAKE_DC_INDEX,  OD_SERVICE_BRAKE_DC_SUBINDEX, 0, sizeof(od_service_brake_dc),     &od_service_brake_dc); // service brake
  registerODEntry(OD_ROBOT_STATE_INDEX,       OD_ROBOT_STATE_SUBINDEX,      2, sizeof(od_robot_state),          &od_robot_state); // robot state

  configureTPDO(0, PDO_ROBOT_XYZ__COB_ID, 255, 100, 100);
  mapTPDO(0, PDO_ROBOT_XYZ_MAP, PDO_ROBOT_XYZ_COUNT);

  // Pin the CANMREx Communication to the other CORE
  // DON'T TOUCH, DON'T WORRY
  xTaskCreatePinnedToCore(
      CAN_Task,
      "CAN Task",
      6144,
      &NODE_ID,
      3,
      NULL,
      0
  );

  robot = robot_arm_ip.SetupRobot(ROBOT_ARM_READ_PIN, ROBOT_ARM_WRITE_PIN);
  
  od_robot_state = ROBOT_STATE_WAITING;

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


void StoppedMode(){

  od_robot_state = ROBOT_STATE_WAITING;
  
  if (!robot.isRetracted){
    robot.Retract();
  }

}

void PreOpMode(){

  if (od_robot_state == ROBOT_STATE_WAITING && od_robot_operate_signal){
    if (od_service_brake_dc != APPLIED){
      sendEMCY(EMCY_PRIORITY_MINOR, NODE_ID, 0x00F02);
      robot.Retract();
      od_robot_state = ROBOT_STATE_WAITING;
    }
    else{
      robot.Callibrate()
      od_robot_state = ROBOT_STATE_CALLIBRATING;
    }
  }

  if ((od_robot_state == ROBOT_STATE_CALLIBRATING) && od_service_brake_dc != APPLIED)}{
    sendEMCY(1, NODE_ID, 0x00F02);
    robot.Retract();
    od_robot_state = ROBOT_STATE_WAITING;
  }

  if (robot.isCallibrated && (od_robot_state == ROBOT_STATE_CALLIBRATING)){
    robot.Retract();
    od_robot_state = ROBOT_STATE_WAITING;
  }

}


void OperatingMode(){

  od_robot_x = robot.getX();
  od_robot_y = robot.getY();
  od_robot_z = robot.getZ();

  if (od_robot_state == ROBOT_STATE_WAITING && od_robot_operate_signal){
    if (od_service_brake_dc != APPLIED){
      sendEMCY(1, NODE_ID, 0x00F03);
      robot.Retract();
      od_robot_state = ROBOT_STATE_WAITING;
    }
    else{ 
      robot.ClearObstacle();
      od_robot_state = ROBOT_STATE_CLEARING; 
    }
  }

  if ((od_robot_state == ROBOT_STATE_CLEARING) && od_service_brake_dc != APPLIED)}{
    sendEMCY(1, NODE_ID, 0x00F03);
    robot.Retract();
  }

  if (robot.isClearingFinished && (od_robot_state == ROBOT_STATE_CLEARING)){
    od_robot_state = ROBOT_STATE_DANCING; 
    robot.Dance() 
  }

  if (robot.isDanceFinished && (od_robot_state == ROBOT_STATE_DANCING)){
    robot.ResetObstacle()
    robot.Retract()
    od_robot_state = ROBOT_STATE_WAITING; 
  }

}

/*=========================================================================================*/

#ifndef ROBOTIC_ARM_H
#define ROBOTIC_ARM_H

#define ROBOT_ARM_ID 11

#define TX_GPIO_NUM GPIO_NUM_8 //18
#define RX_GPIO_NUM GPIO_NUM_7 //19


#define ROBOT_ARM_WRITE_PIN GPIO_NUM_9  // The singular pin that connects the robots arms
#define ROBOT_ARM_READ_PIN GPIO_NUM_10  // The singular pin that connects the robots arms

#define ROBOT_STATE_WAITING 0 
#define ROBOT_STATE_CALLIBRATING 1
#define ROBOT_STATE_CLEARING 2
#define ROBOT_STATE_DANCING 3


uint8_t od_robot_signal = 0;
#define OD_ROBOT_SIGNAL_INDEX      0x6066
#define OD_ROBOT_SIGNAL_SUBINDEX   0x0000

uint8_t od_robot_state = ROBOT_STATE_WAITING;
#define OD_ROBOT_STATE_INDEX       0x1080
#define OD_ROBOT_STATE_SUBINDEX    0x0000



uint8_t od_robot_x = 0;
uint8_t od_robot_x = 0;
uint8_t od_robot_x = 0;
#define OD_ROBOT_XYZ_INDEX 0x1081
#define OD_ROBOT_X_SUBINDEX 0x00
#define OD_ROBOT_Y_SUBINDEX 0x01
#define OD_ROBOT_Z_SUBINDEX 0x02

#define PDO_ROBOT_XYZ__COB_ID 0x180 + ROBOT_ARM_ID
PdoMapEntry PDO_ROBOT_XYZ_MAP[] = {
    {OD_ROBOT_XYZ_INDEX, OD_ROBOT_X_SUBINDEX, 8*sizeof(od_robot_x)},
    {OD_ROBOT_XYZ_INDEX, OD_ROBOT_Y_SUBINDEX, 8*sizeof(od_robot_y)}
    {OD_ROBOT_XYZ_INDEX, OD_ROBOT_Z_SUBINDEX, 8*sizeof(od_robot_z)}
};
#define PDO_ROBOT_XYZ_COUNT 3



#endif // ROBOTIC_ARM_H