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


  registerODEntry(OD_SERVICE_BRAKE_DC_INDEX, OD_SERVICE_BRAKE_DC_SUBINDEX, 0, sizeof(od_service_brake_dc), &od_service_brake_dc);
  registerODEntry(OD_ROBOT_SINGAL_INDEX, OD_ROBOT_SINGAL_SUBINDEX, 0, sizeof(od_robot_signal), &od_robot_signal);
  registerODEntry(OD_ROBOT_STATE_INDEX, OD_ROBOT_STATE_SUBINDEX, 2, sizeof(od_robot_state), &od_robot_state);

  





}

void loop() {
  // put your main code here, to run repeatedly:

}
