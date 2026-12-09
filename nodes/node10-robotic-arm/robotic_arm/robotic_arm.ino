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

  ConfigureTPDO(0, PDO_ROBOT_XYZ_COB_ID, 255, 100, 100);

  PdoMapEntry tpdoEntries[] = {
    {0x1060, 0x00, 8},  // Example: index 0x2000, subindex 1, 16 bits
    {0x1060, 0x01, 8},
    {0x1060, 0x02, 8}     // Example: index 0x2001, subindex 0, 8 bits
};

  MapTPDO(0, tpdoEntries, 3);



  






}

void loop() {
  // put your main code here, to run repeatedly:

}
