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

}

void loop() {
  // put your main code here, to run repeatedly:

}
