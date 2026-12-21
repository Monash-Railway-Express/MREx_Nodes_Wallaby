/**
 * @file WriteNode.ino
 * @brief Display Controller File
 *
 * @details
 * Display controller to communicate between the ESP32 and the LED matrix
 *
 * @author Aung Hpone Thant
 * @author Nhan Nguyen
 * @author Jonathan Clark
 * @author Bailea Hutchinson
 *
 * @date 20/12/2026
 *
 * @version 1.0.0
 *
 * @organisation MREX
 */

#include "notice_board.h"
#include <CAN_MREx.h>
#include "../../../../../shared/MREx.h"
//#include <notice_board_ip.h>

uint8_t od_location_counter;
uint8_t NODE_ID = WRITE_NOTICE_BOARD_ID;

void HandleDisplay();
void HandleLocation():

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);

  delay(1000);

  Serial.println("Hello from Notice Board Display (Node 12)");

  // Initialise CAN MREx
  InitCANMREx(TX_GPIO_NUM, RX_GPIO_NUM, NODE_ID);

  pinMode(NOTICE_BOARD_PIN_R, INPUT)
  pinMode(NOTICE_BOARD_PIN_W, OUTPUT)

  registerODEntry(OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, 0, sizeof(od_location_counter), &od_location_counter);

  xTaskCreatePinnedToCore(
    CAN_Task,
    "CAN Task",
    6144,
    &NODE_ID,
    3,
    NULL,
    0
  )

  pinMode(STATUS_LED, OUTPUT);
  pinMode(LOCTAION_LED, OUTPUT);

  // Sets up all values for the LED matrix
  DisplayInit();
}

void loop() {
  // put your main code here, to run repeatedly:
    //User Code begin loop() ----------------------------------------------------
  // --- Stopped mode (This is default starting point) ---
  if (nodeOperatingMode == 0x02){ 
    handleCAN(nodeID);
    digitalWrite(STATUS_LED, LOW);
    
  }

  // --- Pre operational state (This is where you can do checks and make sure that everything is okay) ---
  if (nodeOperatingMode == 0x80){ 
    handleCAN(nodeID);
    digitalWrite(STATUS_LED, LOW);
    
  }

  // --- Operational state (Normal operating mode) ---
  if (nodeOperatingMode == 0x01){ 
    handleCAN(nodeID); 
    digitalWrite(STATUS_LED, HIGH);
    //HandleLocation();
    if (od_location_counter == 1){
      digitalWrite(LOCATION_LED, HIGH);
    }
  }

}

void HandleDisplay() {
  switch (od_location_counter) {
    case LOC_ANN1_START:
      DisplayMessage(1);
      break;
    case LOC_ANN2_AUTOSTOP:
      DisplayMessage(2);
      break;
    case LOC_ANN3_COMFORT:
      DisplayMessage(3);
      break;
    case LOC_ANN4_COMFORT_END:
      DisplayMessage(4);
      break;
    case LOC_ANN5_HAVEN:
      DisplayMessage(5);
      break;
    case LOC_ANN6_TCN:
      DisplayMessage(6);
      break;
    case LOC_ANN7_TCN_END:
      DisplayMessage(7);
      break;
    case LOC_ANN8_END:
      DisplayMessage(8);
      break;
    default:
      break;
  }
}

void HandleLocation(){
  static uint8_t prevCounter = 0; //state variable used for tracking changes to the autostop counter

  //display require text every time location counter updates
  if(prevCounter != od_location_counter){
    prevCounter = od_location_counter;
    HandleDisplay();
    Serial.print("Displayed location");
    Serial.println(od_location_counter);
  }
}