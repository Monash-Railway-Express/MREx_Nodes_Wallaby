/**
 * @file notice-board.ino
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
 * @date 18/12/2026
 *
 * @version 1.0.0
 *
 * @organisation MREX
 */

#include <CAN_MREx.h>
#include <NOTICE_BOARD.h>
#include "../../../shared/MREx.h"
#include <notice_board_ip.h>

uint8_t NODE_ID = NOTICE_BOARD_ID;

Notice_board notice_board

void setup() {
  
  Serial.begin(115200);

  delay(1000);

  Serial.println("Hello from Notice Board (Node 11)");

  InitCANMREx(TX_GPIO_NUM, RX_GPIO_NUM, NODE_ID);


  pinMode(NOTICE_BOARD_PIN_R, INPUT)
  pinMode(NOTICE_BOARD_PIN_W, OUTPUT)

  od_location_counter = 0 //hard code the location for testing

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
  pinMode(PREOP_LED, OUTPUT);
  digitalWrite(STATUS_LED, HIGH);

}

nodeOperatingMode == 0x02

void loop() {

  nodeOperatingMode == 0x02

  //User Code begin loop() ----------------------------------------------------
  // --- Stopped mode (This is default starting point) ---
  if (nodeOperatingMode == 0x02){ 
    handleCAN(nodeID);
    digitalWrite(STATUS_LED, LOW);
    digitalWrite(PREOP_LED, LOW);
  }

  // --- Pre operational state (This is where you can do checks and make sure that everything is okay) ---
  if (nodeOperatingMode == 0x80){ 
    handleCAN(nodeID);
    digitalWrite(STATUS_LED, LOW);
    digitalWrite(PREOP_LED, HIGH);
  }

  // --- Operational state (Normal operating mode) ---
  if (nodeOperatingMode == 0x01){ 
    handleCAN(nodeID);
    digitalWrite(STATUS_LED, HIGH);
    digitalWrite(PREOP_LED, LOW);

    ExecuteSDOWrite(NODE_ID, WRITE_NOTICE_BOARD_ID,  OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, sizeof(od_location_counter), &od_location_counter);
  }

  //User code end loop() --------------------------------------------------------
}
