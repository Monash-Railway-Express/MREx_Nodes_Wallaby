#include <CAN_MREx.h>
#include <NOTICE_BOARD.h>
#include "../../../shared/MREx.h"
#include <notice_board_ip.h>

uint8_t NODE_ID = NOTICE_BOARD_ID;

Notice_board notice_board

void setup() {
  
  Serial.begin(115200);

  delay(1000);

  Serial.println("Hello from Notice Board (Node 10)");

  InitCANMREx(TX_GPIO_NUM, RX_GPIO_NUM, NODE_ID);


  pinMode(NOTICE_BOARD_PIN_R, INPUT)
  pinMode(NOTICE_BOARD_PIN_W, OUTPUT)

//already created:
  registerODEntry(OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, 0, sizeof(od_location_counter), &od_location_counter); //location 

  xTaskCreatePinnedToCore(
    CAN_Task,
    "CAN Task",
    6144,
    &NODE_ID,
    3,
    NULL,
    0
  )


}

void loop() {
  //User Code begin loop() ----------------------------------------------------
  // --- Stopped mode (This is default starting point) ---
  if (nodeOperatingMode == 0x02){ 
    handleCAN(nodeID);
  }

  // --- Pre operational state (This is where you can do checks and make sure that everything is okay) ---
  if (nodeOperatingMode == 0x80){ 
    handleCAN(nodeID);
  }

  // --- Operational state (Normal operating mode) ---
  if (nodeOperatingMode == 0x01){ 
    handleCAN(nodeID);

    ExecuteSDOWrite(NODE_ID, AUDIO_ID,  OD_LOCATION_COUNTER_INDEX, OD_LOCATION_COUNTER_SUBINDEX, sizeof(od_location_counter), &od_location_counter);
  }

  //User code end loop() --------------------------------------------------------
}
