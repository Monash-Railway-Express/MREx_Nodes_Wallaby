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
 *
 * @date 18/12/2026
 *
 * @version 1.0.0
 *
 * @organisation MREX
 */

#include "notice_board.h"

uint8_t od_location_counter;

void HandleDisplay();
void HandleLocation():

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);

  // Sets up all values for the LED matrix
  DisplayInit();
}

void loop() {
  // put your main code here, to run repeatedly:
  HandleDisplay();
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


  //play sound every time location counter updates
  if(prevCounter != od_location_counter){
    prevCounter = od_location_counter;
    myDFPlayer.play(locationAnnounceSoundMap[od_location_counter]);  //retrieves the appropriate track number from the map. 
    Serial.print("Played location");
    Serial.println(od_location_counter);
  }
}