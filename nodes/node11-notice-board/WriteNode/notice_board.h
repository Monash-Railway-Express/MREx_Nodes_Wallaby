/**
 * @file notice_board.h
 * @brief Header file for notice board nodes.
 *
 * @details
 * Pin definitions, constants, enums, and function prototypes
 * for the matrix displays.
 *
 * @author Jonathan Clark
 *
 * @date 18/12/2026
 *
 * @version 1.0.0
 *
 * @organisation MREX
 *
 * @see WriteNode.ino
 */

#ifndef NOTICE_BOARD_H
#define NOTICE_BOARD_H

// Libaries for LED matrix operation
#include <Adafruit_GFX.h>
#include <Adafruit_NeoMatrix.h>
#include <Adafruit_NeoPixel.h>
#include <vector>

 /*
location announcement counter values. 
Location announcement counter is incremented via SDO every time train passes a marker.
At these set values, the corresponding announcement will play
Note: 2 and 3 are skipped as these are the traction challenge markers passed over when challenge starts
*/
#define LOC_ANN1_START 1
#define LOC_ANN2_AUTOSTOP 4
#define LOC_ANN3_COMFORT 5
#define LOC_ANN4_COMFORT_END 6
#define LOC_ANN5_HAVEN 7
#define LOC_ANN6_TCN 8
#define LOC_ANN7_TCN_END 9
#define LOC_ANN8_END 10


#define matrixDataWritePin 32

#define matrixHeight 8
#define matrixWidth 32

// Function prototypes
void DisplayInit();  
void DisplayMessage(int messageID);

#define WRITE_NOTICE_BOARD_ID 12

#define TX_GPIO_NUM GPIO_NUM_8
#define RX_GPIO_NUM GPIO_NUM_9

#define NOTICE_BOARD_PIN_R GPIO_NUM_10
#define NOTICE_BOARD_PIN_W GPIO_NUM_11

#define STATUS_LED 5 
#define LOCATION_LED 4

#endif // NOTICE_BOARD_H