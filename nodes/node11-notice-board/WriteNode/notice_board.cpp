#include "notice_board.h"


using namespace std;

vector<String> informationDisplay = {"1: MREx is commencing its challenge run",
                                    "2: MREx is about to commence the ride comfort challenge",
                                    "3: MREx has completed the ride comfort challenge",
                                    "4: MREx is passing the Haven on its return leg",
                                    "5: MREx is commencing the auto-stop challenge",
                                    "6: MREx is about to commence the traction challenge",
                                    "7: MREx has completed the traction challenge",
                                    "8: MREx has completed its challenge run"};

// Defines matrix object
Adafruit_NeoMatrix matrix = Adafruit_NeoMatrix(matrixWidth, matrixHeight, matrixDataWritePin,
  NEO_MATRIX_TOP     + NEO_MATRIX_LEFT +
  NEO_MATRIX_COLUMNS + NEO_MATRIX_ZIGZAG,
  NEO_GRB            + NEO_KHZ800);

// Variable intialisation 
float delayCalc = 0;
int x = matrix.width();
int currentMessageCount = 0;
String currentMessage;
int currentMessageLength;
// Colours for the matrix, can be converted into an array
const uint16_t colour = matrix.Color(128, 0, 128);


void DisplayInit() {
    matrix.begin();
    matrix.setTextWrap(false);
    matrix.setBrightness(10);
    matrix.setTextColor(colour);
}

void DisplayMessage(int messageID) {
  currentMessage = informationDisplay[messageID - 1]; // Subtract 1, due to vector indexing

  // Calculates required values for the message
  currentMessageLength = currentMessage.length() * 6;
  delayCalc = (5.0/(currentMessageLength+32)) * 1000;

  for (int x = matrix.width(); x >= -currentMessageLength; x--) {
    matrix.fillScreen(0);
    matrix.setCursor(x, 0);

    matrix.print(currentMessage);

    matrix.show();
    delay(delayCalc-4);
  }
}

