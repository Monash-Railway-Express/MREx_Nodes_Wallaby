#include <Adafruit_GFX.h>
#include <Adafruit_NeoMatrix.h>
#include <Adafruit_NeoPixel.h>
#include <map> 
#include <vector>

#define matrixDataWritePin 32


Adafruit_NeoMatrix matrix = Adafruit_NeoMatrix(32, 8, matrixDataWritePin,
  NEO_MATRIX_TOP     + NEO_MATRIX_LEFT +
  NEO_MATRIX_COLUMNS + NEO_MATRIX_ZIGZAG,
  NEO_GRB            + NEO_KHZ800);

const uint16_t colour = matrix.Color(128, 0, 128);

using namespace std;

vector<String> informationDisplay = {"1: MREx is commencing its challenge run",
                                    "2: MREx is about to commence the ride comfort challenge",
                                    "3: MREx has completed the ride comfort challenge",
                                    "4: MREx is passing the Haven on its return leg",
                                    "5: MREx is commencing the auto-stop challenge",
                                    "6: MREx is about to commence the traction challenge",
                                    "7: MREx has completed the traction challenge",
                                    "8: MREx has completed its challenge run"};

int buttonState = 0;
float delayCalc = 0;

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);

  matrix.begin();
  matrix.setTextWrap(false);
  matrix.setBrightness(10);
  matrix.setTextColor(colour);

}

int x    = matrix.width();
int currentMessageCount = 0;
String currentMessage;
int currentMessageLength;

void loop() {
  // put your main code here, to run repeatedly:
  matrix.fillScreen(0);
  matrix.setCursor(x, 0);

  currentMessage = informationDisplay[currentMessageCount];

  matrix.print(currentMessage);
  
  currentMessageLength = currentMessage.length() * 6;
  delayCalc = (5.0/(currentMessageLength+32)) * 1000;

  if(--x < -currentMessageLength) {
    x = matrix.width();    
    Serial.print("Message: ");
    // Serial.print(currentMessageCount + 1);
    // Serial.print(" Delay: ");
    // Serial.print(delayCalc);
    // Serial.print(" Time Elapse: ");
    // Serial.println((delayCalc*currentMessageLength)/1000);

    currentMessageCount = (currentMessageCount + 1) % informationDisplay.size();
  }

  matrix.show();
  delay(delayCalc-4);
}
