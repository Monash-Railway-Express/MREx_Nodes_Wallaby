#include "notice_board.h"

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
