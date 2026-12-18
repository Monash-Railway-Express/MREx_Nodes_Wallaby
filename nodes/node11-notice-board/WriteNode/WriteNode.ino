#include "notice_board.h"

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);

  matrix.begin();
  matrix.setTextWrap(false);
  matrix.setBrightness(10);
  matrix.setTextColor(colour);

}

void loop() {
  // put your main code here, to run repeatedly:
  DisplayMessage(1);
}
