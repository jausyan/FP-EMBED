// IR line array test (mode 2): shows which of the 5 sensors see the black line.  Serial monitor 115200.
// Move the array over the black line and the white floor. If it is inverted, flip IR_ACTIVE_HIGH in config.h.
// Adjust the potentiometer on each module until the LED switches cleanly between white and black.
#include <Arduino.h>
#include "config.h"

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 5; i++) pinMode(PIN_IR[i], INPUT);
}

void loop() {
  char s[6] = "-----";
  for (int i = 0; i < 5; i++)
    if ((digitalRead(PIN_IR[i]) == HIGH) == IR_ACTIVE_HIGH) s[i] = '#';
  Serial.printf("L [%s] R   (# = black line)\n", s);
  delay(100);
}
