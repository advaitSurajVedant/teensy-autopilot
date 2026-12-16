// Radio lab, radio only (no sensors). The same radio code runs inside the full
// test bench (tools/hw_tests/test_bench); see radio_lab.h there for details.
#include <Arduino.h>
#include "../../test_bench/src/radio_lab.h"

void setup() {
  Serial.begin(115200);
  rl::begin();
  Serial.println("#hello,radio_lab,1");
}

void loop() {
  static char line[128];
  static int n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line[n] = 0;
      n = 0;
      if (rl::handleLine(line)) continue;
      if (!strcmp(line, "hello")) Serial.println("#hello,radio_lab,1");
      else if (line[0]) Serial.printf("#error,unknown command: %s\n", line);
    } else if (n < (int)sizeof line - 1) {
      line[n++] = c;
    }
  }
  rl::poll();
}
