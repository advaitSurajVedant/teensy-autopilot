// USB <-> UART bridge for flashing the XR1 Nanos through the Teensy.
//
// The PC talks to the Teensy's USB serial port:
//   at 9600 baud   -> command mode: "SEL 4" (XR1 on pins 16/17) or "SEL 1" (XR1 on
//                     pins 0/1) picks the UART, "PING" answers "BRIDGE <n>";
//   any other baud -> everything is passed straight through to the selected UART at
//                     that same baud (ELRS's flasher uses 115200, then 420000).
// Used by tools/hw_tests/elrs_loopback/flash_xr1s.py.

#include <Arduino.h>

const uint32_t COMMAND_BAUD = 9600;
HardwareSerialIMXRT *port = &Serial4;
int portNo = 4;
uint32_t portBaud = 0;
uint8_t rxMem[4096];
char cmd[32];
int cmdLen = 0;

void select(int n) {
  if (portBaud) port->end();
  portBaud = 0;
  port = (n == 1) ? &Serial1 : &Serial4;
  portNo = (n == 1) ? 1 : 4;
  port->addMemoryForRead(rxMem, sizeof rxMem);
}

void command(const char *c) {
  if (!strncmp(c, "SEL ", 4) && (c[4] == '1' || c[4] == '4')) {
    select(c[4] - '0');
    Serial.printf("OK SEL %d\n", portNo);
  } else if (!strcmp(c, "PING")) {
    Serial.printf("BRIDGE %d\n", portNo);
  } else {
    Serial.println("ERR commands: SEL 1, SEL 4, PING");
  }
}

void setup() {
  Serial.begin(115200);
  select(4);
  pinMode(13, OUTPUT);
}

void loop() {
  uint32_t hostBaud = Serial.baud();
  if (hostBaud == COMMAND_BAUD) {
    while (Serial.available()) {
      char ch = Serial.read();
      if (ch == '\n' || ch == '\r') {
        cmd[cmdLen] = 0;
        if (cmdLen) command(cmd);
        cmdLen = 0;
      } else if (cmdLen < (int)sizeof cmd - 1) {
        cmd[cmdLen++] = ch;
      }
    }
    return;
  }
  if (hostBaud != portBaud) {  // follow the PC's baud rate
    if (portBaud) port->end();
    port->begin(hostBaud);
    portBaud = hostBaud;
  }
  uint8_t buf[256];
  int n = Serial.available();
  if (n > 0) {
    n = Serial.readBytes((char *)buf, min(n, (int)sizeof buf));
    port->write(buf, n);
  }
  n = port->available();
  if (n > 0) {
    if (n > (int)sizeof buf) n = sizeof buf;
    for (int i = 0; i < n; i++) buf[i] = port->read();
    Serial.write(buf, n);
    digitalWriteFast(13, !digitalReadFast(13));
  }
}
