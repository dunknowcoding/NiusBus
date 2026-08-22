/*
  06 - RS-485 send and receive

  The sketch to run before you try Modbus. It proves the transceiver, the
  direction control and the wiring, with nothing else in the way.

  Hardware
    A MAX485 breakout (silkscreen: RO RE DE DI), or any of the 3.3 V
    equivalents - MAX3485, SP3485.

    Module   Arduino Mega/Leonardo   Note
    -------  ----------------------  -------------------------------------
    VCC      5V                      MAX485 is 5 V; MAX3485/SP3485 are 3.3 V
    GND      GND
    RO       RX1 (Serial1 receive)   the module's output
    DI       TX1 (Serial1 transmit)  the module's input
    DE       D3                      driver enable, active HIGH
    RE       D2                      receiver enable, active LOW
    A / B    the bus                 A to A, B to B - never crossed

    120 ohm across A and B at each end of the run, and only at the ends.

    Short of pins? Solder RE to DE and use the single-pin constructor. Short of
    serial ports? Use an XY-017 style automatic board and the no-pin
    constructor - but not with SoftwareSerial above 19200 baud.

  On an Uno there is no second hardware UART, so this sketch uses
  SoftwareSerial. It works to 38400 baud at a pinch; anything faster wants a
  Mega, a Leonardo or an ESP32.

  Two boards running this sketch will talk to each other: type into the serial
  monitor of one and the text appears on the other.

  Two things the driver does for you that are easy to get wrong by hand

    Echo suppression. A board with no RE pin cannot mute its own receiver, so
    every byte you transmit comes straight back. Left in place it becomes the
    "reply" to the request that produced it. rs485AutoDirection() turns
    suppression on for exactly that reason; boards with a real RE pin do not
    need it and do not get it.

    The inter-frame gap. Modbus RTU delimits frames by silence, so a new one
    may not start until the line has been quiet for 3.5 character times. The
    driver enforces that between transmissions, which is why two frames sent
    back to back are not actually back to back on the wire.

  Both are fields on Rs485Wiring if you need to turn them off.
*/

#include <NiusBus.h>

using namespace niusbus;

static const uint32_t kBaud = 9600;
static const uint8_t kDriverEnablePin = 3;   // silkscreen DE
static const uint8_t kReceiverEnablePin = 2; // silkscreen RE

#if defined(ARDUINO_ARCH_AVR) && !defined(HAVE_HWSERIAL1)
#include <SoftwareSerial.h>
SoftwareSerial rs485Serial(/*rx=*/8, /*tx=*/9);
#define RS485_STREAM rs485Serial
#define RS485_BEGIN() rs485Serial.begin(kBaud)
#else
#define RS485_STREAM Serial1
#define RS485_BEGIN() Serial1.begin(kBaud)
#endif

// Rs485(stream, baud, de_pin, re_pin)
//   stream   the UART, which you open yourself below
//   baud     the same rate again, so the driver can work out the line
//            turnaround and the end-of-frame gap
//   de_pin   the pin wired to DE, driver enable, active HIGH
//   re_pin   the pin wired to RE, receiver enable, active LOW
//
// For a board with RE jumpered to DE, drop the last argument. For an automatic
// board such as the XY-017, drop both.
Rs485 bus(RS485_STREAM, kBaud, /*de_pin=*/kDriverEnablePin,
          /*re_pin=*/kReceiverEnablePin);

static char line[64];
static size_t line_length = 0;
static uint32_t last_beacon_ms = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  RS485_BEGIN();
  const Status status = bus.begin();
  if (status != NB_OK) {
    Serial.print(F("RS-485 setup failed: "));
    Serial.println(toString(status));
    for (;;) {
    }
  }

  Serial.println(F("RS-485 loopback. Type a line and press enter to send it."));
  Serial.print(F("Character time "));
  Serial.print(bus.driver().port().charTimeUs());
  Serial.print(F(" us, end-of-frame gap "));
  Serial.print(bus.driver().port().frameGapUs());
  Serial.println(F(" us"));

  // These two numbers are derived from the baud rate you passed to the
  // constructor. If they look wrong, that argument does not match the one
  // given to begin() on the stream - and every frame boundary will be wrong.

  // The self-test checks the wiring description and watches the line for a
  // node that is stuck transmitting, which otherwise looks exactly like a peer
  // that never answers.
  SelfTestResult result;
  bus.selfTest(&result, /*listen_ms=*/100);
  printSelfTest(Serial, result);
}

void loop() {
  // --- anything typed into the serial monitor goes out on the bus ---
  while (Serial.available() > 0) {
    const char value = static_cast<char>(Serial.read());
    if (value == '\n' || value == '\r') {
      if (line_length == 0) continue;
      const Status status =
          bus.transmit(reinterpret_cast<const uint8_t*>(line), line_length);
      Serial.print(F("tx \""));
      Serial.write(reinterpret_cast<const uint8_t*>(line), line_length);
      Serial.print(F("\" -> "));
      Serial.println(toString(status));
      line_length = 0;
    } else if (line_length < sizeof(line)) {
      line[line_length++] = value;
    }
  }

  // --- a beacon every three seconds, so two boards chat unattended ---
  if (millis() - last_beacon_ms >= 3000) {
    last_beacon_ms = millis();
    const char* beacon = "ping";
    bus.transmit(reinterpret_cast<const uint8_t*>(beacon), 4);
  }

  // --- anything on the bus gets printed ---
  uint8_t buffer[64];
  size_t received = 0;
  // A short timeout keeps loop() responsive; receive() still waits for the
  // whole frame once the first byte turns up.
  const Status status = bus.receive(buffer, sizeof(buffer), &received, 20);
  if ((status == NB_OK) && received != 0) {
    Serial.print(F("rx "));
    Serial.print(received);
    Serial.print(F(" bytes: \""));
    Serial.write(buffer, received);
    Serial.println('"');
  }
}
