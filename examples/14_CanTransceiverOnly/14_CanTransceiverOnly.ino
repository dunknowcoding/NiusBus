/*
  14 - Transceiver-only CAN boards

  Some CAN boards have no controller on them at all. An SN65HVD230, a TJA1050,
  an MCP2551 - these are just the physical layer, and they pair with an MCU that
  already has a CAN peripheral: ESP32, STM32, Teensy 4.x, Arduino Uno R4.

  There is no SPI and no register file, so there is nothing for a driver to do
  except one thing that catches almost everybody out: the mode pin.

  The mode pin
    Every one of these boards brings out a pin that decides whether the
    transmitter is even connected to the wire. It is labelled differently on
    each family and the polarity is not consistent:

      RS   SN65HVD230, MCP2551   a resistor to ground sets the slew rate;
                                 grounding it selects the fastest mode
      S    TJA1050, TJA1051      HIGH = silent, LOW = normal
      STB  ATA6560, TJA1042      HIGH = standby, LOW = normal
      EN   some isolated boards  HIGH = enabled

    Left floating, most of these sit in standby. The MCU's CAN peripheral
    reports no errors at all - it is transmitting happily into a disconnected
    transceiver - and nothing appears on the bus. Hours have been lost to this.

  CanTransceiver holds the pin at whatever "normal" means for that board, and
  standby() puts it back to sleep when you want the power saving.

  This sketch drives the pin and prints what it is doing. It compiles on any
  board. Sending actual frames needs your MCU's own CAN library - ESP32 TWAI,
  STM32 HAL FDCAN, FlexCAN_T4, Arduino_CAN on the Uno R4 - and the wiring notes
  below tell you where to connect it.

  Wiring an SN65HVD230 "CAN Board" / "VP230"
    Check your board before wiring: MOST of these bring out only four pins and
    do not expose RS at all. It is tied to ground through a fixed 10 k, the
    SMD part marked 103 next to the chip.

    Module   MCU
    -------  ---------------------------------------------------------
    3.3V     3.3 V   (this board is 3.3 V only - it is not 5 V tolerant)
    GND      GND
    TX       the MCU's CAN transmit pin   (straight through, not crossed:
    RX       the MCU's CAN receive pin     TX is the transceiver's D input)
    RS       only on the boards that have it - see below
    CANH/L   the bus, with 120 ohm at each end

    That fixed 10 k selects slope control at 15 V/us rather than high-speed
    mode, which costs propagation delay: 125/180 ns instead of 85/120 ns, and
    60 ns of pulse skew instead of 35. Fine to 500 kbit/s; at 1 Mbit/s it is
    18 % of a bit time and the first thing to suspect when a bus that works at
    500 k will not work at 1 M. Replace the 103 with a 0 ohm link for
    high-speed mode.

    With no RS pin there is nothing for CanTransceiver to drive, so on those
    boards you can delete it from this sketch entirely and just wire TX/RX to
    your MCU's CAN peripheral.

  Wiring a TJA1050 module
    Same idea, but VCC is 5 V and the pin is called S instead of RS. A 5 V
    TJA1050's receive output will damage a 3.3 V MCU - use a divider, or fit a
    TJA1051T/3 which has a separate VIO pin for exactly this.
*/

#include <NiusBus.h>

using namespace niusbus;

// The GPIO wired to RS, S, STB or EN.
static const uint8_t kModePin = A0;

// Pick the one that matches your board. Each picks the right polarity.
CanTransceiver transceiver = sn65hvd230(kModePin);
// CanTransceiver transceiver = tja1050(kModePin);
// CanTransceiver transceiver = ata6560(kModePin);
// CanTransceiver transceiver = mcp2551(kModePin);

static uint32_t last_toggle_ms = 0;
static bool sleeping = false;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  Serial.println(F("CAN transceiver mode control"));

  if (!transceiver.controllable()) {
    Serial.println(F("No mode pin configured. That is fine if the board's pin "
                     "is tied to the right level in hardware."));
  }

  // Do this before the MCU's CAN peripheral starts. A transceiver still in
  // standby swallows every frame without complaint.
  const Status status = transceiver.normal();
  Serial.print(F("normal mode -> "));
  Serial.println(toString(status));

  Serial.println();
  Serial.println(F("Now bring up your MCU's own CAN peripheral, for example:"));
#if defined(ARDUINO_ARCH_ESP32)
  Serial.println(F("  ESP32   : the TWAI driver, or the ESP32-Arduino CAN library"));
#elif defined(ARDUINO_ARCH_RENESAS) || defined(ARDUINO_ARCH_RENESAS_UNO)
  Serial.println(F("  Uno R4  : #include <Arduino_CAN.h> then CAN.begin(...)"));
#elif defined(TEENSYDUINO)
  Serial.println(F("  Teensy 4: FlexCAN_T4"));
#elif defined(ARDUINO_ARCH_STM32)
  Serial.println(F("  STM32   : the HAL's CAN or FDCAN peripheral"));
#else
  Serial.println(F("  This MCU has no CAN controller of its own. Use an "
                   "MCP2515 board and example 02 instead."));
#endif

  Serial.println();
  Serial.println(F("Cycling between normal and standby every five seconds so "
                   "you can watch the pin with a meter."));
}

void loop() {
  if (millis() - last_toggle_ms < 5000) return;
  last_toggle_ms = millis();

  sleeping = !sleeping;
  if (sleeping) {
    Serial.print(F("standby -> "));
    Serial.println(toString(transceiver.standby()));
  } else {
    Serial.print(F("normal  -> "));
    Serial.println(toString(transceiver.normal()));
  }
}
