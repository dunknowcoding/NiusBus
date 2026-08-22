/*
  04 - CAN FD basics with an MCP2518FD board

  Sends a 32-byte CAN FD frame once a second and prints what arrives.

  Hardware
    An MCP2518FD (or MCP2517FD) breakout, usually paired with an ATA6560.

    Module   Arduino        Note
    -------  -------------  ------------------------------------------------
    VCC      3.3V or 5V     check the board; the controller itself is 3.3 V
    GND      GND
    CS       D9
    SO       MISO
    SI       MOSI
    SCK      SCK
    INT      D3             optional
    STBY     D4             MUST be LOW to transmit - pass it to the
                            constructor and this library holds it there
    H / L    the bus

  Almost every clone of this board runs a 40 MHz can. If yours is different,
  change the Mcp2518fdClock argument.

  Two bit rates, not one
    A CAN FD bus arbitrates at the nominal rate that every node agrees on, then
    - for frames with BRS set - switches to the faster data rate for the
    payload. 500 kbps / 2 Mbps is what most tools default to. Both ends have to
    match on both numbers.

  On RAM
    A CanFdFrame carries a 64-byte payload, so two of them plus the driver is a
    lot for an Uno. If you only move short frames, put this above the include:
        #define NIUSBUS_CANFD_MAX_PAYLOAD 16
*/

#include <NiusBus.h>

using namespace niusbus;

// Mcp2518fd(cs_pin, int_pin, stby_pin)
//   cs_pin    the pin wired to CS
//   int_pin   the pin wired to INT, or omit it
//   stby_pin  the pin wired to STBY, held LOW for you so the transceiver can
//             actually drive the bus
Mcp2518fd can(/*cs_pin=*/9, /*int_pin=*/3, /*stby_pin=*/4);

static uint32_t last_send_ms = 0;
static uint8_t counter = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  Serial.println(F("MCP2518FD CAN FD basics"));

  // beginCanFd(crystal_hz, nominal_bps, data_bps)
  //   crystal_hz   the number on the metal can: 40000000 on almost every clone
  //   nominal_bps  the rate every node arbitrates at
  //   data_bps     the faster rate used for the payload
  const Status status = can.beginCanFd(/*crystal_hz=*/40000000,
                                       /*nominal_bps=*/500000,
                                       /*data_bps=*/2000000);
  if (status != NB_OK) {
    Serial.print(F("begin failed: "));
    Serial.println(toString(status));
    if (status == NB_DEVICE_NOT_FOUND) {
      Serial.println(F("No answer from the controller. Check CS and the SO/SI "
                       "order, and that the board really is powered."));
    }
    if (status == NB_UNSUPPORTED) {
      Serial.println(F("That crystal cannot produce those two bit rates "
                       "exactly. Try 500000/2000000 on a 40 MHz can."));
    }
    for (;;) {
    }
  }

  uint8_t family = 0, revision = 0;
  if (can.driver().deviceId(&family, &revision) == NB_OK) {
    Serial.print(F("device id 0x"));
    Serial.print(family, HEX);
    Serial.print(F(" revision "));
    Serial.println(revision);
  }

  Serial.print(F("nominal "));
  Serial.print(can.driver().timing().actual_nominal_bps);
  Serial.print(F(" bps, data "));
  Serial.print(can.driver().timing().actual_data_bps);
  Serial.println(F(" bps"));
}

void loop() {
  if (millis() - last_send_ms >= 1000) {
    last_send_ms = millis();

    uint8_t payload[32];
    for (uint8_t i = 0; i < sizeof(payload); ++i) {
      payload[i] = static_cast<uint8_t>(counter + i);
    }
    ++counter;

    // fd() marks the frame as CAN FD and asks for the fast data phase.
    // canFdFrame(id, payload, size, switch_bit_rate)
    const CanFdFrame frame = canFdFrame(/*id=*/0x321, payload, sizeof(payload),
                                        /*switch_bit_rate=*/true);
    const Status status = can.driver().sendAndWait(frame);
    Serial.print(F("send 32 bytes -> "));
    Serial.println(toString(status));
    if (status != NB_OK) can.driver().abortPendingTransmissions();
  }

  while (can.available()) {
    CanFdFrame frame;
    if (can.receive(&frame) != NB_OK) break;

    Serial.print(F("rx 0x"));
    Serial.print(frame.id, HEX);
    Serial.print(frame.fd_format ? F(" [FD") : F(" [classic"));
    if (frame.bit_rate_switch) Serial.print(F(" BRS"));
    if (frame.error_state) Serial.print(F(" sender-error-passive"));
    Serial.print(F("] "));
    Serial.print(frame.length);
    Serial.print(F(" bytes:"));
    for (uint8_t i = 0; i < frame.length; ++i) {
      Serial.print(' ');
      if (frame.data[i] < 0x10) Serial.print('0');
      Serial.print(frame.data[i], HEX);
    }
    Serial.println();
  }
}
