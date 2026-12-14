/*
  02 - CAN basics with an MCP2515 board

  Sends one frame a second and prints everything that arrives.

  Hardware
    Example wiring for a verified 5 V MCP2515 breakout only.

    Module   Arduino Uno    Note
    -------  -------------  ------------------------------------------------
    VCC      5V             check supply and logic levels before wiring
    GND      GND
    CS       D10            any free digital pin
    SO       D12 (MISO)     SO is the module's output
    SI       D11 (MOSI)     SI is the module's input
    SCK      D13
    INT      D2             optional, but it saves a lot of SPI polling
    H / L    the bus        CANH to CANH, CANL to CANL

    The bus needs a 120 ohm resistor at each end, and no more than two. Most of
    these boards have one fitted already, selected by a jumper marked J1.

  Read the number printed on the metal can and pass it as the crystal. An
  8 MHz board told it has 16 MHz will run every bit rate at half speed and
  receive nothing at all.

  Try it with no other node on the bus and watch sendAndWait() report
  NB_TIMEOUT: with nobody to acknowledge a frame, that is exactly right.
  Example 03 shows how to confirm that from the error counters.

  If nothing works at all
    Example 15 runs a self-test that walks the bring-up chain and stops at the
    first thing that is wrong, naming the register and the value it should have
    held. That is usually faster than reading this sketch's output and
    guessing.
*/

#include <NiusBus.h>

using namespace niusbus;

// Mcp2515(cs_pin, int_pin)
//   cs_pin   the pin wired to the module's CS
//   int_pin  the pin wired to INT; omit it if you left INT unconnected
Mcp2515 can(/*cs_pin=*/10, /*int_pin=*/2);

// Match the oscillator marking. The Waveshare Pico-CAN-B schematic shows
// Y1 = 16 MHz. This changes timing only. Verify the carrier pinout separately.
#ifndef NIUSBUS_EXAMPLE_CAN_CLOCK_HZ
#define NIUSBUS_EXAMPLE_CAN_CLOCK_HZ 8000000UL
#endif
static const uint32_t kCrystalHz = NIUSBUS_EXAMPLE_CAN_CLOCK_HZ;
static const uint32_t kBitrateBps = 500000;   // every node must agree on this

static uint32_t last_send_ms = 0;
static uint8_t counter = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  Serial.println(F("MCP2515 CAN basics"));

  // begin(crystal_hz, bitrate_bps)
  const Status status = can.begin(kCrystalHz, kBitrateBps);
  if (status != NB_OK) {
    Serial.print(F("begin failed: "));
    Serial.println(toString(status));
    if (status == NB_DEVICE_NOT_FOUND) {
      Serial.println(F("The chip did not answer. Check CS, and check that SO "
                       "goes to MISO and SI to MOSI - not the other way round."));
    }
    if (status == NB_UNSUPPORTED) {
      Serial.println(F("That crystal cannot produce that bit rate."));
    }
    for (;;) {
    }
  }

  Serial.print(F("Ready at "));
  Serial.print(can.driver().timing().actual_bps);
  Serial.print(F(" bps, sample point "));
  Serial.print(can.driver().timing().sample_point_pct);
  Serial.println(F("%"));
}

void loop() {
  // --- transmit ---
  if (millis() - last_send_ms >= 1000) {
    last_send_ms = millis();

    const uint8_t payload[4] = {counter++, 0xAA, 0xBB, 0xCC};

    // canFrame(id, payload, size) builds an 11-bit data frame.
    // For a 29-bit identifier use canFrameExt(id, payload, size).
    const CanFrame frame = canFrame(/*id=*/0x123, payload, sizeof(payload));

    // sendAndWait(frame, timeout_ms) blocks until a node acknowledges.
    // send(frame) queues it and returns immediately instead.
    const Status status = can.sendAndWait(frame, /*timeout_ms=*/50);
    if (status == NB_OK) {
      Serial.println(F("sent 0x123"));
    } else {
      Serial.print(F("send failed: "));
      Serial.println(toString(status));
      // Nothing acknowledged the frame, so it is still queued. Drop it, or the
      // next one will sit behind it forever.
      can.abortPendingTransmissions();
    }
  }

  // --- receive ---
  while (can.available()) {
    CanFrame frame;
    if (can.receive(&frame) != NB_OK) break;

    Serial.print(F("rx id 0x"));
    Serial.print(frame.id, HEX);
    Serial.print(frame.extended ? F(" (29-bit)") : F(" (11-bit)"));
    if (frame.remote_request) {
      Serial.println(F(" remote request"));
      continue;
    }
    Serial.print(F("  data"));
    for (uint8_t i = 0; i < frame.length; ++i) {
      Serial.print(' ');
      if (frame.data[i] < 0x10) Serial.print('0');
      Serial.print(frame.data[i], HEX);
    }
    Serial.println();
  }
}
