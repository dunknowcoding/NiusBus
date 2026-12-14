/*
  03 - CAN error detection and diagnostics

  What to run when a CAN link does not work, or works but keeps losing frames.
  It reports the computed bit timing, watches the error counters, names the
  last protocol fault, and tracks how many frames were lost.

  There are two error vocabularies and they answer different questions:

    Status        what the CALL did.    NB_OK, NB_TIMEOUT, NB_DEVICE_NOT_FOUND
    CanBusError   what the BUS did.     CAN_ERR_NO_ACK, CAN_ERR_STUFF, ...

  A send that returns NB_TIMEOUT tells you the frame did not get out. The
  CanBusError alongside it tells you why, which is the part you can act on.

  Reading the output
    CAN_ERR_NO_ACK, TEC climbing to 128 and stopping
        Nothing is acknowledging. Either you are the only node on the bus, the
        bit rate is wrong, CANH and CANL are swapped, or the terminators are
        missing. This is by far the most common result.
    CAN_ERR_STUFF or CAN_ERR_CRC, REC climbing
        Frames are arriving but failing. Bit rate slightly off, or a noisy or
        unterminated bus.
    CAN_ERR_BIT
        What was read back off the wire differs from what was driven. A shorted
        pair, or two nodes transmitting at different rates.
    CAN_ERR_RX_OVERFLOW, frames_dropped climbing
        The bus is fine; the sketch is too slow to empty the buffers.
    CAN_ERR_BUS_OFF
        The node removed itself after 256 transmit errors. Fix the wiring, then
        press 'r'.
    Everything zero and nothing received
        The controller is not seeing edges at all. Check the transceiver supply
        and its mode pin.

  Hardware: an MCP2515 board wired as in example 02.

  Serial commands
    l   loopback - proves the controller and SPI without any bus at all
    n   normal
    o   listen-only - attach to a live bus without disturbing it
    f   accept only identifier 0x123
    a   accept everything
    r   recover from bus-off
    s   send a test frame
    z   reset the diagnostic counters
*/

#include <NiusBus.h>

using namespace niusbus;

Mcp2515 can(/*cs_pin=*/10, /*int_pin=*/2);

// Match the oscillator marking. The Waveshare Pico-CAN-B schematic shows
// Y1 = 16 MHz. This changes timing only. Verify the carrier pinout separately.
#ifndef NIUSBUS_EXAMPLE_CAN_CLOCK_HZ
#define NIUSBUS_EXAMPLE_CAN_CLOCK_HZ 8000000UL
#endif
static const uint32_t kCrystalHz = NIUSBUS_EXAMPLE_CAN_CLOCK_HZ;
static const uint32_t kBitrateBps = 500000;

static uint32_t last_report_ms = 0;

static void reportTiming() {
  const Mcp2515Timing& timing = can.driver().timing();
  Serial.println(F("--- bit timing ---"));
  Serial.print(F("  CNF1/2/3   : 0x"));
  Serial.print(timing.cnf1, HEX);
  Serial.print(F(" 0x"));
  Serial.print(timing.cnf2, HEX);
  Serial.print(F(" 0x"));
  Serial.println(timing.cnf3, HEX);
  Serial.print(F("  actual rate: "));
  Serial.print(timing.actual_bps);
  Serial.println(F(" bps"));
  Serial.print(F("  time quanta: "));
  Serial.println(timing.time_quanta);
  Serial.print(F("  sample at  : "));
  Serial.print(timing.sample_point_pct);
  Serial.println(F("%"));
}

// The whole point of the sketch: one call, everything you need to judge the
// health of the bus.
static void reportHealth() {
  CanDiagnostics diagnostics;
  const Status status = can.driver().diagnostics(&diagnostics);
  if (status != NB_OK) {
    Serial.print(F("could not read diagnostics: "));
    Serial.println(toString(status));
    return;
  }

  Serial.print(F("TEC "));
  Serial.print(diagnostics.counters.transmit_errors);
  Serial.print(F("  REC "));
  Serial.print(diagnostics.counters.receive_errors);

  if (diagnostics.counters.bus_off) {
    Serial.print(F("  BUS OFF"));
  } else if (diagnostics.counters.error_passive) {
    Serial.print(F("  error passive"));
  } else if (diagnostics.counters.error_warning) {
    Serial.print(F("  warning"));
  } else {
    Serial.print(F("  healthy"));
  }

  Serial.print(F("  |  tx "));
  Serial.print(diagnostics.frames_sent);
  Serial.print(F("  rx "));
  Serial.print(diagnostics.frames_received);
  Serial.print(F("  dropped "));
  Serial.print(diagnostics.frames_dropped);
  Serial.print(F("  failed "));
  Serial.print(diagnostics.send_failures);

  // Parts per thousand of attempted sends that were abandoned. A steady
  // non-zero figure means the bus is marginal even if nothing has gone
  // bus-off yet - exactly the failure that otherwise goes unnoticed.
  Serial.print(F("  loss "));
  Serial.print(diagnostics.sendLossPermille());
  Serial.print(F("/1000"));

  if (diagnostics.last_error != CAN_ERR_NONE) {
    Serial.print(F("  |  last fault: "));
    Serial.print(toString(diagnostics.last_error));
  }

  CanMode mode = CAN_NORMAL;
  if (can.driver().mode(&mode) == NB_OK) {
    Serial.print(F("  ("));
    Serial.print(toString(mode));
    Serial.print(')');
  }
  Serial.println();
}

static void sendTestFrame() {
  const uint8_t payload[8] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
  const Status status =
      can.sendAndWait(canFrame(/*id=*/0x123, payload, sizeof(payload)),
                      /*timeout_ms=*/100);

  Serial.print(F("send -> "));
  Serial.println(toString(status));

  if (status != NB_OK) {
    // Ask the bus, not just the call. NB_TIMEOUT on its own does not say
    // whether nobody answered or the wiring is wrong.
    CanDiagnostics diagnostics;
    if (can.driver().diagnostics(&diagnostics) == NB_OK) {
      Serial.print(F("  bus says: "));
      Serial.println(toString(diagnostics.last_error));
    }
    can.abortPendingTransmissions();
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  Serial.println(F("MCP2515 diagnostics. Commands: l n o f a r s z"));

  // Start in loopback so the sketch is useful even with nothing else attached:
  // if loopback works and the real bus does not, the fault is off the board.
  const Status status = can.begin(kCrystalHz, kBitrateBps, CAN_LOOPBACK);
  if (status != NB_OK) {
    Serial.print(F("begin failed: "));
    Serial.println(toString(status));
    for (;;) {
    }
  }

  Serial.print(F("Configured oscillator (Hz): "));
  Serial.println(kCrystalHz);
  reportTiming();
  Serial.println(F("Started in loopback: whatever you send comes straight back."));
}

void loop() {
  while (Serial.available() > 0) {
    switch (Serial.read()) {
      case 'l':
        Serial.print(F("loopback -> "));
        Serial.println(toString(can.setMode(CAN_LOOPBACK)));
        break;
      case 'n':
        Serial.print(F("normal -> "));
        Serial.println(toString(can.setMode(CAN_NORMAL)));
        break;
      case 'o':
        Serial.print(F("listen-only -> "));
        Serial.println(toString(can.setMode(CAN_LISTEN_ONLY)));
        break;
      case 'f':
        // acceptOnly(id, extended) - hardware drops everything else, so the
        // MCU never wakes for traffic it does not want.
        Serial.print(F("filter to 0x123 -> "));
        Serial.println(toString(can.acceptOnly(/*id=*/0x123, /*extended=*/false)));
        break;
      case 'a':
        Serial.print(F("accept everything -> "));
        Serial.println(toString(can.acceptAll()));
        break;
      case 'r':
        // Leaving and re-entering normal mode is what clears a bus-off state
        // once the wiring is fixed.
        can.setMode(CAN_CONFIG);
        Serial.print(F("recover -> "));
        Serial.println(toString(can.setMode(CAN_NORMAL)));
        can.driver().clearDiagnostics();
        break;
      case 's':
        sendTestFrame();
        break;
      case 'z':
        can.driver().clearDiagnostics();
        Serial.println(F("counters reset"));
        break;
      default:
        break;
    }
  }

  while (can.available()) {
    CanFrame frame;
    if (can.receive(&frame) != NB_OK) break;
    Serial.print(F("rx 0x"));
    Serial.print(frame.id, HEX);
    Serial.print(F(" len "));
    Serial.println(frame.length);
  }

  if (millis() - last_report_ms >= 2000) {
    last_report_ms = millis();
    reportHealth();
  }
}
