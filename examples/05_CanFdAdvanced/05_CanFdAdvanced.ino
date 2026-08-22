/*
  05 - CAN FD advanced: filters, classic mode, and precise error reporting

  Everything the MCP2518FD driver can do beyond sending a frame.

  Why this chip is better to debug than an MCP2515
    The MCP2515 knows only that something went wrong. The MCP2518FD records
    which protocol fault its engine saw - and separately for the arbitration
    phase and the faster data phase - so diagnostics() reports the real cause
    instead of an inference. It also counts the frames that went through
    cleanly, which is the best way to watch a bus that is slowly degrading:
    when error_free_messages stops keeping pace with frames_received, the bus
    is retrying even though nothing has failed outright yet.

  Hardware: an MCP2518FD board wired as in example 04.

  Serial commands
    c   restart in classic CAN 2.0 mode (the MCP2515 replacement case)
    d   restart in CAN FD mode, 500 kbps / 2 Mbps
    l   internal loopback - no traffic reaches the wire
    n   normal mode
    o   listen-only
    1   accept only 0x123
    a   accept everything
    m   install a mask: accept 0x120 through 0x12F
    s   send a classic 8-byte frame
    f   send a 64-byte CAN FD frame
    e   print the full diagnostics
    z   reset the counters

  Note on payload size
    The RAM slot per message is fixed when begin() runs. A frame longer than
    that slot is refused with NB_BUFFER_TOO_SMALL rather than truncated.
*/

#include <NiusBus.h>

using namespace niusbus;

Mcp2518fd can(/*cs_pin=*/9, /*int_pin=*/3, /*stby_pin=*/4);

// The number printed on the metal can. 40 MHz on almost every clone; a few
// are 20 MHz, and Microchip's own boards use 4 MHz through the internal PLL.
static const uint32_t kCrystalHz = 40000000;

static void report(const __FlashStringHelper* what, Status status) {
  Serial.print(what);
  Serial.print(F(" -> "));
  Serial.println(toString(status));
}

static void startClassic() {
  // begin(crystal_hz, bitrate_bps) - classic CAN 2.0, no FD frames at all.
  report(F("classic CAN 2.0 at 500 kbps"),
         can.begin(kCrystalHz, /*bitrate_bps=*/500000));
}

static void startCanFd() {
  // beginCanFd(crystal_hz, nominal_bps, data_bps)
  report(F("CAN FD 500k/2M"),
         can.beginCanFd(kCrystalHz, /*nominal_bps=*/500000,
                        /*data_bps=*/2000000));

  Serial.print(F("  CiNBTCFG 0x"));
  Serial.print(can.driver().timing().nbtcfg, HEX);
  Serial.print(F("  CiDBTCFG 0x"));
  Serial.print(can.driver().timing().dbtcfg, HEX);
  Serial.print(F("  CiTDC 0x"));
  Serial.println(can.driver().timing().tdc, HEX);
}

// The same configuration through the full struct, for the settings the short
// forms do not expose.
static void startCustom() {
  Mcp2518fdConfig config = canFdConfig(kCrystalHz, 500000, 2000000);
  config.mode = CAN_NORMAL;
  config.rx_fifo_depth = 8;      // messages held in the receive FIFO
  config.tx_queue_depth = 4;     // messages held in the transmit queue
  config.payload_bytes = 64;     // RAM slot per message
  config.retransmit = true;      // false gives one-shot behaviour
  report(F("custom CAN FD"), can.begin(config));
}

static void sendClassic() {
  const uint8_t payload[8] = {0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x11, 0x22, 0x33};
  // canFdClassicFrame(id, payload, size) - at most 8 bytes, no bit-rate
  // switch, and accepted by plain CAN 2.0 nodes on the same bus.
  const Status status = can.sendAndWait(
      canFdClassicFrame(/*id=*/0x123, payload, sizeof(payload)),
      /*timeout_ms=*/50);
  report(F("classic frame"), status);
  if (status != NB_OK) explainFailure();
}

static void sendCanFd() {
  uint8_t payload[64];
  for (uint8_t i = 0; i < sizeof(payload); ++i) payload[i] = i;
  const Status status = can.sendAndWait(
      canFdFrame(/*id=*/0x456, payload, sizeof(payload),
                 /*switch_bit_rate=*/true),
      /*timeout_ms=*/50);
  report(F("64-byte FD frame"), status);
  if (status != NB_OK) explainFailure();
}

// Status says the send failed. CanBusError says why, which is the half you can
// do something about.
void explainFailure() {
  CanDiagnostics diagnostics;
  if (can.driver().diagnostics(&diagnostics) != NB_OK) return;

  Serial.print(F("  bus fault: "));
  Serial.println(toString(diagnostics.last_error));

  switch (diagnostics.last_error) {
    case CAN_ERR_NO_ACK:
      Serial.println(F("  Nobody acknowledged. Alone on the bus, wrong bit "
                       "rate, no terminator, or CANH/CANL swapped."));
      break;
    case CAN_ERR_STUFF:
    case CAN_ERR_CRC:
      Serial.println(F("  Frames are arriving corrupted. Check the bit rate "
                       "on both ends and the terminators."));
      break;
    case CAN_ERR_BIT:
      Serial.println(F("  What came back off the wire is not what was driven. "
                       "Shorted pair, or two nodes at different rates."));
      break;
    case CAN_ERR_BUS_OFF:
      Serial.println(F("  The node took itself off the bus. Fix the wiring, "
                       "then restart with 'd'."));
      break;
    default:
      break;
  }
  can.abortPendingTransmissions();
}

static void printDiagnostics() {
  CanDiagnostics diagnostics;
  const Status status = can.driver().diagnostics(&diagnostics);
  if (status != NB_OK) {
    report(F("diagnostics"), status);
    return;
  }

  Serial.println(F("--- diagnostics ---"));
  Serial.print(F("  TEC / REC        : "));
  Serial.print(diagnostics.counters.transmit_errors);
  Serial.print(F(" / "));
  Serial.println(diagnostics.counters.receive_errors);

  Serial.print(F("  state            : "));
  if (diagnostics.counters.bus_off) {
    Serial.println(F("BUS OFF"));
  } else if (diagnostics.counters.error_passive) {
    Serial.println(F("error passive"));
  } else if (diagnostics.counters.error_warning) {
    Serial.println(F("warning"));
  } else {
    Serial.println(F("healthy"));
  }

  Serial.print(F("  frames tx / rx   : "));
  Serial.print(diagnostics.frames_sent);
  Serial.print(F(" / "));
  Serial.println(diagnostics.frames_received);

  Serial.print(F("  dropped / failed : "));
  Serial.print(diagnostics.frames_dropped);
  Serial.print(F(" / "));
  Serial.println(diagnostics.send_failures);

  // Only the MCP2518FD can report this; it reads 0 on an MCP2515.
  Serial.print(F("  error-free frames: "));
  Serial.println(diagnostics.error_free_messages);

  Serial.print(F("  send loss        : "));
  Serial.print(diagnostics.sendLossPermille());
  Serial.println(F(" / 1000"));

  Serial.print(F("  last fault       : "));
  Serial.println(toString(diagnostics.last_error));
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  Serial.println(F("MCP2518FD advanced. Commands: c d l n o 1 a m s f e z"));

  startCanFd();

  uint8_t family = 0, revision = 0;
  if (can.driver().deviceId(&family, &revision) == NB_OK) {
    Serial.print(F("device id 0x"));
    Serial.print(family, HEX);
    Serial.print(F(" revision "));
    Serial.println(revision);
  }
}

void loop() {
  while (Serial.available() > 0) {
    switch (Serial.read()) {
      case 'c': startClassic(); break;
      case 'd': startCanFd(); break;
      case 'k': startCustom(); break;
      case 'l': report(F("loopback"), can.setMode(CAN_LOOPBACK)); break;
      case 'n': report(F("normal"), can.setMode(CAN_NORMAL)); break;
      case 'o': report(F("listen-only"), can.setMode(CAN_LISTEN_ONLY)); break;
      case '1': report(F("accept only 0x123"), can.acceptOnly(0x123, false)); break;
      case 'a': report(F("accept everything"), can.acceptAll()); break;
      case 'm':
        // setFilter(index, id, mask, extended) - the same call as on the
        // MCP2515. A mask bit set means "this bit must match"; clear means
        // "don't care". 0x7F0 pins the top seven bits, so 0x120 to 0x12F pass.
        report(F("mask 0x7F0 on 0x120"),
               can.setFilter(/*index=*/0, /*id=*/0x120, /*mask=*/0x7F0,
                             /*extended=*/false));
        break;
      case 's': sendClassic(); break;
      case 'f': sendCanFd(); break;
      case 'e': printDiagnostics(); break;
      case 'z':
        can.driver().clearDiagnostics();
        Serial.println(F("counters reset"));
        break;
      default: break;
    }
  }

  while (can.available()) {
    CanFdFrame frame;
    if (can.receive(&frame) != NB_OK) break;
    Serial.print(F("rx 0x"));
    Serial.print(frame.id, HEX);
    Serial.print(frame.fd_format ? F(" FD ") : F(" classic "));
    Serial.print(frame.length);
    Serial.print(F(" bytes"));
    // ESI, receive only: the node that sent this is in trouble even though
    // the frame itself arrived intact.
    if (frame.error_state) Serial.print(F("  (sender is error-passive)"));
    Serial.println();
  }
}
