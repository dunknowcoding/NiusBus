// niusbus/Mcp2515.h - Microchip MCP2515 stand-alone CAN controller over SPI.
//
// Match the oscillator marking to crystal_hz. An 8 MHz board configured for
// 16 MHz runs at half the intended bit rate, and the reverse runs at double.
// Check supply and logic levels against the specific carrier schematic.
//
// SO is the module's output -> wire it to the MCU's MISO.
// SI is the module's input  -> wire it to the MCU's MOSI.

#ifndef NIUSBUS_MCP2515_H
#define NIUSBUS_MCP2515_H

#include "Can.h"

namespace niusbus {

// --- Bit timing -------------------------------------------------------------

struct Mcp2515Timing {
  uint8_t cnf1;
  uint8_t cnf2;
  uint8_t cnf3;

  // Filled in by the solver so a sketch can print what it actually got.
  uint32_t actual_bps;
  uint8_t time_quanta;       // total TQ in one bit
  uint8_t sample_point_pct;

  Mcp2515Timing()
      : cnf1(0), cnf2(0), cnf3(0), actual_bps(0), time_quanta(0),
        sample_point_pct(0) {}
};

// Computes CNF1/CNF2/CNF3 for any crystal and bit rate rather than looking them
// up in a fixed table, so 33.3 kbps J1939 buses and 20 MHz cans work too.
//
// `sample_point_pct` is where in the bit the controller samples. 75 % suits
// almost everything; CANopen and J1939 profiles sometimes ask for 87 %.
// Returns NB_UNSUPPORTED if no register combination lands within 0.5 % of the
// requested rate.
inline Status solveMcp2515Timing(uint32_t crystal_hz,
                                 uint32_t bits_per_second,
                                 Mcp2515Timing* out,
                                 uint8_t sample_point_pct = 75) {
  if (out == 0 || bits_per_second == 0 || crystal_hz == 0) return NB_INVALID_ARGUMENT;
  if (sample_point_pct < 50 || sample_point_pct > 90) return NB_INVALID_ARGUMENT;

  // MCP2515 is a classic CAN controller (DS20001801J, sections 5 and 13).
  // Table 13-2 allows FOSC above 25 MHz only at VDD = 4.5..5.5 V.
  if (bits_per_second > 1000000ul || crystal_hz < 1000000ul ||
      crystal_hz > 40000000ul) return NB_UNSUPPORTED;
  const uint32_t fosc = crystal_hz;
  uint32_t best_error = 0xFFFFFFFFul;
  Mcp2515Timing best;

  // Larger TQ counts resynchronise more finely, so walk down from the top and
  // only replace a candidate when the new one is strictly more accurate.
  for (uint8_t ntq = 25; ntq >= 5; --ntq) {
    const uint32_t divisor = 2ul * ntq * bits_per_second;

    uint32_t brp = (fosc + (divisor / 2ul)) / divisor;   // rounded BRP+1
    if (brp < 1ul) brp = 1ul;
    if (brp > 64ul) continue;

    const uint32_t divider = 2ul * brp * ntq;
    if (fosc > 1000000ul * divider) continue;
    // Compare before truncating actual_bps. The largest product is
    // 1,000,000 * 2 * 64 * 25 and fits even on 32-bit Arduino targets.
    const uint32_t target = bits_per_second * divider;
    const uint32_t delta = fosc > target ? fosc - target : target - fosc;
    if (delta > target / 200ul) continue;
    const uint32_t error = delta / divider;
    if (error >= best_error) continue;
    const uint32_t actual = fosc / divider;

    // DS20001801J 5.5: PropSeg + PS1 >= PS2, PS2 > SJW. The information
    // processing time requires at least 2 TQ after the sample. PropSeg and
    // PS1 each occupy 1..8 TQ. Clamp the requested sample to that window.
    const uint8_t min_ps2 = ntq > 19u ? ntq - 17u : 2u;
    const uint8_t max_ps2 = ntq > 17u ? 8u : (ntq - 1u) / 2u;
    uint8_t ps2 = static_cast<uint8_t>((ntq * (100u - sample_point_pct) + 50u) / 100u);
    if (ps2 < min_ps2) ps2 = min_ps2;
    if (ps2 > max_ps2) ps2 = max_ps2;
    const uint8_t remaining = ntq - 1u - ps2;
    const uint8_t ps1 = remaining / 2u;
    const uint8_t prop = remaining - ps1;
    const uint8_t sjw = ps2 > 4u ? 4u : ps2 - 1u;

    best.cnf1 = static_cast<uint8_t>(((sjw - 1u) << 6) | ((brp - 1ul) & 0x3Fu));
    best.cnf2 = static_cast<uint8_t>(0x80u |               // PS2 length from CNF3
                                     ((ps1 - 1u) << 3) |
                                     ((prop - 1u) & 0x07u));
    best.cnf3 = static_cast<uint8_t>((ps2 - 1u) & 0x07u);
    best.actual_bps = actual;
    best.time_quanta = ntq;
    best.sample_point_pct = static_cast<uint8_t>(((1u + prop + ps1) * 100u) / ntq);
    best_error = error;
  }

  if (best_error == 0xFFFFFFFFul) return NB_UNSUPPORTED;
  *out = best;
  return NB_OK;
}

// --- Wiring -----------------------------------------------------------------

struct Mcp2515Bus {
  SpiBus spi;
  DigitalOut chip_select;    // silkscreen CS
  DigitalIn interrupt_pin;   // silkscreen INT - optional, active LOW
  Clock clock;

  bool valid() const { return spi.valid() && chip_select.valid() && clock.valid(); }
};

// Everything begin() can be told, for the cases the two-argument form does not
// cover. The defaults match the two-argument form.
struct Mcp2515Config {
  uint32_t crystal_hz;       // the number on the can: 8000000, 16000000, 20000000
  uint32_t bitrate_bps;      // 125000, 250000, 500000, 1000000, 33333, ...
  CanMode mode;              // CAN_NORMAL, CAN_LISTEN_ONLY, CAN_LOOPBACK
  uint8_t sample_point_pct;  // where in the bit to sample; 75 suits almost all
  bool one_shot;             // never retransmit - for a bus with no other node
  bool rollover;             // let RXB0 spill into RXB1 (BUKT); on by default

  Mcp2515Config()
      : crystal_hz(8000000ul), bitrate_bps(500000ul), mode(CAN_NORMAL),
        sample_point_pct(75), one_shot(false), rollover(true) {}
};

// --- Driver -----------------------------------------------------------------

class Mcp2515Driver : public CanDriver {
 public:
  explicit Mcp2515Driver(const Mcp2515Bus& bus)
      : bus_(bus), pending_buffer_(0), rx1_older_(false) {}

  // -- Bring-up --------------------------------------------------------------

  // Resets the chip, proves it is really there, programs the bit timing and
  // leaves it in `config.mode`.
  Status begin(const Mcp2515Config& config) {
    if (!bus_.valid()) return NB_INVALID_ARGUMENT;

    Mcp2515Timing candidate;
    Status status = solveMcp2515Timing(config.crystal_hz, config.bitrate_bps,
                                       &candidate, config.sample_point_pct);
    if (status != NB_OK) return status;

    status = reset();
    if (status != NB_OK) return status;

    // After a reset the chip must report configuration mode. A dead SPI link
    // reads back all-zeroes or all-ones, which this catches immediately.
    uint8_t canstat = 0;
    status = readRegister(kRegCanStat, &canstat);
    if (status != NB_OK) return status;
    if ((canstat & kModeMask) != 0x80u) return NB_DEVICE_NOT_FOUND;

    status = chain(status, writeRegister(kRegCnf1, candidate.cnf1));
    status = chain(status, writeRegister(kRegCnf2, candidate.cnf2));
    status = chain(status, writeRegister(kRegCnf3, candidate.cnf3));
    if (status != NB_OK) return status;

    // Accept everything until the sketch installs filters.
    const uint8_t rxb0 = static_cast<uint8_t>(0x60u | (config.rollover ? 0x04u : 0x00u));
    status = chain(status, writeRegister(kRegRxB0Ctrl, rxb0));
    status = chain(status, writeRegister(kRegRxB1Ctrl, 0x60u));
    status = chain(status, writeRegister(kRegCanIntE, 0x00u));
    status = chain(status, writeRegister(kRegCanIntF, 0x00u));
    if (status != NB_OK) return status;

    if (config.one_shot) {
      status = setOneShot(true);
      if (status != NB_OK) return status;
    }

    status = setMode(config.mode);
    if (status == NB_OK) timing_ = candidate;
    return status;
  }

  // Classic CAN 2.0 - the shared two-argument form.
  //   crystal_hz   the number printed on the metal can, in hertz:
  //                8000000, 16000000 or 20000000
  //   bitrate_bps  the bus bit rate, in bits per second: 125000, 250000,
  //                500000, 1000000, or any rate the crystal can reach to
  //                within 0.5 %
  //
  //   can.begin(8000000, 500000);          // 8 MHz can, 500 kbps
  Status begin(uint32_t crystal_hz, uint32_t bitrate_bps) {
    Mcp2515Config config;
    config.crystal_hz = crystal_hz;
    config.bitrate_bps = bitrate_bps;
    return begin(config);
  }

  // The same, starting in a mode other than CAN_NORMAL.
  //   mode  CAN_NORMAL, CAN_LISTEN_ONLY or CAN_LOOPBACK
  //
  //   can.begin(16000000, 250000, CAN_LISTEN_ONLY);
  Status begin(uint32_t crystal_hz, uint32_t bitrate_bps, CanMode mode) {
    Mcp2515Config config;
    config.crystal_hz = crystal_hz;
    config.bitrate_bps = bitrate_bps;
    config.mode = mode;
    return begin(config);
  }

  // The CAN FD form of the shared interface. The MCP2515 is a classic CAN 2.0
  // controller with no data phase, so this always returns NB_UNSUPPORTED - use
  // an MCP2518FD board, or the two-argument form above.
  Status beginCanFd(uint32_t crystal_hz, uint32_t nominal_bps, uint32_t data_bps) {
    (void)crystal_hz;
    (void)nominal_bps;
    (void)data_bps;
    return NB_UNSUPPORTED;
  }

  const Mcp2515Timing& timing() const { return timing_; }

  Status reset() {
    timing_ = Mcp2515Timing();
    const uint8_t instruction = kCmdReset;
    const Status status = command(&instruction, 1);
    if (status != NB_OK) return status;
    bus_.clock.waitMs(10);   // datasheet: the oscillator needs time to settle
    return NB_OK;
  }

  // -- Mode ------------------------------------------------------------------

  Status setMode(CanMode mode) {
    uint8_t bits = 0;
    switch (mode) {
      case CAN_NORMAL:        bits = 0x00; break;
      case CAN_SLEEP:         bits = 0x20; break;
      case CAN_LOOPBACK:      bits = 0x40; break;
      case CAN_LISTEN_ONLY:    bits = 0x60; break;
      case CAN_CONFIG: bits = 0x80; break;
    }

    Status status = bitModify(kRegCanCtrl, kModeMask, bits);
    if (status != NB_OK) return status;

    Deadline deadline(bus_.clock, 20);
    while (!deadline.expired()) {
      uint8_t canstat = 0;
      status = readRegister(kRegCanStat, &canstat);
      if (status != NB_OK) return status;
      if ((canstat & kModeMask) == bits) return NB_OK;
      bus_.clock.waitUs(200);
    }
    return NB_NOT_READY;
  }

  Status mode(CanMode* out) const {
    if (out == 0) return NB_INVALID_ARGUMENT;
    uint8_t canstat = 0;
    const Status status = readRegister(kRegCanStat, &canstat);
    if (status != NB_OK) return status;
    switch (canstat & kModeMask) {
      case 0x00: *out = CAN_NORMAL; break;
      case 0x20: *out = CAN_SLEEP; break;
      case 0x40: *out = CAN_LOOPBACK; break;
      case 0x60: *out = CAN_LISTEN_ONLY; break;
      default:   *out = CAN_CONFIG; break;
    }
    return NB_OK;
  }

  // -- Transmit --------------------------------------------------------------

  // Loads the frame into the first free transmit buffer and requests the send.
  // Returns kNotReady when all three buffers are still busy - retry, or use
  // sendAndWait() if you would rather block.
  Status send(const CanFrame& frame) {
    const Status valid = validateCanFrame(frame);
    if (valid != NB_OK) return valid;

    uint8_t buffer_index = 0;
    const Status status = findFreeTxBuffer(&buffer_index);
    if (status != NB_OK) return status;
    return loadAndRequest(buffer_index, frame);
  }

  // Blocks until the frame has been acknowledged by another node, or the
  // timeout runs out. A bus with nobody else on it never acknowledges: that
  // shows up here as kTimeout and as a rising TEC in errorCounters().
  Status sendAndWait(const CanFrame& frame, uint32_t timeout_ms = 50) {
    Deadline deadline(bus_.clock, timeout_ms);
    Status status = NB_NOT_READY;
    for (;;) {
      status = send(frame);
      if (status != NB_NOT_READY) break;
      if (deadline.expired()) return NB_TIMEOUT;
      bus_.clock.waitUs(100);
    }
    if (status != NB_OK) return status;

    while (!deadline.expired()) {
      uint8_t control = 0;
      status = readRegister(txControlRegister(pending_buffer_), &control);
      if (status != NB_OK) return status;
      if ((control & kTxReq) == 0u) {
        if ((control & kTxError) != 0u) {
          ++diagnostics_.send_failures;
          diagnostics_.last_error = CAN_ERR_BIT;
          return NB_BUS_ERROR;
        }
        return NB_OK;
      }
      bus_.clock.waitUs(100);
    }
    ++diagnostics_.send_failures;
    diagnostics_.last_error = CAN_ERR_TX_TIMEOUT;
    return NB_TIMEOUT;
  }

  // Drops everything queued for transmission. Use it to recover after a
  // sendAndWait() timeout so the next frame is not stuck behind a dead one.
  Status abortPendingTransmissions() {
    Status status = bitModify(kRegCanCtrl, kAbortMask, kAbortMask);
    return chain(status, bitModify(kRegCanCtrl, kAbortMask, 0x00u));
  }

  // -- Receive ---------------------------------------------------------------

  bool available() {
    uint8_t flags = 0;
    if (readStatus(&flags) != NB_OK) return false;
    return (flags & 0x03u) != 0u;
  }

  // Pulls the oldest frame out of RXB0, or RXB1 if RXB0 is empty.
  // Returns kNoData when both buffers are empty.
  Status receive(CanFrame* frame) {
    if (frame == 0) return NB_INVALID_ARGUMENT;

    uint8_t flags = 0;
    Status status = readStatus(&flags);
    if (status != NB_OK) return status;

    const bool rx0_full = (flags & 0x01u) != 0u;
    const bool rx1_full = (flags & 0x02u) != 0u;
    if (!rx0_full && !rx1_full) {
      rx1_older_ = false;
      return NB_NO_DATA;
    }

    // Both buffers full is the only time the chip can be dropping frames, and
    // checking here rather than only in diagnostics() is what makes the count
    // mean anything: the overflow bit latches, so a caller who polls
    // diagnostics() once at the end sees a single event no matter how many
    // frames went missing.
    if (rx0_full && rx1_full) noteOverflow();

    // Reading RXB0 first is wrong as often as it is right.
    //
    // A frame lands in RXB0; the next one rolls into RXB1. Read RXB0 and it is
    // free again, so the frame after that lands in RXB0 - which now holds
    // something NEWER than what is still sitting in RXB1. Always preferring
    // RXB0 hands those to the caller in the wrong order, which quietly
    // corrupts anything that spans more than one frame: ISO-TP, J1939
    // transport, or a sensor split across two identifiers.
    //
    // One bool is enough to keep it straight, and it costs no extra SPI.
    uint8_t rx_buffer;
    if (rx0_full && rx1_full) {
      rx_buffer = rx1_older_ ? 1u : 0u;
      // Whichever one is left is now the older of the two, and the next frame
      // to arrive will fill the one being emptied here.
      rx1_older_ = !rx1_older_;
    } else if (rx0_full) {
      rx_buffer = 0;
      rx1_older_ = false;
    } else {
      rx_buffer = 1;
      rx1_older_ = false;
    }
    return readRxBuffer(rx_buffer, frame);
  }

  // True while the INT pin is asserted, if you wired it. Lets a sketch skip the
  // SPI poll entirely and only talk to the chip when there is something to do.
  bool interruptAsserted() const {
    return bus_.interrupt_pin.valid() && !bus_.interrupt_pin.get();   // active LOW
  }

  // -- Acceptance filtering --------------------------------------------------
  //
  // The MCP2515 has two masks and six filters. Mask 0 with filters 0-1 guards
  // RXB0; mask 1 with filters 2-5 guards RXB1. A bit set in the mask means
  // "this bit of the identifier must match the filter", a clear bit means
  // "don't care":
  //
  //   setMask(0, false, 0x7F0); setFilter(0, false, 0x120);
  //   -> RXB0 accepts 0x120 ... 0x12F and nothing else.
  //
  // Filters can only be written in configuration mode.

  // The shared filtering call.
  //   index     0..5. Filters 0 and 1 guard receive buffer 0; filters 2 to 5
  //             guard receive buffer 1.
  //   id        the identifier to match
  //   mask      a set bit means "this bit of the identifier must match id", a
  //             clear bit means "don't care". An all-zero mask accepts
  //             everything.
  //   extended  true to match 29-bit identifiers, false for 11-bit
  //
  //   can.setFilter(0, 0x120, 0x7F0, false);   // accepts 0x120 .. 0x12F
  //
  // The MCP2515 has only two mask registers, one per receive buffer, so
  // filters 0-1 necessarily share a mask and filters 2-5 share another: within
  // a group, the last mask written is the one that applies. The call also
  // steps the chip through configuration mode, because that is the only state
  // in which the filter registers accept a write.
  Status setFilter(uint8_t index, uint32_t id, uint32_t mask, bool extended) {
    if (index > 5u) return NB_INVALID_ARGUMENT;

    CanMode previous = CAN_NORMAL;
    Status status = this->mode(&previous);
    status = chain(status, setMode(CAN_CONFIG));
    status = chain(status, writeMaskRegister(index < 2u ? 0u : 1u, extended, mask));
    status = chain(status, writeFilterRegister(index, extended, id));
    return chain(status, setMode(previous));
  }

  // Writes one of the two mask registers directly, for the rare case where the
  // grouping above gets in the way. Only valid in configuration mode.
  //   mask_index  0 guards receive buffer 0, 1 guards receive buffer 1
  Status writeMaskRegister(uint8_t mask_index, bool extended, uint32_t mask) {
    if (mask_index > 1u) return NB_INVALID_ARGUMENT;
    uint8_t encoded[4];
    encodeIdentifier(mask, extended, false, encoded);
    return writeRegisters(mask_index == 0u ? kRegRxM0Sidh : kRegRxM1Sidh, encoded, 4);
  }

  // Writes one of the six filter registers directly. Only valid in
  // configuration mode.
  Status writeFilterRegister(uint8_t filter_index, bool extended, uint32_t id) {
    if (filter_index > 5u) return NB_INVALID_ARGUMENT;
    static const uint8_t kFilterBase[6] = {0x00, 0x04, 0x08, 0x10, 0x14, 0x18};
    uint8_t encoded[4];
    // The EXIDE bit lives in the filter's SIDL register and has to agree with
    // the kind of identifier the filter is meant to match.
    encodeIdentifier(id, extended, extended, encoded);
    return writeRegisters(kFilterBase[filter_index], encoded, 4);
  }

  // Convenience wrapper: make both receive buffers accept nothing but the given
  // identifier. Handles the mode switch for you.
  Status acceptOnly(uint32_t id, bool extended) {
    CanMode previous = CAN_NORMAL;
    Status status = mode(&previous);
    status = chain(status, setMode(CAN_CONFIG));
    const uint32_t full_mask = extended ? 0x1FFFFFFFul : 0x7FFul;
    status = chain(status, writeMaskRegister(0, extended, full_mask));
    status = chain(status, writeMaskRegister(1, extended, full_mask));
    for (uint8_t i = 0; i < 6u && (status == NB_OK); ++i) {
      status = writeFilterRegister(i, extended, id);
    }
    // RXBnCTRL RXM bits: 0x00 = use filters, 0x20 = standard only,
    // 0x40 = extended only. Pin the buffers to the matching frame kind.
    status = chain(status, writeRegister(kRegRxB0Ctrl, extended ? 0x44u : 0x24u));
    status = chain(status, writeRegister(kRegRxB1Ctrl, extended ? 0x40u : 0x20u));
    return chain(status, setMode(previous));
  }

  // Undo acceptOnly(): take every frame on the bus again.
  Status acceptAll() {
    CanMode previous = CAN_NORMAL;
    Status status = mode(&previous);
    status = chain(status, setMode(CAN_CONFIG));
    status = chain(status, writeRegister(kRegRxB0Ctrl, 0x64u));
    status = chain(status, writeRegister(kRegRxB1Ctrl, 0x60u));
    return chain(status, setMode(previous));
  }

  // -- Diagnostics -----------------------------------------------------------

  Status errorCounters(CanErrorCounters* counters) {
    if (counters == 0) return NB_INVALID_ARGUMENT;
    uint8_t tec = 0, rec = 0, eflg = 0;
    Status status = readRegister(kRegTec, &tec);
    status = chain(status, readRegister(kRegRec, &rec));
    status = chain(status, readRegister(kRegEflg, &eflg));
    if (status != NB_OK) return status;

    counters->transmit_errors = tec;
    counters->receive_errors = rec;
    counters->error_warning = (eflg & 0x01u) != 0u;
    counters->error_passive = (eflg & 0x18u) != 0u;   // TXEP | RXEP
    counters->bus_off = (eflg & 0x20u) != 0u;
    counters->rx_overflow = (eflg & 0xC0u) != 0u;
    return NB_OK;
  }

  // Overflow flags latch: once a frame has been dropped the chip keeps saying
  // so until you clear them.
  Status clearOverflowFlags() { return bitModify(kRegEflg, 0xC0u, 0x00u); }

  // Counts an overflow if the chip is reporting one, then clears it so the
  // next one is visible too. Called from receive() when both buffers are full.
  //
  // The chip has one sticky bit per buffer, not a counter, so this counts
  // overflow EVENTS. Each event means at least one frame was lost and may mean
  // hundreds. Sequence numbers in your own payload are the only way to know
  // how many.
  void noteOverflow() {
    uint8_t eflg = 0;
    if (readRegister(kRegEflg, &eflg) != NB_OK) return;
    if ((eflg & 0xC0u) == 0u) return;
    ++diagnostics_.frames_dropped;
    diagnostics_.last_error = CAN_ERR_RX_OVERFLOW;
    clearOverflowFlags();
  }

  // The counters, the last fault, and the running frame totals.
  //
  // The MCP2515 has no register that names the kind of protocol error it saw,
  // so `last_error` is inferred: bus-off and receive overflow are reported
  // exactly, a message-error interrupt becomes CAN_ERR_UNKNOWN, and a transmit
  // count that has climbed while nothing has been received is reported as
  // CAN_ERR_NO_ACK - which is what it nearly always is.
  Status diagnostics(CanDiagnostics* out) {
    if (out == 0) return NB_INVALID_ARGUMENT;

    Status status = errorCounters(&diagnostics_.counters);
    if (status != NB_OK) return status;

    uint8_t interrupt_flags = 0;
    status = readRegister(kRegCanIntF, &interrupt_flags);
    if (status != NB_OK) return status;

    // Ordered by how confident the diagnosis is, not by severity: a specific
    // answer beats a vague one, and CAN_ERR_UNKNOWN must never win over a
    // signature the counters state plainly.
    if (diagnostics_.counters.bus_off) {
      diagnostics_.last_error = CAN_ERR_BUS_OFF;
    } else if (diagnostics_.counters.rx_overflow) {
      // receive() counts overflows as they happen; this catches one that
      // latched while nothing was being read at all.
      ++diagnostics_.frames_dropped;
      diagnostics_.last_error = CAN_ERR_RX_OVERFLOW;
      clearOverflowFlags();
    } else if (noAcknowledgeSignature()) {
      diagnostics_.last_error = CAN_ERR_NO_ACK;
    } else if ((interrupt_flags & CAN_INT_MESSAGE_ERROR) != 0u) {
      diagnostics_.last_error = CAN_ERR_UNKNOWN;
      clearInterrupts(CAN_INT_MESSAGE_ERROR);
    }

    *out = diagnostics_;
    return NB_OK;
  }

  Status clearDiagnostics() {
    diagnostics_ = CanDiagnostics();
    Status status = clearOverflowFlags();
    return chain(status, clearInterrupts(CAN_INT_ERROR | CAN_INT_MESSAGE_ERROR));
  }

  // -- Interrupts, clock output, power ---------------------------------------

  Status enableInterrupts(uint8_t mask) { return writeRegister(kRegCanIntE, mask); }
  Status interruptFlags(uint8_t* flags) const { return readRegister(kRegCanIntF, flags); }
  Status clearInterrupts(uint8_t mask) { return bitModify(kRegCanIntF, mask, 0x00u); }

  Status setOneShot(bool enabled) {
    return bitModify(kRegCanCtrl, 0x08u, enabled ? 0x08u : 0x00u);
  }

  // CLKOUT can clock a second MCP2515 - or the MCU - straight off this can.
  Status setClockOut(CanClockOut setting) {
    if (setting == CAN_CLKOUT_OFF) return bitModify(kRegCanCtrl, 0x04u, 0x00u);
    const uint8_t prescaler = static_cast<uint8_t>(static_cast<uint8_t>(setting) - 1u);
    return bitModify(kRegCanCtrl, 0x07u, static_cast<uint8_t>(0x04u | prescaler));
  }

  // -- The RXnBF and TXnRTS pins ---------------------------------------------
  //
  // Six pins that most breakouts leave unpopulated and that no other Arduino
  // MCP2515 library exposes. On a board that brings them out they buy you two
  // things: a receive interrupt per buffer rather than one shared INT, and a
  // transmit that starts on a hardware edge with no SPI transaction at all.

  // Configures one of the two receive-buffer pins.
  //   index  0 for RX0BF, 1 for RX1BF
  //   mode   CAN_PIN_DISABLED, CAN_PIN_RX_INTERRUPT or CAN_PIN_OUTPUT
  //
  //   can.setBufferPin(0, CAN_PIN_RX_INTERRUPT);   // RX0BF low when RXB0 fills
  Status setBufferPin(uint8_t index, CanBufferPinMode mode) {
    if (index > 1u) return NB_INVALID_ARGUMENT;

    // BFPCTRL: bits 0-1 BnBFM (1 = interrupt, 0 = digital output),
    //          bits 2-3 BnBFE (pin enable), bits 4-5 BnBFS (output state).
    const uint8_t enable = static_cast<uint8_t>(0x04u << index);
    const uint8_t function = static_cast<uint8_t>(0x01u << index);
    const uint8_t mask = static_cast<uint8_t>(enable | function);

    uint8_t value = 0;
    if (mode == CAN_PIN_RX_INTERRUPT) value = mask;
    else if (mode == CAN_PIN_OUTPUT) value = enable;
    return bitModify(kRegBfpCtrl, mask, value);
  }

  // Drives an RXnBF pin that is in CAN_PIN_OUTPUT mode.
  Status writeBufferPin(uint8_t index, bool level) {
    if (index > 1u) return NB_INVALID_ARGUMENT;
    const uint8_t bit = static_cast<uint8_t>(0x10u << index);
    return bitModify(kRegBfpCtrl, bit, level ? bit : 0x00u);
  }

  // Configures one of the three transmit-request pins.
  //   index  0, 1 or 2, matching the transmit buffer
  //   mode   CAN_PIN_INPUT or CAN_PIN_TX_REQUEST
  //
  // In CAN_PIN_TX_REQUEST mode a falling edge on the pin transmits whatever is
  // already loaded in that buffer - which is how you get a frame onto the wire
  // with deterministic latency, unhindered by whatever the SPI bus is doing.
  Status setRequestPin(uint8_t index, CanRequestPinMode mode) {
    if (index > 2u) return NB_INVALID_ARGUMENT;
    // TXRTSCTRL bits 0-2 BnRTSM. Only writable in configuration mode.
    const uint8_t bit = static_cast<uint8_t>(0x01u << index);
    return bitModify(kRegTxRtsCtrl, bit,
                     (mode == CAN_PIN_TX_REQUEST) ? bit : 0x00u);
  }

  // Reads a TXnRTS pin that is in CAN_PIN_INPUT mode.
  Status readRequestPin(uint8_t index, bool* level) const {
    if (index > 2u || level == 0) return NB_INVALID_ARGUMENT;
    uint8_t value = 0;
    const Status status = readRegister(kRegTxRtsCtrl, &value);
    // Bits 3-5 report the pin state regardless of mode.
    if (status == NB_OK) *level = (value & (0x08u << index)) != 0u;
    return status;
  }

  // Sets the priority class of one transmit buffer. Every buffer starts at
  // CAN_PRIORITY_LOWEST, so raising one is enough to make it jump the queue.
  //   index  0, 1 or 2
  Status setTransmitPriority(uint8_t index, CanTransmitPriority priority) {
    if (index > 2u) return NB_INVALID_ARGUMENT;
    return bitModify(txControlRegister(index), 0x03u,
                     static_cast<uint8_t>(priority) & 0x03u);
  }

  // Loads a frame into one specific buffer without transmitting it, ready for
  // a TXnRTS edge or requestSend() to release it.
  //
  // A staged buffer has no TXREQ set, so send() still counts it as free and
  // will overwrite it. Release what you stage before calling send() again, or
  // stage into TXB2 and leave the lower buffers for ordinary traffic.
  Status stageFrame(uint8_t buffer_index, const CanFrame& frame) {
    if (buffer_index > 2u || frame.length > 8u) return NB_INVALID_ARGUMENT;
    return loadFrame(buffer_index, frame);
  }

  // Releases one staged buffer onto the bus. This is the software half of
  // stageFrame(): without it a staged frame can only be released by a falling
  // edge on TXnRTS, and most breakouts - the HW-184 among them - leave those
  // pins unpopulated.
  //   buffer_index  0, 1 or 2
  //
  //   can.stageFrame(0, first);
  //   can.stageFrame(1, second);
  //   can.requestSend(0x03);        // both at once, priority decides the order
  Status requestSend(uint8_t buffer_index) {
    if (buffer_index > 2u) return NB_INVALID_ARGUMENT;
    return requestSendMask(static_cast<uint8_t>(1u << buffer_index));
  }

  // Releases several staged buffers in one SPI transaction, which is the only
  // way to make their transmissions genuinely simultaneous. Which one reaches
  // the wire first is then decided by the priority set with
  // setTransmitPriority() - and, where those are equal, by buffer number, the
  // highest winning. That surprises people, so it is worth testing rather than
  // assuming.
  //   mask  bit 0 = TXB0, bit 1 = TXB1, bit 2 = TXB2
  Status requestSendMask(uint8_t mask) {
    if ((mask & 0x07u) == 0u || (mask & ~0x07u) != 0u) return NB_INVALID_ARGUMENT;
    const uint8_t rts = static_cast<uint8_t>(kCmdRts | (mask & 0x07u));
    const Status status = command(&rts, 1);
    if (status == NB_OK) {
      for (uint8_t i = 0; i < 3u; ++i) {
        if ((mask & (1u << i)) != 0u) ++diagnostics_.frames_sent;
      }
    }
    return status;
  }

  Status sleep() { return setMode(CAN_SLEEP); }

  Status wake() {
    // The wake-up flag has to be poked before the chip will leave sleep mode.
    Status status = bitModify(kRegCanIntF, CAN_INT_WAKEUP, CAN_INT_WAKEUP);
    status = chain(status, setMode(CAN_NORMAL));
    return chain(status, bitModify(kRegCanIntF, CAN_INT_WAKEUP, 0x00u));
  }

  // -- Debugging -------------------------------------------------------------

  // Reads every register worth looking at and hands each to `visit`, decoded
  // where the bits mean something. Nothing is cached: this is the silicon as
  // it stands right now.
  //
  //   can.driver().probe(printRegisterProbe, &Serial);
  Status probe(ProbeVisitor visit, void* context) const {
    if (visit == 0) return NB_INVALID_ARGUMENT;

    uint8_t value = 0;
    Status status = readRegister(kRegCanStat, &value);
    if (status != NB_OK) return status;
    visit(RegisterProbe(NB_TEXT("CANSTAT"), kRegCanStat, value, 1, modeText(value)), context);

    status = chain(status, emit(visit, context, NB_TEXT("CANCTRL"), kRegCanCtrl));
    status = chain(status, emit(visit, context, NB_TEXT("CNF1"), kRegCnf1));
    status = chain(status, emit(visit, context, NB_TEXT("CNF2"), kRegCnf2));
    status = chain(status, emit(visit, context, NB_TEXT("CNF3"), kRegCnf3));

    status = chain(status, readRegister(kRegEflg, &value));
    if (status == NB_OK) {
      visit(RegisterProbe(NB_TEXT("EFLG"), kRegEflg, value, 1, errorFlagText(value)),
            context);
    }

    status = chain(status, emit(visit, context, NB_TEXT("TEC"), kRegTec));
    status = chain(status, emit(visit, context, NB_TEXT("REC"), kRegRec));
    status = chain(status, emit(visit, context, NB_TEXT("CANINTE"), kRegCanIntE));
    status = chain(status, emit(visit, context, NB_TEXT("CANINTF"), kRegCanIntF));
    status = chain(status, emit(visit, context, NB_TEXT("RXB0CTRL"), kRegRxB0Ctrl));
    status = chain(status, emit(visit, context, NB_TEXT("RXB1CTRL"), kRegRxB1Ctrl));
    status = chain(status, emit(visit, context, NB_TEXT("TXB0CTRL"), 0x30));
    status = chain(status, emit(visit, context, NB_TEXT("TXB1CTRL"), 0x40));
    status = chain(status, emit(visit, context, NB_TEXT("TXB2CTRL"), 0x50));
    status = chain(status, emit(visit, context, NB_TEXT("BFPCTRL"), kRegBfpCtrl));
    status = chain(status, emit(visit, context, NB_TEXT("TXRTSCTRL"), kRegTxRtsCtrl));
    status = chain(status, emit(visit, context, NB_TEXT("RXM0SIDH"), kRegRxM0Sidh));
    status = chain(status, emit(visit, context, NB_TEXT("RXM1SIDH"), kRegRxM1Sidh));
    return status;
  }

  // Walks the bring-up chain and stops at the first thing that is wrong,
  // naming the register and the value it should have held.
  //
  // Safe to call at any time; it leaves the controller in the mode it found,
  // except that the loopback stage is skipped unless you ask for it, since
  // that one has to change modes to work.
  //
  //   SelfTestResult result;
  //   can.driver().selfTest(&result, /*include_loopback=*/true);
  //   printSelfTest(Serial, result);
  Status selfTest(SelfTestResult* out, bool include_loopback = false) {
    if (out == 0) return NB_INVALID_ARGUMENT;
    *out = SelfTestResult();

    // 1. Is anything even plugged in, as far as the adapters are concerned?
    out->stage = PROBE_STAGE_WIRING;
    if (!bus_.valid()) {
      out->fail(PROBE_STAGE_WIRING, NB_INVALID_ARGUMENT,
                NB_TEXT("the SPI bus, chip select or clock adapter is not set up"));
      return NB_OK;
    }

    // 2. Does the chip answer at all?
    //
    //    CANSTAT carries OPMOD in bits 7:5 and ICOD in bits 3:1. 0xFF is not a
    //    value the chip can produce - OPMOD 111 is not a mode - so it means
    //    MISO is stuck high or nothing is driving it.
    //
    //    0x00 is NOT a fault. It is exactly what normal mode with no pending
    //    interrupt reads, which is the state a successful begin() leaves
    //    behind. A stuck-low MISO reads the same, so the two are told apart by
    //    the write-back check in step 3 rather than guessed at here. Treating
    //    0x00 as a dead chip made this self-test report "device not found" for
    //    a perfectly healthy controller - found the first time it ran on real
    //    hardware, which is the whole point of running it there.
    out->stage = PROBE_STAGE_SPI_LINK;
    uint8_t canstat = 0;
    Status status = readRegister(kRegCanStat, &canstat);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_SPI_LINK, status, NB_TEXT("the SPI transfer itself failed"));
      return NB_OK;
    }
    if (canstat == 0xFFu) {
      out->fail(PROBE_STAGE_SPI_LINK, NB_DEVICE_NOT_FOUND,
                NB_TEXT("every bit reads high - check power and CS, and that SO goes "
                        "to MISO and SI to MOSI"),
                NB_TEXT("CANSTAT"), kRegCanStat, canstat, 0x80u);
      return NB_OK;
    }
    // Ambiguous until a write proves otherwise: either normal mode, or silence.
    const bool reads_all_zero = (canstat == 0x00u);

    // 3. Does a write stick? CNF3 is writable in configuration mode
    //    and proves both directions of the bus, which a read alone does not:
    //    a floating MISO can read plausibly while MOSI is disconnected.
    out->stage = PROBE_STAGE_CONFIG;
    const CanMode entry_mode = decodeMode(canstat);
    status = setMode(CAN_CONFIG);
    if (status != NB_OK) {
      // A chip that reads 0x00 everywhere AND cannot be moved into
      // configuration mode is not a chip. Now the diagnosis is safe to make.
      if (reads_all_zero) {
        out->fail(PROBE_STAGE_SPI_LINK, NB_DEVICE_NOT_FOUND,
                  NB_TEXT("no answer from the chip - check power and CS, and that SO "
                          "goes to MISO and SI to MOSI"),
                  NB_TEXT("CANSTAT"), kRegCanStat, canstat, 0x80u);
      } else {
        out->fail(PROBE_STAGE_RESET, status,
                  NB_TEXT("the chip will not enter configuration mode"),
                  NB_TEXT("CANSTAT"), kRegCanStat, canstat, 0x80u);
      }
      return NB_OK;
    }

    uint8_t saved_cnf3 = 0;
    status = readRegister(kRegCnf3, &saved_cnf3);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_CONFIG, status, NB_TEXT("cannot save CNF3"));
      setMode(entry_mode);
      return NB_OK;
    }
    // Exercise a different PS2 value even if the original was already 5.
    const uint8_t pattern = (saved_cnf3 & 0x07u) == 5u ? 6u : 5u;
    uint8_t readback = 0;
    status = writeRegister(kRegCnf3, (saved_cnf3 & 0xF8u) | pattern);
    if (status == NB_OK) status = readRegister(kRegCnf3, &readback);
    // Even a failed transfer may have changed the chip. Do not enter normal
    // mode until the original timing has been read back successfully.
    uint8_t restored = 0;
    if (writeRegister(kRegCnf3, saved_cnf3) != NB_OK ||
        readRegister(kRegCnf3, &restored) != NB_OK || restored != saved_cnf3) {
      timing_ = Mcp2515Timing();
      out->fail(PROBE_STAGE_CONFIG, NB_IO_ERROR,
                NB_TEXT("cannot verify CNF3 restoration - reinitialize the controller"));
      return NB_OK;
    }
    if (status != NB_OK || (readback & 0x07u) != pattern) {
      out->fail(PROBE_STAGE_CONFIG, NB_IO_ERROR, NB_TEXT("CNF3 write or readback failed"),
                NB_TEXT("CNF3"), kRegCnf3, readback, pattern);
      setMode(entry_mode);
      return NB_OK;
    }

    // 4. Is the configured bit rate one this crystal can actually produce?
    out->stage = PROBE_STAGE_TIMING;
    if (timing_.actual_bps == 0u) {
      out->fail(PROBE_STAGE_TIMING, NB_NOT_READY,
                NB_TEXT("begin() has not run, so no bit timing has been programmed"));
      setMode(entry_mode);
      return NB_OK;
    }

    // 5. Can the chip hear itself? This is the last check that needs no bus.
    if (include_loopback) {
      out->stage = PROBE_STAGE_LOOPBACK;
      status = loopbackTest(out);
      if (status != NB_OK || !out->passed()) {
        setMode(entry_mode);
        return NB_OK;
      }
    }

    status = setMode(entry_mode);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_CONFIG, status, NB_TEXT("cannot restore the original CAN mode"));
      return NB_OK;
    }
    out->pass();
    return NB_OK;
  }

  // -- Raw register access ---------------------------------------------------

  Status readRegister(uint8_t address, uint8_t* value) const {
    if (value == 0) return NB_INVALID_ARGUMENT;
    const uint8_t tx[3] = {kCmdRead, address, 0x00};
    uint8_t rx[3] = {0, 0, 0};
    SpiSelection selection(bus_.spi, bus_.chip_select);
    const Status status = selection.transfer(tx, rx, 3);
    if (status == NB_OK) *value = rx[2];
    return status;
  }

  Status writeRegister(uint8_t address, uint8_t value) {
    const uint8_t tx[3] = {kCmdWrite, address, value};
    return command(tx, 3);
  }

  Status writeRegisters(uint8_t address, const uint8_t* values, uint8_t count) {
    if (values == 0 || count == 0 || count > 8u) return NB_INVALID_ARGUMENT;
    const uint8_t header[2] = {kCmdWrite, address};
    SpiSelection selection(bus_.spi, bus_.chip_select);
    const Status status = selection.transfer(header, 0, 2);
    return chain(status, selection.transfer(values, 0, count));
  }

  Status bitModify(uint8_t address, uint8_t mask, uint8_t value) {
    const uint8_t tx[4] = {kCmdBitModify, address, mask, value};
    return command(tx, 4);
  }

  // The READ STATUS instruction returns the receive-full and transmit-request
  // flags in one byte - one SPI round trip instead of three register reads.
  Status readStatus(uint8_t* flags) const {
    if (flags == 0) return NB_INVALID_ARGUMENT;
    const uint8_t tx[2] = {kCmdReadStatus, 0x00};
    uint8_t rx[2] = {0, 0};
    SpiSelection selection(bus_.spi, bus_.chip_select);
    const Status status = selection.transfer(tx, rx, 2);
    if (status == NB_OK) *flags = rx[1];
    return status;
  }

 private:
  // Instructions
  static const uint8_t kCmdWrite = 0x02;
  static const uint8_t kCmdRead = 0x03;
  static const uint8_t kCmdBitModify = 0x05;
  static const uint8_t kCmdLoadTx = 0x40;      // + buffer * 2
  static const uint8_t kCmdReadRx = 0x90;      // + buffer * 4
  static const uint8_t kCmdReadStatus = 0xA0;
  static const uint8_t kCmdRts = 0x80;         // | (1 << buffer)
  static const uint8_t kCmdReset = 0xC0;

  // Registers
  static const uint8_t kRegBfpCtrl = 0x0C;
  static const uint8_t kRegTxRtsCtrl = 0x0D;
  static const uint8_t kRegRxM0Sidh = 0x20;
  static const uint8_t kRegRxM1Sidh = 0x24;
  static const uint8_t kRegCanStat = 0x0E;
  static const uint8_t kRegCanCtrl = 0x0F;
  static const uint8_t kRegTec = 0x1C;
  static const uint8_t kRegRec = 0x1D;
  static const uint8_t kRegCnf3 = 0x28;
  static const uint8_t kRegCnf2 = 0x29;
  static const uint8_t kRegCnf1 = 0x2A;
  static const uint8_t kRegCanIntE = 0x2B;
  static const uint8_t kRegCanIntF = 0x2C;
  static const uint8_t kRegEflg = 0x2D;
  static const uint8_t kRegRxB0Ctrl = 0x60;
  static const uint8_t kRegRxB1Ctrl = 0x70;

  static const uint8_t kModeMask = 0xE0;
  static const uint8_t kAbortMask = 0x10;
  static const uint8_t kTxReq = 0x08;
  static const uint8_t kTxError = 0x10;   // TXERR: arbitration lost or bus error

  // Sends a frame to itself in loopback and checks it comes back intact.
  // A transmit error count up at the error-passive threshold while the receive
  // count stays low means one thing in practice: this node is talking and
  // nothing is acknowledging. Wrong bit rate, no second node, no terminator,
  // or CANH and CANL swapped.
  //
  // The earlier version of this test also required that no frame had ever been
  // received, which sounds reasonable and is wrong: a node that ran fine for
  // an hour and then lost its only peer has a large frames_received and the
  // most textbook no-acknowledge signature there is. On the bench it reported
  // "unspecified bus error" for exactly that, which is the least useful thing
  // it could have said about the most common CAN fault.
  bool noAcknowledgeSignature() const {
    const uint8_t tec = diagnostics_.counters.transmit_errors;
    const uint8_t rec = diagnostics_.counters.receive_errors;
    return tec >= 96u && tec > static_cast<uint16_t>(rec) + 32u;
  }

  // Clears the transmit and receive flags the loopback stage sets, so the
  // self-test leaves CANINTF exactly as it found it.
  void clearLoopbackFlags() {
    bitModify(kRegCanIntF,
              static_cast<uint8_t>(CAN_INT_ALL_TX | CAN_INT_ALL_RX |
                                   CAN_INT_ERROR | CAN_INT_MESSAGE_ERROR),
              0x00u);
  }

  // Runs a frame through the controller's internal loopback. Every interrupt
  // flag it raises is cleared again before returning: a diagnostic that leaves
  // TX0IF asserted hands the caller a spurious interrupt the moment they
  // enable transmit interrupts, which is a nasty thing for a self-test to do.
  Status loopbackTest(SelfTestResult* out) {
    Status status = setMode(CAN_LOOPBACK);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_LOOPBACK, status,
                NB_TEXT("the chip will not enter loopback mode"));
      return NB_OK;
    }

    // Drain anything already queued so the frame we read back is ours.
    CanFrame discard;
    while (available()) {
      if (receive(&discard) != NB_OK) break;
    }

    const uint8_t payload[4] = {0x5A, 0xA5, 0x3C, 0xC3};
    const CanFrame sent = canFrame(0x7EF, payload, sizeof(payload));
    status = send(sent);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_LOOPBACK, status,
                NB_TEXT("the chip would not accept a frame into a transmit buffer"));
      clearLoopbackFlags();
      return NB_OK;
    }

    Deadline deadline(bus_.clock, 50);
    while (!deadline.expired()) {
      if (!available()) {
        bus_.clock.waitUs(200);
        continue;
      }
      CanFrame got;
      if (receive(&got) != NB_OK) continue;
      if (got.id != sent.id || got.length != sent.length ||
          !equalBytes(got.data, sent.data, sent.length)) {
        out->fail(PROBE_STAGE_LOOPBACK, NB_FRAME_ERROR,
                  NB_TEXT("the frame came back altered, which points at an unstable "
                          "SPI link rather than the CAN bus"),
                  NB_TEXT("RXB0SIDH"), 0x61, got.id, sent.id);
        clearLoopbackFlags();
        return NB_OK;
      }
      out->pass();
      clearLoopbackFlags();
      return NB_OK;
    }

    clearLoopbackFlags();
    out->fail(PROBE_STAGE_LOOPBACK, NB_TIMEOUT,
              NB_TEXT("the frame never came back, so the controller is not running - "
                      "check the crystal and its load capacitors"),
              NB_TEXT("CANINTF"), kRegCanIntF, 0, 0x01);
    return NB_OK;
  }

  Status emit(ProbeVisitor visit, void* context, const char* name,
              uint8_t address) const {
    uint8_t value = 0;
    const Status status = readRegister(address, &value);
    if (status == NB_OK) visit(RegisterProbe(name, address, value, 1), context);
    return status;
  }

  static CanMode decodeMode(uint8_t canstat) {
    switch (canstat & kModeMask) {
      case 0x00: return CAN_NORMAL;
      case 0x20: return CAN_SLEEP;
      case 0x40: return CAN_LOOPBACK;
      case 0x60: return CAN_LISTEN_ONLY;
      default:   return CAN_CONFIG;
    }
  }

  static const char* modeText(uint8_t canstat) {
    switch (canstat & kModeMask) {
      case 0x00: return NB_TEXT("normal mode");
      case 0x20: return NB_TEXT("sleep mode");
      case 0x40: return NB_TEXT("loopback mode");
      case 0x60: return NB_TEXT("listen-only mode");
      case 0x80: return NB_TEXT("configuration mode");
      default:   return NB_TEXT("undefined mode");
    }
  }

  static const char* errorFlagText(uint8_t eflg) {
    if ((eflg & 0x20u) != 0u) return NB_TEXT("BUS OFF");
    if ((eflg & 0xC0u) != 0u) return NB_TEXT("receive overflow, frames dropped");
    if ((eflg & 0x18u) != 0u) return NB_TEXT("error passive");
    if ((eflg & 0x01u) != 0u) return NB_TEXT("error warning");
    return NB_TEXT("healthy");
  }

  static uint8_t txControlRegister(uint8_t index) {
    return static_cast<uint8_t>(0x30u + (index * 0x10u));
  }

  Status command(const uint8_t* tx, size_t length) const {
    SpiSelection selection(bus_.spi, bus_.chip_select);
    return selection.transfer(tx, 0, length);
  }

  Status findFreeTxBuffer(uint8_t* index) {
    uint8_t flags = 0;
    const Status status = readStatus(&flags);
    if (status != NB_OK) return status;
    // READ STATUS bit 2 = TXB0 request pending, bit 4 = TXB1, bit 6 = TXB2.
    if ((flags & 0x04u) == 0u) { *index = 0; return NB_OK; }
    if ((flags & 0x10u) == 0u) { *index = 1; return NB_OK; }
    if ((flags & 0x40u) == 0u) { *index = 2; return NB_OK; }
    return NB_NOT_READY;
  }

  Status loadAndRequest(uint8_t buffer_index, const CanFrame& frame) {
    const Status status = loadFrame(buffer_index, frame);
    if (status != NB_OK) return status;

    const uint8_t rts = static_cast<uint8_t>(kCmdRts | (1u << buffer_index));
    const Status requested = command(&rts, 1);
    if (requested == NB_OK) {
      pending_buffer_ = buffer_index;
      ++diagnostics_.frames_sent;
    }
    return requested;
  }

  // Fills a transmit buffer without asking for transmission.
  Status loadFrame(uint8_t buffer_index, const CanFrame& frame) {
    uint8_t payload[13];
    // TXBnSIDH, SIDL, EID8, EID0 - EXIDE is set here for 29-bit identifiers,
    // otherwise the controller silently sends them as 11-bit frames.
    encodeIdentifier(frame.id, frame.extended, frame.extended, payload);
    payload[4] = static_cast<uint8_t>(frame.length & 0x0Fu);
    if (frame.remote_request) payload[4] |= 0x40u;
    const uint8_t data_length = frame.remote_request ? 0u : frame.length;
    for (uint8_t i = 0; i < 8u; ++i) {
      payload[5u + i] = (i < data_length) ? frame.data[i] : 0x00u;
    }

    const uint8_t load_instruction =
        static_cast<uint8_t>(kCmdLoadTx + (buffer_index * 2u));
    SpiSelection selection(bus_.spi, bus_.chip_select);
    Status status = selection.transfer(&load_instruction, 0, 1);
    return chain(status, selection.transfer(payload, 0, 5u + data_length));
  }

  Status readRxBuffer(uint8_t rx_buffer, CanFrame* frame) {
    // READ RX BUFFER clears the matching RXnIF flag in hardware when CS rises,
    // so there is no separate acknowledge write.
    const uint8_t instruction = static_cast<uint8_t>(kCmdReadRx + (rx_buffer * 4u));
    uint8_t raw[13] = {0};
    {
      SpiSelection selection(bus_.spi, bus_.chip_select);
      Status status = selection.transfer(&instruction, 0, 1);
      status = chain(status, selection.transfer(0, raw, 13));
      if (status != NB_OK) return status;
    }

    const bool extended = (raw[1] & 0x08u) != 0u;
    frame->extended = extended;
    if (extended) {
      frame->id = (static_cast<uint32_t>(raw[0]) << 21) |
                  (static_cast<uint32_t>(raw[1] & 0xE0u) << 13) |
                  (static_cast<uint32_t>(raw[1] & 0x03u) << 16) |
                  (static_cast<uint32_t>(raw[2]) << 8) |
                  static_cast<uint32_t>(raw[3]);
      // For extended frames the remote flag lives in the DLC register ...
      frame->remote_request = (raw[4] & 0x40u) != 0u;
    } else {
      frame->id = (static_cast<uint32_t>(raw[0]) << 3) |
                  (static_cast<uint32_t>(raw[1]) >> 5);
      // ... but for standard frames it is the SRR bit in SIDL.
      frame->remote_request = (raw[1] & 0x10u) != 0u;
    }

    frame->length = static_cast<uint8_t>(raw[4] & 0x0Fu);
    if (frame->length > 8u) frame->length = 8u;
    copyBytes(frame->data, &raw[5], 8);
    if (frame->remote_request) fillBytes(frame->data, sizeof(frame->data), 0);
    ++diagnostics_.frames_received;
    return NB_OK;
  }

  // Lays an identifier out as SIDH, SIDL, EID8, EID0.
  // `set_exide` controls the EXIDE/IDE bit in SIDL: transmit buffers and
  // acceptance filters need it, acceptance masks must leave it clear.
  static void encodeIdentifier(uint32_t identifier, bool extended, bool set_exide,
                               uint8_t* out) {
    if (extended) {
      identifier &= 0x1FFFFFFFul;
      out[0] = static_cast<uint8_t>(identifier >> 21);
      out[1] = static_cast<uint8_t>(((identifier >> 13) & 0xE0u) |
                                    (set_exide ? 0x08u : 0x00u) |
                                    ((identifier >> 16) & 0x03u));
      out[2] = static_cast<uint8_t>(identifier >> 8);
      out[3] = static_cast<uint8_t>(identifier);
    } else {
      const uint16_t sid = static_cast<uint16_t>(identifier & 0x7FFu);
      out[0] = static_cast<uint8_t>(sid >> 3);
      out[1] = static_cast<uint8_t>((sid & 0x07u) << 5);
      out[2] = 0x00;
      out[3] = 0x00;
    }
  }

  Mcp2515Bus bus_;
  Mcp2515Timing timing_;
  CanDiagnostics diagnostics_;
  uint8_t pending_buffer_;
  // True when RXB1 holds a frame that arrived before RXB0's. See receive().
  bool rx1_older_;
};

}  // namespace niusbus

#endif  // NIUSBUS_MCP2515_H
