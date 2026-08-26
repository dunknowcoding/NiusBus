// niusbus/Mcp2518fd.h - Microchip MCP2517FD / MCP2518FD / MCP251863 CAN FD
// controller over SPI.
//
// Boards this drives:
//   MCP2518FD + ATA6560   the common AliExpress "CANFD" breakout, 40 MHz can.
//                         Silkscreen: VCC GND CS SO SI SCK INT STBY | H L
//   MCP2517FD click/shield same register file, same driver.
//   MCP251863             MCP2518FD + ATA6563 in one package.
//
// STBY drives the transceiver, not the controller. It must be LOW for the board
// to transmit; hand it to CanTransceiver (Can.h) or tie it to ground.
//
// The controller's own clock matters as much as the MCP2515's crystal: nearly
// all of these boards run a 40 MHz can, a few run 20 MHz, and the Microchip
// evaluation boards use 4 MHz through the internal 10x PLL.

#ifndef NIUSBUS_MCP2518FD_H
#define NIUSBUS_MCP2518FD_H

#include "CanFd.h"

namespace niusbus {

// --- Clock ------------------------------------------------------------------

// The crystal frequency is a plain number in hertz - the value printed on the
// metal can beside the controller. Three are usable:
//
//   40000000   what nearly every clone fits. PLL off.
//   20000000   a few boards. PLL off.
//    4000000   Microchip's own evaluation boards. Below the controller's
//              minimum on its own, so the driver switches on the internal 10x
//              PLL and runs the core at 40 MHz.
//
// Anything else is rejected by begin() with NB_UNSUPPORTED.

// True when this crystal needs the internal PLL to reach a usable core clock.
inline bool mcp2518fdNeedsPll(uint32_t crystal_hz) {
  return crystal_hz == 4000000ul;
}

// The clock the controller actually runs at, which is what the bit-timing
// solver divides down. Returns 0 for a crystal the part cannot use.
inline uint32_t mcp2518fdSystemClockHz(uint32_t crystal_hz) {
  if (crystal_hz == 4000000ul) return 40000000ul;    // 10x PLL
  if (crystal_hz == 20000000ul) return 20000000ul;
  if (crystal_hz == 40000000ul) return 40000000ul;
  return 0ul;
}

// --- Bit timing -------------------------------------------------------------

// A CAN FD bus runs two bit rates: the arbitration phase at the nominal rate
// that every node must agree on, and - for frames with BRS set - the data phase
// at the faster rate. 500 kbps / 2 Mbps is the de facto default.
struct CanFdBitRate {
  uint32_t nominal_bps;
  uint32_t data_bps;

  CanFdBitRate() : nominal_bps(500000ul), data_bps(2000000ul) {}
  CanFdBitRate(uint32_t nominal, uint32_t data)
      : nominal_bps(nominal), data_bps(data) {}
};

struct Mcp2518fdTiming {
  uint32_t nbtcfg;
  uint32_t dbtcfg;
  uint32_t tdc;
  uint32_t actual_nominal_bps;
  uint32_t actual_data_bps;

  Mcp2518fdTiming()
      : nbtcfg(0), dbtcfg(0), tdc(0), actual_nominal_bps(0), actual_data_bps(0) {}
};

namespace detail {

// Shared segment solver for both phases. Register fields hold "value - 1", so
// the caller gets the raw counts back and subtracts one itself.
inline bool solveCanFdSegments(uint32_t system_hz, uint32_t bits_per_second,
                               uint8_t sample_point_pct, uint16_t max_tseg1,
                               uint16_t max_tseg2, uint16_t* out_brp,
                               uint16_t* out_tseg1, uint16_t* out_tseg2,
                               uint32_t* out_actual) {
  if (bits_per_second == 0) return false;

  // Prefer the smallest prescaler: more time quanta per bit means the phase
  // segments and the jump width can be tuned more precisely.
  for (uint32_t brp = 1; brp <= 256ul; ++brp) {
    const uint32_t divisor = brp * bits_per_second;
    if (divisor == 0 || (system_hz % divisor) != 0) continue;

    const uint32_t total = system_hz / divisor;   // time quanta in one bit
    if (total < 4ul) continue;
    if (total > (1ul + max_tseg1 + max_tseg2)) continue;

    uint32_t tseg2 = (total * (100ul - sample_point_pct) + 50ul) / 100ul;
    if (tseg2 < 1ul) tseg2 = 1ul;
    if (tseg2 > max_tseg2) tseg2 = max_tseg2;

    if (total < tseg2 + 2ul) continue;
    uint32_t tseg1 = total - 1ul - tseg2;
    if (tseg1 < 1ul || tseg1 > max_tseg1) continue;

    *out_brp = static_cast<uint16_t>(brp);
    *out_tseg1 = static_cast<uint16_t>(tseg1);
    *out_tseg2 = static_cast<uint16_t>(tseg2);
    *out_actual = bits_per_second;
    return true;
  }
  return false;
}

}  // namespace detail

// Computes CiNBTCFG, CiDBTCFG and CiTDC for any clock and bit-rate pair.
// Returns kUnsupported when the requested rate cannot be hit exactly - CAN FD
// leaves no room for an approximate data phase.
inline Status solveMcp2518fdTiming(uint32_t crystal_hz, const CanFdBitRate& rate,
                                   Mcp2518fdTiming* out,
                                   uint8_t nominal_sample_pct = 75,
                                   uint8_t data_sample_pct = 75) {
  if (out == 0) return NB_INVALID_ARGUMENT;
  const uint32_t fsys = mcp2518fdSystemClockHz(crystal_hz);
  if (fsys == 0ul) return NB_UNSUPPORTED;

  uint16_t brp = 0, tseg1 = 0, tseg2 = 0;
  uint32_t actual = 0;

  // Nominal phase: CiNBTCFG holds BRP[31:24], TSEG1[23:16], TSEG2[14:8], SJW[6:0].
  if (!detail::solveCanFdSegments(fsys, rate.nominal_bps, nominal_sample_pct,
                                  256u, 128u, &brp, &tseg1, &tseg2, &actual)) {
    return NB_UNSUPPORTED;
  }
  uint16_t sjw = (tseg2 < 128u) ? tseg2 : 128u;
  out->nbtcfg = (static_cast<uint32_t>(brp - 1u) << 24) |
                (static_cast<uint32_t>(tseg1 - 1u) << 16) |
                (static_cast<uint32_t>(tseg2 - 1u) << 8) |
                static_cast<uint32_t>(sjw - 1u);
  out->actual_nominal_bps = actual;

  // Data phase: CiDBTCFG holds BRP[31:24], TSEG1[20:16], TSEG2[11:8], SJW[3:0].
  const uint32_t data_bps = (rate.data_bps != 0) ? rate.data_bps : rate.nominal_bps;
  if (!detail::solveCanFdSegments(fsys, data_bps, data_sample_pct, 32u, 16u, &brp,
                                  &tseg1, &tseg2, &actual)) {
    return NB_UNSUPPORTED;
  }
  sjw = (tseg2 < 16u) ? tseg2 : 16u;
  out->dbtcfg = (static_cast<uint32_t>(brp - 1u) << 24) |
                (static_cast<uint32_t>(tseg1 - 1u) << 16) |
                (static_cast<uint32_t>(tseg2 - 1u) << 8) |
                static_cast<uint32_t>(sjw - 1u);
  out->actual_data_bps = actual;

  // Transmitter delay compensation. Above roughly 1 Mbps the loop delay through
  // the transceiver is a significant part of a data bit, and without TDC the
  // controller samples its own transmission in the wrong place. Auto mode
  // measures the delay; the offset is placed at the data-phase sample point.
  if (data_bps > 1000000ul) {
    const uint32_t tdco = static_cast<uint32_t>(brp) * tseg1;
    const uint32_t clamped = (tdco > 63ul) ? 63ul : tdco;
    out->tdc = (2ul << 16) |            // TDCMOD = auto
               (clamped << 8);          // TDCO
  } else {
    out->tdc = 0ul;                     // TDCMOD = disabled
  }
  return NB_OK;
}

// --- Raw operating modes ----------------------------------------------------
//
// setMode() covers the five modes CanMode names. These are the underlying REQOP
// values, for the two it does not: external loopback and restricted operation.
// Pass them to requestRawMode().

static const uint8_t CANFD_OP_NORMAL_FD = 0;
static const uint8_t CANFD_OP_SLEEP = 1;
static const uint8_t CANFD_OP_INTERNAL_LOOPBACK = 2;
static const uint8_t CANFD_OP_LISTEN_ONLY = 3;
static const uint8_t CANFD_OP_CONFIG = 4;
static const uint8_t CANFD_OP_EXTERNAL_LOOPBACK = 5;
static const uint8_t CANFD_OP_NORMAL_CLASSIC = 6;
static const uint8_t CANFD_OP_RESTRICTED = 7;

// --- Interrupt flags --------------------------------------------------------
//
// Passed to enableInterrupts() and returned by interruptFlags().

static const uint16_t CANFD_INT_TX_FIFO = 0x0001;          // TXIF
static const uint16_t CANFD_INT_RX_FIFO = 0x0002;          // RXIF
static const uint16_t CANFD_INT_TX_ATTEMPTS = 0x0400;      // TXATIF
static const uint16_t CANFD_INT_RX_OVERFLOW = 0x0800;      // RXOVIF
static const uint16_t CANFD_INT_SYSTEM_ERROR = 0x1000;     // SERRIF
static const uint16_t CANFD_INT_BUS_ERROR = 0x2000;        // CERRIF
static const uint16_t CANFD_INT_WAKEUP = 0x4000;           // WAKIF
static const uint16_t CANFD_INT_INVALID_MESSAGE = 0x8000;  // IVMIF

// --- Wiring -----------------------------------------------------------------

struct Mcp2518fdBus {
  SpiBus spi;
  DigitalOut chip_select;    // silkscreen CS / nCS
  DigitalIn interrupt_pin;   // silkscreen INT - optional, active LOW
  Clock clock;

  bool valid() const { return spi.valid() && chip_select.valid() && clock.valid(); }
};

struct Mcp2518fdConfig {
  uint32_t crystal_hz;       // 40000000, 20000000 or 4000000
  CanFdBitRate bit_rate;
  CanMode mode;
  bool classic_can_only;     // refuse to send or accept FD frames, so the board
                             // behaves exactly like an MCP2515 one
  bool iso_crc;              // ISO 11898-1:2015 CRC. Leave on unless you are
                             // talking to pre-ISO "Bosch CAN FD" hardware.
  bool retransmit;           // false = one-shot: give up after the first failure
  uint8_t tx_queue_depth;    // messages held in the transmit queue (1-32)
  uint8_t rx_fifo_depth;     // messages held in the receive FIFO (1-32)
  uint8_t payload_bytes;     // per-message RAM slot: 8, 12, 16, 20, 24, 32, 48, 64

  Mcp2518fdConfig()
      : crystal_hz(40000000ul), mode(CAN_NORMAL), classic_can_only(false),
        iso_crc(true), retransmit(true), tx_queue_depth(4), rx_fifo_depth(8),
        payload_bytes(NIUSBUS_CANFD_MAX_PAYLOAD) {}
};

// Classic CAN 2.0 only, no FD frames in either direction - what to use when
// the MCP2518FD board is standing in for an MCP2515 one.
//   crystal_hz   40000000, 20000000 or 4000000
//   bitrate_bps  125000, 250000, 500000, 1000000, ...
inline Mcp2518fdConfig classicCanConfig(uint32_t crystal_hz, uint32_t bitrate_bps) {
  Mcp2518fdConfig config;
  config.crystal_hz = crystal_hz;
  config.bit_rate = CanFdBitRate(bitrate_bps, bitrate_bps);
  config.classic_can_only = true;
  config.payload_bytes = 8;
  return config;
}

// Real CAN FD.
//   nominal_bps  the rate every node arbitrates at, typically 500000
//   data_bps     the faster rate for the payload, typically 2000000
inline Mcp2518fdConfig canFdConfig(uint32_t crystal_hz, uint32_t nominal_bps,
                                   uint32_t data_bps) {
  Mcp2518fdConfig config;
  config.crystal_hz = crystal_hz;
  config.bit_rate = CanFdBitRate(nominal_bps, data_bps);
  return config;
}

// --- Driver -----------------------------------------------------------------

class Mcp2518fdDriver : public CanDriver {
 public:
  explicit Mcp2518fdDriver(const Mcp2518fdBus& bus)
      : bus_(bus), payload_bytes_(64), classic_only_(false) {}

  // -- Bring-up --------------------------------------------------------------

  // Classic CAN 2.0 - the shared two-argument form.
  //   crystal_hz   the number on the can, in hertz: 40000000, 20000000, 4000000
  //   bitrate_bps  125000, 250000, 500000, 1000000, ...
  //
  //   can.begin(40000000, 500000);
  Status begin(uint32_t crystal_hz, uint32_t bitrate_bps) {
    return begin(classicCanConfig(crystal_hz, bitrate_bps));
  }

  // The same, starting in a mode other than CAN_NORMAL.
  //   mode  CAN_NORMAL, CAN_LISTEN_ONLY or CAN_LOOPBACK
  Status begin(uint32_t crystal_hz, uint32_t bitrate_bps, CanMode mode) {
    Mcp2518fdConfig config = classicCanConfig(crystal_hz, bitrate_bps);
    config.mode = mode;
    return begin(config);
  }

  // CAN FD - the shared three-argument form.
  //   crystal_hz   40000000, 20000000 or 4000000
  //   nominal_bps  the arbitration rate every node agrees on, typically 500000
  //   data_bps     the faster payload rate, typically 2000000
  //
  //   can.beginCanFd(40000000, 500000, 2000000);
  Status beginCanFd(uint32_t crystal_hz, uint32_t nominal_bps, uint32_t data_bps) {
    return begin(canFdConfig(crystal_hz, nominal_bps, data_bps));
  }

  Status begin(const Mcp2518fdConfig& config) {
    if (!bus_.valid()) return NB_INVALID_ARGUMENT;
    if (config.tx_queue_depth < 1u || config.tx_queue_depth > 32u) {
      return NB_INVALID_ARGUMENT;
    }
    if (config.rx_fifo_depth < 1u || config.rx_fifo_depth > 32u) {
      return NB_INVALID_ARGUMENT;
    }

    uint8_t payload_code = 0;
    Status status = payloadSizeCode(config.payload_bytes, &payload_code);
    if (status != NB_OK) return status;
    payload_bytes_ = payloadCodeToBytes(payload_code);
    classic_only_ = config.classic_can_only;

    status = solveMcp2518fdTiming(config.crystal_hz, config.bit_rate, &timing_);
    if (status != NB_OK) return status;

    status = reset();
    if (status != NB_OK) return status;

    // A silent SPI bus reads back 0x00000000; a floating MISO reads 0xFFFFFFFF.
    // The reset value of CiCON has REQOP = configuration, which neither can fake.
    uint32_t cicon = 0;
    status = readWord(kRegCiCon, &cicon);
    if (status != NB_OK) return status;
    if (((cicon >> 21) & 0x07ul) != 0x04ul) return NB_DEVICE_NOT_FOUND;

    status = configureOscillator(config.crystal_hz);
    if (status != NB_OK) return status;

    status = requestMode(CAN_CONFIG);
    if (status != NB_OK) return status;

    status = chain(status, writeWord(kRegCiNbtcfg, timing_.nbtcfg));
    status = chain(status, writeWord(kRegCiDbtcfg, timing_.dbtcfg));
    status = chain(status, writeWord(kRegCiTdc, timing_.tdc));
    if (status != NB_OK) return status;

    // CiCON.TXQEN has to be set before the transmit queue exists at all, so the
    // controller word goes down first and the FIFO words after it.
    status = configureController(config);
    status = chain(status, configureTxQueue(config, payload_code));
    status = chain(status, configureRxFifo(config, payload_code));
    status = chain(status, clearFilters());
    status = chain(status, acceptAll());
    if (status != NB_OK) return status;

    return requestMode(config.mode);
  }

  const Mcp2518fdTiming& timing() const { return timing_; }

  Status reset() {
    const uint8_t tx[2] = {0x00, 0x00};   // RESET instruction: opcode 0, address 0
    Status status;
    {
      SpiSelection selection(bus_.spi, bus_.chip_select);
      status = selection.transfer(tx, 0, 2);
    }
    if (status != NB_OK) return status;
    bus_.clock.waitMs(5);
    return NB_OK;
  }

  // DEVID reads 0x_R_ where the high nibble identifies the part family and the
  // low nibble is the silicon revision. Useful for a bring-up printout.
  Status deviceId(uint8_t* family, uint8_t* revision) const {
    uint32_t value = 0;
    const Status status = readWord(kRegDevId, &value);
    if (status != NB_OK) return status;
    if (family) *family = static_cast<uint8_t>((value >> 4) & 0x0Fu);
    if (revision) *revision = static_cast<uint8_t>(value & 0x0Fu);
    return NB_OK;
  }

  // -- Mode ------------------------------------------------------------------

  Status setMode(CanMode mode) { return requestMode(mode); }

  Status requestMode(CanMode mode) {
    uint8_t requested = 0;
    switch (mode) {
      case CAN_NORMAL:
        requested = classic_only_ ? CANFD_OP_NORMAL_CLASSIC : CANFD_OP_NORMAL_FD;
        break;
      case CAN_SLEEP:         requested = CANFD_OP_SLEEP; break;
      case CAN_LOOPBACK:      requested = CANFD_OP_INTERNAL_LOOPBACK; break;
      case CAN_LISTEN_ONLY:    requested = CANFD_OP_LISTEN_ONLY; break;
      case CAN_CONFIG: requested = CANFD_OP_CONFIG; break;
    }
    return requestRawMode(requested);
  }

  Status requestRawMode(uint8_t op_mode) {
    // REQOP is CiCON[26:24], i.e. the low three bits of byte 3.
    uint8_t byte3 = 0;
    Status status = readByte(kRegCiCon + 3u, &byte3);
    if (status != NB_OK) return status;
    byte3 = static_cast<uint8_t>((byte3 & 0xF8u) | (op_mode & 0x07u));
    status = writeByte(kRegCiCon + 3u, byte3);
    if (status != NB_OK) return status;

    Deadline deadline(bus_.clock, 50);
    while (!deadline.expired()) {
      uint8_t byte2 = 0;
      status = readByte(kRegCiCon + 2u, &byte2);   // OPMOD is CiCON[23:21]
      if (status != NB_OK) return status;
      if (((byte2 >> 5) & 0x07u) == (op_mode & 0x07u)) return NB_OK;
      bus_.clock.waitUs(200);
    }
    return NB_NOT_READY;
  }

  Status currentRawMode(uint8_t* op_mode) const {
    if (op_mode == 0) return NB_INVALID_ARGUMENT;
    uint8_t byte2 = 0;
    const Status status = readByte(kRegCiCon + 2u, &byte2);
    if (status == NB_OK) *op_mode = static_cast<uint8_t>((byte2 >> 5) & 0x07u);
    return status;
  }

  // -- Transmit --------------------------------------------------------------

  Status send(const CanFdFrame& frame) {
    if (frame.length > NIUSBUS_CANFD_MAX_PAYLOAD) return NB_INVALID_ARGUMENT;
    if (!frame.fd_format && frame.length > 8u) return NB_INVALID_ARGUMENT;

    // CiTXQSTA bit 0 (TXQNIF) is set while the queue has room for a message.
    uint8_t queue_status = 0;
    Status status = readByte(kRegCiTxqSta, &queue_status);
    if (status != NB_OK) return status;
    if ((queue_status & 0x01u) == 0u) return NB_NOT_READY;

    // CiTXQUA gives the RAM offset of the next free message slot.
    uint32_t user_address = 0;
    status = readWord(kRegCiTxqUa, &user_address);
    if (status != NB_OK) return status;

    const uint8_t dlc = canFdLengthToDlc(frame.length);
    const uint8_t padded = canFdDlcToLength(dlc);
    if (padded > payload_bytes_) return NB_BUFFER_TOO_SMALL;

    uint8_t object[8 + NIUSBUS_CANFD_MAX_PAYLOAD];
    encodeMessageObject(frame, dlc, object);
    for (uint8_t i = 0; i < padded; ++i) {
      object[8u + i] = (i < frame.length) ? frame.data[i] : 0x00u;
    }

    // RAM writes must be a whole number of 32-bit words.
    const uint16_t transfer = static_cast<uint16_t>((8u + padded + 3u) & ~3u);
    const uint16_t ram = static_cast<uint16_t>(kRamStart + (user_address & 0x0FFFu));
    status = writeBytes(ram, object, transfer);
    if (status != NB_OK) return status;

    // UINC hands the slot to the controller, TXREQ starts the transmission.
    status = writeByte(kRegCiTxqCon + 1u, 0x03u);
    if (status == NB_OK) ++diagnostics_.frames_sent;
    return status;
  }

  Status send(const CanFrame& frame) {
    const Status valid = validateCanFrame(frame);
    return valid == NB_OK ? send(canFdFromClassic(frame)) : valid;
  }

  Status sendAndWait(const CanFrame& frame, uint32_t timeout_ms = 50) {
    const Status valid = validateCanFrame(frame);
    return valid == NB_OK ? sendAndWait(canFdFromClassic(frame), timeout_ms)
                          : valid;
  }

  Status sendAndWait(const CanFdFrame& frame, uint32_t timeout_ms = 50) {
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
      uint32_t requests = 0;
      status = readWord(kRegCiTxReq, &requests);
      if (status != NB_OK) return status;
      if ((requests & 0x01ul) == 0ul) return NB_OK;   // bit 0 = TXQ
      bus_.clock.waitUs(100);
    }
    ++diagnostics_.send_failures;
    diagnostics_.last_error = CAN_ERR_TX_TIMEOUT;
    return NB_TIMEOUT;
  }

  // Clears a stuck transmit queue after a sendAndWait() timeout.
  Status abortPendingTransmissions() {
    Status status = bitModifyWord(kRegCiCon, 1ul << 27, 1ul << 27);   // ABAT
    bus_.clock.waitMs(1);
    return chain(status, bitModifyWord(kRegCiCon, 1ul << 27, 0ul));
  }

  // -- Receive ---------------------------------------------------------------

  bool available() {
    uint8_t fifo_status = 0;
    if (readByte(kRegCiFifoSta1, &fifo_status) != NB_OK) return false;
    return (fifo_status & 0x01u) != 0u;   // TFNRFNIF: FIFO not empty
  }

  Status receive(CanFdFrame* frame) {
    if (frame == 0) return NB_INVALID_ARGUMENT;

    uint8_t fifo_status = 0;
    Status status = readByte(kRegCiFifoSta1, &fifo_status);
    if (status != NB_OK) return status;
    if ((fifo_status & 0x01u) == 0u) return NB_NO_DATA;

    uint32_t user_address = 0;
    status = readWord(kRegCiFifoUa1, &user_address);
    if (status != NB_OK) return status;

    const uint16_t ram = static_cast<uint16_t>(kRamStart + (user_address & 0x0FFFu));
    uint8_t object[8 + NIUSBUS_CANFD_MAX_PAYLOAD];
    const uint16_t to_read =
        static_cast<uint16_t>((8u + payload_bytes_ + 3u) & ~3u);
    status = readBytes(ram, object, to_read);
    if (status != NB_OK) return status;

    decodeMessageObject(object, frame);
    const uint8_t copy = (frame->length > payload_bytes_) ? payload_bytes_
                                                             : frame->length;
    copyBytes(frame->data, &object[8], copy);
    frame->length = copy;

    ++diagnostics_.frames_received;
    // UINC releases the slot back to the controller.
    return writeByte(kRegCiFifoCon1 + 1u, 0x01u);
  }

  Status receive(CanFrame* frame) {
    if (frame == 0) return NB_INVALID_ARGUMENT;
    CanFdFrame fd_frame;
    const Status status = receive(&fd_frame);
    if (status != NB_OK) return status;
    return fd_frame.toClassic(frame);
  }

  bool interruptAsserted() const {
    return bus_.interrupt_pin.valid() && !bus_.interrupt_pin.get();
  }

  // -- Acceptance filtering --------------------------------------------------
  //
  // 32 filter/mask pairs, each routed to a FIFO. This driver puts all received
  // traffic in FIFO 1, so `fifo` is 1 unless you have added FIFOs yourself.

  // The shared filtering call.
  //   index     0..31
  //   id        the identifier to match
  //   mask      a set bit means "this bit of the identifier must match id", a
  //             clear bit means "don't care". An all-zero mask accepts
  //             everything.
  //   extended  true to match 29-bit identifiers, false for 11-bit
  //   fifo      which receive FIFO the match is routed to. This driver puts
  //             all traffic in FIFO 1, so leave it alone unless you have added
  //             FIFOs yourself.
  //
  //   can.setFilter(0, 0x120, 0x7F0, false);   // accepts 0x120 .. 0x12F
  Status setFilter(uint8_t index, uint32_t id, uint32_t mask, bool extended) {
    return setFilter(index, id, mask, extended, 1);
  }

  // The same, routing matches to a FIFO other than 1.
  Status setFilter(uint8_t index, uint32_t id, uint32_t mask, bool extended,
                   uint8_t fifo) {
    if (index >= 32u || fifo == 0u || fifo > 31u) return NB_INVALID_ARGUMENT;

    Status status = disableFilter(index);
    if (status != NB_OK) return status;

    const uint16_t offset = static_cast<uint16_t>(index * 8u);
    // CiFLTOBJ bit 30 is EXIDE; bit 30 of CiMASK is MIDE, which makes the
    // controller also compare the frame's IDE bit against EXIDE.
    uint32_t object = encodeIdentifier(id, extended);
    if (extended) object |= (1ul << 30);
    const uint32_t mask_word = encodeIdentifier(mask, extended) | (1ul << 30);

    status = chain(status, writeWord(static_cast<uint16_t>(kRegCiFltObj0 + offset),
                                     object));
    status = chain(status, writeWord(static_cast<uint16_t>(kRegCiMask0 + offset),
                                     mask_word));
    // CiFLTCON: one byte per filter, bit 7 enables it, bits 4-0 pick the FIFO.
    return chain(status, writeByte(static_cast<uint16_t>(kRegCiFltCon0 + index),
                                   static_cast<uint8_t>(0x80u | (fifo & 0x1Fu))));
  }

  Status disableFilter(uint8_t index) {
    if (index >= 32u) return NB_INVALID_ARGUMENT;
    const uint16_t address = static_cast<uint16_t>(kRegCiFltCon0 + index);
    uint8_t value = 0;
    const Status status = readByte(address, &value);
    if (status != NB_OK) return status;
    return writeByte(address, static_cast<uint8_t>(value & 0x7Fu));
  }

  // Filter 0 with an all-zero mask: every identifier matches.
  Status acceptAll() { return setFilter(0, 0, 0, false, 1); }

  Status acceptOnly(uint32_t id, bool extended) {
    const uint32_t full = extended ? 0x1FFFFFFFul : 0x7FFul;
    return setFilter(0, id, full, extended, 1);
  }

  // -- Diagnostics -----------------------------------------------------------

  Status errorCounters(CanErrorCounters* counters) {
    if (counters == 0) return NB_INVALID_ARGUMENT;
    uint32_t trec = 0;
    Status status = readWord(kRegCiTrec, &trec);
    if (status != NB_OK) return status;

    counters->receive_errors = static_cast<uint8_t>(trec & 0xFFul);
    counters->transmit_errors = static_cast<uint8_t>((trec >> 8) & 0xFFul);
    counters->error_warning = (trec & (1ul << 16)) != 0ul;   // EWARN
    counters->error_passive =
        (trec & ((1ul << 19) | (1ul << 20))) != 0ul;         // TXBP | RXBP
    counters->bus_off = (trec & (1ul << 21)) != 0ul;         // TXBO

    uint32_t overflow = 0;
    status = readWord(kRegCiRxOvIf, &overflow);
    counters->rx_overflow = (status == NB_OK) && (overflow != 0ul);
    return NB_OK;
  }

  Status clearOverflowFlags() { return writeWord(kRegCiRxOvIf, 0ul); }

  // The counters, the exact last fault, and the running frame totals.
  //
  // Unlike the MCP2515, this part records which protocol error its engine saw,
  // separately for the arbitration phase and the faster data phase, so
  // `last_error` is measured rather than inferred. It also counts the frames
  // that went through without a fault, which is the cleanest way to watch a
  // marginal bus: error_free_messages climbing slower than frames_received
  // means the bus is retrying.
  Status diagnostics(CanDiagnostics* out) {
    if (out == 0) return NB_INVALID_ARGUMENT;

    Status status = errorCounters(&diagnostics_.counters);
    if (status != NB_OK) return status;

    uint32_t bdiag1 = 0;
    status = readWord(kRegCiBdiag1, &bdiag1);
    if (status != NB_OK) return status;

    diagnostics_.error_free_messages = static_cast<uint16_t>(bdiag1 & 0xFFFFul);

    // Bits 16-23 cover the arbitration phase, bits 24-29 the data phase. Both
    // map onto the same fault kinds, so they are folded together here.
    const bool bit_error = (bdiag1 & ((1ul << 16) | (1ul << 17) |
                                      (1ul << 24) | (1ul << 25))) != 0ul;
    const bool ack_error = (bdiag1 & (1ul << 18)) != 0ul;
    const bool form_error = (bdiag1 & ((1ul << 19) | (1ul << 27))) != 0ul;
    const bool stuff_error = (bdiag1 & ((1ul << 20) | (1ul << 28))) != 0ul;
    const bool crc_error = (bdiag1 & ((1ul << 21) | (1ul << 29))) != 0ul;

    if (diagnostics_.counters.bus_off) {
      diagnostics_.last_error = CAN_ERR_BUS_OFF;
    } else if (diagnostics_.counters.rx_overflow) {
      ++diagnostics_.frames_dropped;
      diagnostics_.last_error = CAN_ERR_RX_OVERFLOW;
      clearOverflowFlags();
    } else if (ack_error) {
      diagnostics_.last_error = CAN_ERR_NO_ACK;
    } else if (stuff_error) {
      diagnostics_.last_error = CAN_ERR_STUFF;
    } else if (crc_error) {
      diagnostics_.last_error = CAN_ERR_CRC;
    } else if (form_error) {
      diagnostics_.last_error = CAN_ERR_FORM;
    } else if (bit_error) {
      diagnostics_.last_error = CAN_ERR_BIT;
    }

    *out = diagnostics_;
    return NB_OK;
  }

  Status clearDiagnostics() {
    diagnostics_ = CanDiagnostics();
    Status status = clearOverflowFlags();
    // Writing CiBDIAG1 clears every latched fault bit and the error-free count.
    return chain(status, writeWord(kRegCiBdiag1, 0ul));
  }

  // -- Interrupts ------------------------------------------------------------

  Status enableInterrupts(uint16_t mask) {
    // CiINT: flags in the low half-word, enables in the high half-word.
    Status status = writeHalfWord(kRegCiInt + 2u, mask);
    if (status != NB_OK) return status;
    // The FIFO also has to raise its own "not empty" interrupt.
    uint8_t fifo_con = 0;
    status = readByte(kRegCiFifoCon1, &fifo_con);
    if (status != NB_OK) return status;
    return writeByte(kRegCiFifoCon1, static_cast<uint8_t>(fifo_con | 0x01u));
  }

  Status interruptFlags(uint16_t* flags) const {
    return readHalfWord(kRegCiInt, flags);
  }

  // -- The GPIO pins ---------------------------------------------------------
  //
  // INT0 and INT1 double as GPIO0 and GPIO1. Out of reset they are transmit-
  // and receive-interrupt outputs; switched to GPIO they are two spare pins on
  // the far side of the SPI bus, which is occasionally exactly what a cramped
  // board needs.

  // Switches a pin between its interrupt function and plain GPIO.
  //   index  0 for INT0/GPIO0, 1 for INT1/GPIO1
  Status setPinMode(uint8_t index, bool general_purpose) {
    if (index > 1u) return NB_INVALID_ARGUMENT;
    // IOCON byte 3: bits 0-1 PM0/PM1, 1 = GPIO, 0 = interrupt.
    return modifyIoconByte(3u, static_cast<uint8_t>(1u << index),
                           general_purpose ? static_cast<uint8_t>(1u << index)
                                           : 0u);
  }

  // Sets a GPIO pin's direction. Only meaningful after setPinMode(index, true).
  Status setPinDirection(uint8_t index, bool is_input) {
    if (index > 1u) return NB_INVALID_ARGUMENT;
    // IOCON byte 0: bits 0-1 TRIS0/TRIS1, 1 = input.
    return modifyIoconByte(0u, static_cast<uint8_t>(1u << index),
                           is_input ? static_cast<uint8_t>(1u << index) : 0u);
  }

  Status writePin(uint8_t index, bool level) {
    if (index > 1u) return NB_INVALID_ARGUMENT;
    // IOCON byte 1: bits 0-1 LAT0/LAT1.
    return modifyIoconByte(1u, static_cast<uint8_t>(1u << index),
                           level ? static_cast<uint8_t>(1u << index) : 0u);
  }

  Status readPin(uint8_t index, bool* level) const {
    if (index > 1u || level == 0) return NB_INVALID_ARGUMENT;
    uint8_t value = 0;
    // IOCON byte 2: bits 0-1 GPIO0/GPIO1, the actual pin state.
    const Status status = readByte(kRegIoCon + 2u, &value);
    if (status == NB_OK) *level = (value & (1u << index)) != 0u;
    return status;
  }

  // Drives the interrupt pin open-drain instead of push-pull, so several
  // controllers can share one interrupt line into the MCU.
  Status setInterruptOpenDrain(bool open_drain) {
    return modifyIoconByte(3u, 0x40u, open_drain ? 0x40u : 0x00u);
  }

  // Puts the start-of-frame signal on the CLKO pin, which is what a logic
  // analyser needs to trigger on the beginning of a CAN frame.
  Status setStartOfFrameOutput(bool enabled) {
    return modifyIoconByte(3u, 0x20u, enabled ? 0x20u : 0x00u);
  }

  // -- Debugging -------------------------------------------------------------

  // Reads every register worth looking at, decoded where the bits matter.
  Status probe(ProbeVisitor visit, void* context) const {
    if (visit == 0) return NB_INVALID_ARGUMENT;

    uint32_t value = 0;
    Status status = readWord(kRegCiCon, &value);
    if (status != NB_OK) return status;
    visit(RegisterProbe(NB_TEXT("CiCON"), kRegCiCon, value, 4,
                        operatingModeText(static_cast<uint8_t>((value >> 21) & 0x07ul))),
          context);

    status = chain(status, emitWord(visit, context, NB_TEXT("CiNBTCFG"), kRegCiNbtcfg));
    status = chain(status, emitWord(visit, context, NB_TEXT("CiDBTCFG"), kRegCiDbtcfg));
    status = chain(status, emitWord(visit, context, NB_TEXT("CiTDC"), kRegCiTdc));
    status = chain(status, emitWord(visit, context, NB_TEXT("CiINT"), kRegCiInt));
    status = chain(status, emitWord(visit, context, NB_TEXT("CiRXOVIF"), kRegCiRxOvIf));
    status = chain(status, emitWord(visit, context, NB_TEXT("CiTXREQ"), kRegCiTxReq));

    status = chain(status, readWord(kRegCiTrec, &value));
    if (status == NB_OK) {
      visit(RegisterProbe(NB_TEXT("CiTREC"), kRegCiTrec, value, 4, errorStateText(value)),
            context);
    }

    status = chain(status, emitWord(visit, context, NB_TEXT("CiBDIAG0"), kRegCiBdiag0));

    status = chain(status, readWord(kRegCiBdiag1, &value));
    if (status == NB_OK) {
      visit(RegisterProbe(NB_TEXT("CiBDIAG1"), kRegCiBdiag1, value, 4,
                          busFaultText(value)),
            context);
    }

    status = chain(status, emitWord(visit, context, NB_TEXT("CiTXQCON"), kRegCiTxqCon));
    status = chain(status, emitWord(visit, context, NB_TEXT("CiTXQSTA"), kRegCiTxqSta));
    status = chain(status, emitWord(visit, context, NB_TEXT("CiFIFOCON1"), kRegCiFifoCon1));
    status = chain(status, emitWord(visit, context, NB_TEXT("CiFIFOSTA1"), kRegCiFifoSta1));
    status = chain(status, emitWord(visit, context, NB_TEXT("CiFLTCON0"), kRegCiFltCon0));
    status = chain(status, emitWord(visit, context, NB_TEXT("CiFLTOBJ0"), kRegCiFltObj0));
    status = chain(status, emitWord(visit, context, NB_TEXT("CiMASK0"), kRegCiMask0));

    status = chain(status, readWord(kRegOsc, &value));
    if (status == NB_OK) {
      visit(RegisterProbe(NB_TEXT("OSC"), kRegOsc, value, 4, oscillatorText(value)),
            context);
    }

    status = chain(status, emitWord(visit, context, NB_TEXT("IOCON"), kRegIoCon));
    status = chain(status, emitWord(visit, context, NB_TEXT("DEVID"), kRegDevId));
    return status;
  }

  // Walks the bring-up chain and stops at the first fault, with the register
  // that shows it. Unlike the MCP2515 this part can name the exact protocol
  // error it saw, so a link stage failure here is specific.
  Status selfTest(SelfTestResult* out, bool include_loopback = false) {
    if (out == 0) return NB_INVALID_ARGUMENT;
    *out = SelfTestResult();

    out->stage = PROBE_STAGE_WIRING;
    if (!bus_.valid()) {
      out->fail(PROBE_STAGE_WIRING, NB_INVALID_ARGUMENT,
                NB_TEXT("the SPI bus, chip select or clock adapter is not set up"));
      return NB_OK;
    }

    // Unlike the MCP2515's CANSTAT, all-zeroes really is unreachable here:
    // CiCON is 32 bits wide and its reset value has PXEDIS and ISOCRCEN set,
    // both of which begin() also writes. So the test that would be wrong on
    // the MCP2515 - see the note in its selfTest - is safe on this chip.
    out->stage = PROBE_STAGE_SPI_LINK;
    uint32_t cicon = 0;
    Status status = readWord(kRegCiCon, &cicon);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_SPI_LINK, status, NB_TEXT("the SPI transfer itself failed"));
      return NB_OK;
    }
    if (cicon == 0ul || cicon == 0xFFFFFFFFul) {
      out->fail(PROBE_STAGE_SPI_LINK, NB_DEVICE_NOT_FOUND,
                NB_TEXT("no answer from the controller - check CS, and that SO goes to "
                        "MISO and SI to MOSI"),
                NB_TEXT("CiCON"), kRegCiCon, cicon, 0x04980760ul);
      return NB_OK;
    }

    // The oscillator has to be running, and the PLL locked if a 4 MHz crystal
    // is fitted. Neither shows up as a failed SPI read.
    out->stage = PROBE_STAGE_OSCILLATOR;
    uint32_t osc = 0;
    status = readWord(kRegOsc, &osc);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_OSCILLATOR, status, NB_TEXT("could not read OSC"));
      return NB_OK;
    }
    if ((osc & 0x0400ul) == 0ul) {
      out->fail(PROBE_STAGE_OSCILLATOR, NB_NOT_READY,
                NB_TEXT("the oscillator is not running - check the crystal and its "
                        "load capacitors"),
                NB_TEXT("OSC"), kRegOsc, osc, 0x0400ul);
      return NB_OK;
    }
    if ((osc & 0x0001ul) != 0ul && (osc & 0x0100ul) == 0ul) {
      out->fail(PROBE_STAGE_OSCILLATOR, NB_NOT_READY,
                NB_TEXT("the PLL is enabled but has not locked"),
                NB_TEXT("OSC"), kRegOsc, osc, 0x0100ul);
      return NB_OK;
    }

    // A write has to stick, or MOSI is not connected.
    out->stage = PROBE_STAGE_CONFIG;
    uint32_t saved = 0;
    readWord(kRegCiFltObj0, &saved);
    const uint32_t pattern = 0x15555555ul;
    writeWord(kRegCiFltObj0, pattern);
    uint32_t readback = 0;
    status = readWord(kRegCiFltObj0, &readback);
    writeWord(kRegCiFltObj0, saved);
    if (status != NB_OK || readback != pattern) {
      out->fail(PROBE_STAGE_CONFIG, NB_IO_ERROR,
                NB_TEXT("a register write did not stick - MOSI may be disconnected, or "
                        "the SPI clock is too fast for the wiring"),
                NB_TEXT("CiFLTOBJ0"), kRegCiFltObj0, readback, pattern);
      return NB_OK;
    }

    out->stage = PROBE_STAGE_TIMING;
    if (timing_.actual_nominal_bps == 0ul) {
      out->fail(PROBE_STAGE_TIMING, NB_NOT_READY,
                NB_TEXT("begin() has not run, so no bit timing has been programmed"));
      return NB_OK;
    }

    if (include_loopback) {
      out->stage = PROBE_STAGE_LOOPBACK;
      loopbackTest(out);
      if (!out->passed()) return NB_OK;
    }

    out->pass();
    return NB_OK;
  }

  // -- Raw register access ---------------------------------------------------
  //
  // The MCP2518FD uses a 4-bit opcode plus a 12-bit address packed into the
  // first two SPI bytes. Register values are little-endian.

  Status readWord(uint16_t address, uint32_t* value) const {
    if (value == 0) return NB_INVALID_ARGUMENT;
    uint8_t raw[4] = {0, 0, 0, 0};
    const Status status = readBytes(address, raw, 4);
    if (status == NB_OK) *value = le::get32(raw);
    return status;
  }

  Status writeWord(uint16_t address, uint32_t value) {
    uint8_t raw[4];
    le::put32(raw, value);
    return writeBytes(address, raw, 4);
  }

  Status readHalfWord(uint16_t address, uint16_t* value) const {
    if (value == 0) return NB_INVALID_ARGUMENT;
    uint8_t raw[2] = {0, 0};
    const Status status = readBytes(address, raw, 2);
    if (status == NB_OK) *value = le::get16(raw);
    return status;
  }

  Status writeHalfWord(uint16_t address, uint16_t value) {
    uint8_t raw[2];
    le::put16(raw, value);
    return writeBytes(address, raw, 2);
  }

  Status readByte(uint16_t address, uint8_t* value) const {
    return readBytes(address, value, 1);
  }

  Status writeByte(uint16_t address, uint8_t value) {
    return writeBytes(address, &value, 1);
  }

  Status readBytes(uint16_t address, uint8_t* data, uint16_t length) const {
    if (data == 0 || length == 0) return NB_INVALID_ARGUMENT;
    const uint8_t header[2] = {
        static_cast<uint8_t>((kOpRead << 4) | ((address >> 8) & 0x0Fu)),
        static_cast<uint8_t>(address & 0xFFu)};
    SpiSelection selection(bus_.spi, bus_.chip_select);
    const Status status = selection.transfer(header, 0, 2);
    return chain(status, selection.transfer(0, data, length));
  }

  Status writeBytes(uint16_t address, const uint8_t* data, uint16_t length) {
    if (data == 0 || length == 0) return NB_INVALID_ARGUMENT;
    const uint8_t header[2] = {
        static_cast<uint8_t>((kOpWrite << 4) | ((address >> 8) & 0x0Fu)),
        static_cast<uint8_t>(address & 0xFFu)};
    SpiSelection selection(bus_.spi, bus_.chip_select);
    const Status status = selection.transfer(header, 0, 2);
    return chain(status, selection.transfer(data, 0, length));
  }

  Status bitModifyWord(uint16_t address, uint32_t mask, uint32_t value) {
    uint32_t current = 0;
    const Status status = readWord(address, &current);
    if (status != NB_OK) return status;
    return writeWord(address, (current & ~mask) | (value & mask));
  }

 private:
  static const uint8_t kOpWrite = 0x2;
  static const uint8_t kOpRead = 0x3;

  static const uint16_t kRegCiCon = 0x000;
  static const uint16_t kRegCiNbtcfg = 0x004;
  static const uint16_t kRegCiDbtcfg = 0x008;
  static const uint16_t kRegCiTdc = 0x00C;
  static const uint16_t kRegCiInt = 0x01C;
  static const uint16_t kRegCiRxOvIf = 0x028;
  static const uint16_t kRegCiTxReq = 0x030;
  static const uint16_t kRegCiTrec = 0x034;
  static const uint16_t kRegCiBdiag0 = 0x038;
  static const uint16_t kRegCiBdiag1 = 0x03C;
  static const uint16_t kRegCiTxqCon = 0x050;
  static const uint16_t kRegCiTxqSta = 0x054;
  static const uint16_t kRegCiTxqUa = 0x058;
  static const uint16_t kRegCiFifoCon1 = 0x05C;
  static const uint16_t kRegCiFifoSta1 = 0x060;
  static const uint16_t kRegCiFifoUa1 = 0x064;
  static const uint16_t kRegCiFltCon0 = 0x1D0;
  static const uint16_t kRegCiFltObj0 = 0x1F0;
  static const uint16_t kRegCiMask0 = 0x1F4;
  static const uint16_t kRegOsc = 0xE00;
  static const uint16_t kRegIoCon = 0xE04;
  static const uint16_t kRegEccCon = 0xE0C;
  static const uint16_t kRegDevId = 0xE14;
  static const uint16_t kRamStart = 0x400;

  // IOCON has to be read-modified-written a byte at a time: writing the whole
  // word would clobber the GPIO input bits, which are read-only.
  Status modifyIoconByte(uint8_t offset, uint8_t mask, uint8_t value) {
    const uint16_t address = static_cast<uint16_t>(kRegIoCon + offset);
    uint8_t current = 0;
    const Status status = readByte(address, &current);
    if (status != NB_OK) return status;
    return writeByte(address, static_cast<uint8_t>((current & ~mask) | value));
  }

  Status emitWord(ProbeVisitor visit, void* context, const char* name,
                  uint16_t address) const {
    uint32_t value = 0;
    const Status status = readWord(address, &value);
    if (status == NB_OK) visit(RegisterProbe(name, address, value, 4), context);
    return status;
  }

  Status loopbackTest(SelfTestResult* out) {
    uint8_t entry_mode = CANFD_OP_NORMAL_FD;
    currentRawMode(&entry_mode);

    Status status = requestRawMode(CANFD_OP_INTERNAL_LOOPBACK);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_LOOPBACK, status,
                NB_TEXT("the controller will not enter internal loopback"));
      return NB_OK;
    }

    CanFdFrame discard;
    while (available()) {
      if (receive(&discard) != NB_OK) break;
    }

    const uint8_t payload[4] = {0x5A, 0xA5, 0x3C, 0xC3};
    const CanFdFrame sent =
        classic_only_ ? canFdClassicFrame(0x7EF, payload, sizeof(payload))
                      : canFdFrame(0x7EF, payload, sizeof(payload), false);
    status = send(sent);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_LOOPBACK, status,
                NB_TEXT("the transmit queue would not accept a frame"),
                NB_TEXT("CiTXQSTA"), kRegCiTxqSta, 0, 0x01);
      requestRawMode(entry_mode);
      return NB_OK;
    }

    Deadline deadline(bus_.clock, 50);
    while (!deadline.expired()) {
      if (!available()) {
        bus_.clock.waitUs(200);
        continue;
      }
      CanFdFrame got;
      if (receive(&got) != NB_OK) continue;
      requestRawMode(entry_mode);
      if (got.id != sent.id || got.length != sent.length ||
          !equalBytes(got.data, sent.data, sent.length)) {
        out->fail(PROBE_STAGE_LOOPBACK, NB_FRAME_ERROR,
                  NB_TEXT("the frame came back altered, which points at an unstable "
                          "SPI link rather than the CAN bus"),
                  NB_TEXT("CiFIFOSTA1"), kRegCiFifoSta1, got.id, sent.id);
        return NB_OK;
      }
      out->pass();
      return NB_OK;
    }

    requestRawMode(entry_mode);
    out->fail(PROBE_STAGE_LOOPBACK, NB_TIMEOUT,
              NB_TEXT("the frame never came back - the RAM or the FIFO configuration "
                      "is not what the driver believes"),
              NB_TEXT("CiFIFOSTA1"), kRegCiFifoSta1, 0, 0x01);
    return NB_OK;
  }

  static const char* operatingModeText(uint8_t op_mode) {
    switch (op_mode) {
      case CANFD_OP_NORMAL_FD:          return NB_TEXT("normal CAN FD");
      case CANFD_OP_SLEEP:              return NB_TEXT("sleep");
      case CANFD_OP_INTERNAL_LOOPBACK:  return NB_TEXT("internal loopback");
      case CANFD_OP_LISTEN_ONLY:        return NB_TEXT("listen-only");
      case CANFD_OP_CONFIG:             return NB_TEXT("configuration");
      case CANFD_OP_EXTERNAL_LOOPBACK:  return NB_TEXT("external loopback");
      case CANFD_OP_NORMAL_CLASSIC:     return NB_TEXT("normal CAN 2.0");
      default:                          return NB_TEXT("restricted");
    }
  }

  static const char* errorStateText(uint32_t trec) {
    if ((trec & (1ul << 21)) != 0ul) return NB_TEXT("BUS OFF");
    if ((trec & ((1ul << 19) | (1ul << 20))) != 0ul) return NB_TEXT("error passive");
    if ((trec & (1ul << 16)) != 0ul) return NB_TEXT("error warning");
    return NB_TEXT("healthy");
  }

  static const char* oscillatorText(uint32_t osc) {
    if ((osc & 0x0400ul) == 0ul) return NB_TEXT("OSCILLATOR NOT RUNNING");
    if ((osc & 0x0001ul) != 0ul) {
      return ((osc & 0x0100ul) != 0ul) ? NB_TEXT("running, PLL locked")
                                       : NB_TEXT("PLL ENABLED BUT NOT LOCKED");
    }
    return NB_TEXT("running, PLL off");
  }

  static const char* busFaultText(uint32_t bdiag1) {
    if ((bdiag1 & (1ul << 18)) != 0ul) return NB_TEXT("no acknowledgement seen");
    if ((bdiag1 & ((1ul << 20) | (1ul << 28))) != 0ul) return NB_TEXT("bit stuffing error");
    if ((bdiag1 & ((1ul << 21) | (1ul << 29))) != 0ul) return NB_TEXT("CRC error");
    if ((bdiag1 & ((1ul << 19) | (1ul << 27))) != 0ul) return NB_TEXT("form error");
    if ((bdiag1 & ((1ul << 16) | (1ul << 17) | (1ul << 24) | (1ul << 25))) != 0ul) {
      return NB_TEXT("bit error");
    }
    return NB_TEXT("no faults latched");
  }

  // -- Configuration steps ---------------------------------------------------

  Status configureOscillator(uint32_t crystal_hz) {
    // OSC: bit 0 PLLEN, bit 2 OSCDIS, bit 4 SCLKDIV, bit 8 PLLRDY, bit 10 OSCRDY.
    const bool use_pll = mcp2518fdNeedsPll(crystal_hz);
    const uint8_t osc = use_pll ? 0x01u : 0x00u;
    Status status = writeByte(kRegOsc, osc);
    if (status != NB_OK) return status;

    Deadline deadline(bus_.clock, 20);
    while (!deadline.expired()) {
      uint16_t value = 0;
      status = readHalfWord(kRegOsc, &value);
      if (status != NB_OK) return status;
      const bool osc_ready = (value & 0x0400u) != 0u;
      const bool pll_ready = !use_pll || ((value & 0x0100u) != 0u);
      if (osc_ready && pll_ready) return NB_OK;
      bus_.clock.waitUs(200);
    }
    return NB_NOT_READY;
  }

  Status configureController(const Mcp2518fdConfig& config) {
    uint32_t cicon = 0;
    // DNCNT stays 0: any non-zero value turns on DeviceNet data filtering and
    // makes the controller reject ordinary traffic.
    if (config.iso_crc) cicon |= (1ul << 5);          // ISOCRCEN
    cicon |= (1ul << 6);                              // PXEDIS: protocol exception
    cicon |= (1ul << 8);                              // WAKFIL
    cicon |= (3ul << 9);                              // WFT: longest wake filter
    if (!config.retransmit) cicon |= (1ul << 16);     // RTXAT: honour TXAT limits
    cicon |= (1ul << 20);                             // TXQEN: enable the queue
    // STEF stays 0: the transmit event FIFO would eat RAM we never read.
    cicon |= (static_cast<uint32_t>(CANFD_OP_CONFIG) << 24);   // stay in config
    return writeWord(kRegCiCon, cicon);
  }

  Status configureTxQueue(const Mcp2518fdConfig& config, uint8_t payload_code) {
    uint32_t con = 0;
    con |= (1ul << 7);                                        // TXEN
    con |= (1ul << 10);                                       // FRESET
    con |= (1ul << 16);                                       // TXPRI = 1
    con |= (config.retransmit ? (3ul << 21) : (0ul << 21));   // TXAT
    con |= (static_cast<uint32_t>(config.tx_queue_depth - 1u) << 24);   // FSIZE
    con |= (static_cast<uint32_t>(payload_code) << 29);                // PLSIZE
    return writeWord(kRegCiTxqCon, con);
  }

  Status configureRxFifo(const Mcp2518fdConfig& config, uint8_t payload_code) {
    uint32_t con = 0;
    // TXEN clear = this FIFO receives.
    con |= (1ul << 10);                                       // FRESET
    con |= (static_cast<uint32_t>(config.rx_fifo_depth - 1u) << 24);   // FSIZE
    con |= (static_cast<uint32_t>(payload_code) << 29);                // PLSIZE
    return writeWord(kRegCiFifoCon1, con);
  }

  Status clearFilters() {
    // CiFLTCON is eight 32-bit registers covering four filters each.
    Status status = NB_OK;
    for (uint8_t word = 0; word < 8u && (status == NB_OK); ++word) {
      status = writeWord(static_cast<uint16_t>(kRegCiFltCon0 + (word * 4u)), 0ul);
    }
    return status;
  }

  static Status payloadSizeCode(uint8_t bytes, uint8_t* code) {
    switch (bytes) {
      case 8:  *code = 0; return NB_OK;
      case 12: *code = 1; return NB_OK;
      case 16: *code = 2; return NB_OK;
      case 20: *code = 3; return NB_OK;
      case 24: *code = 4; return NB_OK;
      case 32: *code = 5; return NB_OK;
      case 48: *code = 6; return NB_OK;
      case 64: *code = 7; return NB_OK;
      default: return NB_INVALID_ARGUMENT;
    }
  }

  static uint8_t payloadCodeToBytes(uint8_t code) {
    static const uint8_t kBytes[8] = {8, 12, 16, 20, 24, 32, 48, 64};
    return kBytes[code & 0x07u];
  }

  // -- Message objects -------------------------------------------------------
  //
  // T0/R0: SID in bits 10-0, EID in bits 28-11.
  // T1/R1: DLC 3-0, IDE 4, RTR 5, BRS 6, FDF 7, ESI 8.
  // Both are little-endian 32-bit words; the payload starts at byte 8.

  static uint32_t encodeIdentifier(uint32_t identifier, bool extended) {
    if (!extended) return identifier & 0x7FFul;
    const uint32_t masked = identifier & 0x1FFFFFFFul;
    const uint32_t sid = (masked >> 18) & 0x7FFul;
    const uint32_t eid = masked & 0x3FFFFul;
    return sid | (eid << 11);
  }

  static uint32_t decodeIdentifier(uint32_t word, bool extended) {
    const uint32_t sid = word & 0x7FFul;
    if (!extended) return sid;
    const uint32_t eid = (word >> 11) & 0x3FFFFul;
    return (sid << 18) | eid;
  }

  static void encodeMessageObject(const CanFdFrame& frame, uint8_t dlc,
                                  uint8_t* object) {
    le::put32(object, encodeIdentifier(frame.id, frame.extended));

    uint32_t control = static_cast<uint32_t>(dlc & 0x0Fu);
    if (frame.extended) control |= (1ul << 4);          // IDE
    if (frame.remote_request && !frame.fd_format) {
      control |= (1ul << 5);                            // RTR - classic only
    }
    if (frame.fd_format) {
      control |= (1ul << 7);                            // FDF
      if (frame.bit_rate_switch) control |= (1ul << 6); // BRS
    }
    le::put32(object + 4, control);
  }

  static void decodeMessageObject(const uint8_t* object, CanFdFrame* frame) {
    const uint32_t control = le::get32(object + 4);
    frame->extended = (control & (1ul << 4)) != 0ul;
    frame->id = decodeIdentifier(le::get32(object), frame->extended);
    frame->fd_format = (control & (1ul << 7)) != 0ul;
    frame->bit_rate_switch = (control & (1ul << 6)) != 0ul;
    frame->error_state = (control & (1ul << 8)) != 0ul;
    // A CAN FD frame has no RTR bit; the position is reused, so only trust it
    // for classic frames.
    frame->remote_request = !frame->fd_format && ((control & (1ul << 5)) != 0ul);

    const uint8_t dlc = static_cast<uint8_t>(control & 0x0Fu);
    frame->length = frame->fd_format ? canFdDlcToLength(dlc)
                                     : ((dlc > 8u) ? 8u : dlc);
    if (frame->remote_request) frame->length = 0;
  }

  Mcp2518fdBus bus_;
  Mcp2518fdTiming timing_;
  CanDiagnostics diagnostics_;
  uint8_t payload_bytes_;
  bool classic_only_;
};

}  // namespace niusbus

#endif  // NIUSBUS_MCP2518FD_H
