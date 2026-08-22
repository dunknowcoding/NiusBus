// niusbus/Enc28j60.h - Microchip ENC28J60 10BASE-T Ethernet MAC over SPI.
//
// Unlike the W5500, the ENC28J60 is only a MAC and a PHY: it moves raw Ethernet
// frames and knows nothing about IP. This driver gives you exactly that - send
// and receive complete frames, with hardware address filtering. If you want
// sockets without writing a stack, use a W5500 board instead.
//
// Where a raw MAC earns its keep: a private link between two boards with your
// own two-byte EtherType, capturing traffic, wake-on-LAN, and feeding an
// external stack such as uIP or lwIP.
//
// Boards this drives, with the labels printed on them:
//
//   ENC28J60 mini / "Ethernet LAN Network Module"
//       Silkscreen: CLKOUT INT WOL SO SI SCK CS RST VCC GND
//       Magnetics can marked HanRun HR911105A. 3.3 V part; the SPI inputs are
//       5 V tolerant but VCC is not.
//   ENC28J60 with an on-board 3.3 V regulator ("5 V version")
//       Same signals, plus a 5V supply pin. The logic still runs at 3.3 V, so
//       an Uno needs level shifting or series resistors on SI, SCK and CS.
//
// SO is the module's output -> MISO. SI is its input -> MOSI.

#ifndef NIUSBUS_ENC28J60_H
#define NIUSBUS_ENC28J60_H

#include "Adapters.h"
#include "Net.h"

// Largest Ethernet frame the driver will hand back. 1518 is the standard
// maximum; shrink it on an AVR if your protocol only uses short frames.
#ifndef NIUSBUS_ENC28J60_MAX_FRAME
#define NIUSBUS_ENC28J60_MAX_FRAME 1518
#endif

namespace niusbus {

struct Enc28j60Bus {
  SpiBus spi;
  DigitalOut chip_select;    // silkscreen CS
  DigitalOut reset_pin;      // silkscreen RST - optional, active LOW
  DigitalIn interrupt_pin;   // silkscreen INT - optional, active LOW
  Clock clock;

  bool valid() const { return spi.valid() && chip_select.valid() && clock.valid(); }
};

// What the hardware filter lets through before the MCU ever sees it. Leaving
// multicast and promiscuous off keeps a busy office network from drowning an
// 8-bit MCU in frames it does not want.
struct Enc28j60Filter {
  bool unicast;       // frames addressed to our MAC
  bool broadcast;     // ff:ff:ff:ff:ff:ff
  bool multicast;     // any address with the group bit set
  bool promiscuous;   // everything, filter off
  bool require_crc;   // drop frames whose CRC is wrong (leave this on)

  Enc28j60Filter()
      : unicast(true), broadcast(true), multicast(false), promiscuous(false),
        require_crc(true) {}
};

class Enc28j60Driver {
 public:
  explicit Enc28j60Driver(const Enc28j60Bus& bus)
      : bus_(bus), current_bank_(0xFF), next_packet_(kRxStart), revision_(0) {}

  // -- Bring-up --------------------------------------------------------------

  Status begin(const MacAddress& mac, const Enc28j60Filter& filter = Enc28j60Filter(),
               bool full_duplex = false) {
    if (!bus_.valid()) return NB_INVALID_ARGUMENT;

    if (bus_.reset_pin.valid()) {
      bus_.reset_pin.low();
      bus_.clock.waitUs(500);
      bus_.reset_pin.high();
      bus_.clock.waitMs(50);
    }

    Status status = softReset();
    if (status != NB_OK) return status;

    // EREVID is 0 on a part that is not answering and 1-7 on real silicon.
    uint8_t revision = 0;
    status = readControlRegister(kERevId, &revision);
    if (status != NB_OK) return status;
    if (revision == 0x00u || revision == 0xFFu) return NB_DEVICE_NOT_FOUND;
    revision_ = revision;

    status = configureBuffers();
    status = chain(status, configureFilter(filter));
    status = chain(status, configureMac(mac, full_duplex));
    status = chain(status, configurePhy(full_duplex));
    if (status != NB_OK) return status;

    // Enable reception last, once the filters and buffers are in place.
    return bitFieldSet(kEcon1, kEcon1RxEn);
  }

  Status softReset() {
    const uint8_t instruction = kCmdSystemReset;
    {
      SpiSelection selection(bus_.spi, bus_.chip_select);
      const Status status = selection.transfer(&instruction, 0, 1);
      if (status != NB_OK) return status;
    }
    // Errata 2: the CLKRDY bit can read as set too early after a reset, so the
    // datasheet's own advice is to simply wait 1 ms before touching anything.
    bus_.clock.waitMs(2);
    current_bank_ = 0xFF;
    next_packet_ = kRxStart;

    Deadline deadline(bus_.clock, 100);
    while (!deadline.expired()) {
      uint8_t estat = 0;
      const Status status = readControlRegister(kEStat, &estat);
      if (status != NB_OK) return status;
      if ((estat & kEStatClkRdy) != 0u) return NB_OK;
      bus_.clock.waitMs(1);
    }
    return NB_NOT_READY;
  }

  uint8_t revision() const { return revision_; }

  Status setMac(const MacAddress& mac) {
    // The address registers are numbered backwards: MAADR1 holds the first byte
    // on the wire but lives at the highest of the low addresses.
    Status status = writeControlRegister(kMaAdr1, mac.bytes[0]);
    status = chain(status, writeControlRegister(kMaAdr2, mac.bytes[1]));
    status = chain(status, writeControlRegister(kMaAdr3, mac.bytes[2]));
    status = chain(status, writeControlRegister(kMaAdr4, mac.bytes[3]));
    status = chain(status, writeControlRegister(kMaAdr5, mac.bytes[4]));
    return chain(status, writeControlRegister(kMaAdr6, mac.bytes[5]));
  }

  Status mac(MacAddress* out) const {
    if (out == 0) return NB_INVALID_ARGUMENT;
    Status status = readControlRegister(kMaAdr1, &out->bytes[0]);
    status = chain(status, readControlRegister(kMaAdr2, &out->bytes[1]));
    status = chain(status, readControlRegister(kMaAdr3, &out->bytes[2]));
    status = chain(status, readControlRegister(kMaAdr4, &out->bytes[3]));
    status = chain(status, readControlRegister(kMaAdr5, &out->bytes[4]));
    return chain(status, readControlRegister(kMaAdr6, &out->bytes[5]));
  }

  // -- Link ------------------------------------------------------------------

  bool linkUp() const {
    uint16_t phstat2 = 0;
    if (readPhy(kPhStat2, &phstat2) != NB_OK) return false;
    return (phstat2 & 0x0400u) != 0u;   // LSTAT
  }

  Status waitForLink(uint32_t timeout_ms = 5000) {
    Deadline deadline(bus_.clock, timeout_ms);
    while (!deadline.expired()) {
      if (linkUp()) return NB_OK;
      bus_.clock.waitMs(50);
    }
    return NB_TIMEOUT;
  }

  // Drives the two LEDs on the module. The default 0x3476 is link on A and
  // activity on B; 0x0880 turns both off, which saves a milliamp or two.
  Status setLedMode(uint16_t phlcon_value) { return writePhy(kPhLcon, phlcon_value); }

  // -- Transmit --------------------------------------------------------------

  // Sends one complete Ethernet frame: 6 bytes destination MAC, 6 bytes source
  // MAC, 2 bytes EtherType or length, then the payload. The controller appends
  // the CRC and pads short frames to 60 bytes for you.
  Status sendFrame(ConstBuffer frame, uint32_t timeout_ms = 100) {
    if (!frame.valid()) return NB_INVALID_ARGUMENT;
    if (frame.size < 14u) return NB_INVALID_ARGUMENT;      // header only
    if (frame.size > NIUSBUS_ENC28J60_MAX_FRAME) return NB_BUFFER_TOO_SMALL;

    // Errata 12: the transmit logic can lock up after a collision or a late
    // error, and only a reset of that block clears it. Doing it before every
    // frame is cheap and removes a whole class of "it stopped after an hour".
    Status status = bitFieldSet(kEcon1, kEcon1TxRst);
    status = chain(status, bitFieldClear(kEcon1, kEcon1TxRst));
    status = chain(status, bitFieldClear(kEir, kEirTxIf | kEirTxErIf));
    if (status != NB_OK) return status;

    status = writeRegisterPair(kEwrPtL, kTxStart);
    status = chain(status, writeRegisterPair(kEtxStL, kTxStart));
    if (status != NB_OK) return status;

    // Per-packet control byte: 0x00 means "use the MACON3 defaults" - pad,
    // append CRC, no per-packet override.
    const uint8_t control = 0x00;
    status = writeBufferMemory(&control, 1);
    status = chain(status, writeBufferMemory(frame.data, frame.size));
    status = chain(status, writeRegisterPair(
        kEtxNdL, static_cast<uint16_t>(kTxStart + frame.size)));
    if (status != NB_OK) return status;

    status = bitFieldSet(kEcon1, kEcon1TxRts);
    if (status != NB_OK) return status;

    Deadline deadline(bus_.clock, timeout_ms);
    while (!deadline.expired()) {
      uint8_t econ1 = 0;
      status = readControlRegister(kEcon1, &econ1);
      if (status != NB_OK) return status;
      if ((econ1 & kEcon1TxRts) == 0u) {
        uint8_t eir = 0;
        status = readControlRegister(kEir, &eir);
        if (status != NB_OK) return status;
        if ((eir & kEirTxErIf) != 0u) {
          ++diagnostics_.send_failures;
          diagnostics_.last_error = ETH_ERR_SEND_TIMEOUT;
          return NB_IO_ERROR;
        }
        ++diagnostics_.frames_sent;
        return NB_OK;
      }
      bus_.clock.waitUs(50);
    }
    bitFieldClear(kEcon1, kEcon1TxRts);
    ++diagnostics_.send_failures;
    diagnostics_.last_error = ETH_ERR_SEND_TIMEOUT;
    return NB_TIMEOUT;
  }

  // Convenience wrapper that assembles the header for you.
  Status sendFrame(const MacAddress& destination, const MacAddress& source,
                   uint16_t ether_type, ConstBuffer payload) {
    if (!payload.valid()) return NB_INVALID_ARGUMENT;
    if (payload.size + 14u > NIUSBUS_ENC28J60_MAX_FRAME) {
      return NB_BUFFER_TOO_SMALL;
    }

    Status status = bitFieldSet(kEcon1, kEcon1TxRst);
    status = chain(status, bitFieldClear(kEcon1, kEcon1TxRst));
    status = chain(status, bitFieldClear(kEir, kEirTxIf | kEirTxErIf));
    status = chain(status, writeRegisterPair(kEwrPtL, kTxStart));
    status = chain(status, writeRegisterPair(kEtxStL, kTxStart));
    if (status != NB_OK) return status;

    uint8_t header[15];
    header[0] = 0x00;                                   // per-packet control
    copyBytes(header + 1, destination.bytes, 6);
    copyBytes(header + 7, source.bytes, 6);
    be::put16(header + 13, ether_type);

    status = writeBufferMemory(header, sizeof(header));
    status = chain(status, writeBufferMemory(payload.data, payload.size));
    status = chain(status, writeRegisterPair(
        kEtxNdL, static_cast<uint16_t>(kTxStart + 14u + payload.size)));
    if (status != NB_OK) return status;

    status = bitFieldSet(kEcon1, kEcon1TxRts);
    if (status != NB_OK) return status;

    Deadline deadline(bus_.clock, 100);
    while (!deadline.expired()) {
      uint8_t econ1 = 0;
      status = readControlRegister(kEcon1, &econ1);
      if (status != NB_OK) return status;
      if ((econ1 & kEcon1TxRts) == 0u) {
        ++diagnostics_.frames_sent;
        return NB_OK;
      }
      bus_.clock.waitUs(50);
    }
    bitFieldClear(kEcon1, kEcon1TxRts);
    ++diagnostics_.send_failures;
    diagnostics_.last_error = ETH_ERR_SEND_TIMEOUT;
    return NB_TIMEOUT;
  }

  // -- Receive ---------------------------------------------------------------

  uint8_t packetsWaiting() const {
    uint8_t count = 0;
    return (readControlRegister(kEPktCnt, &count) == NB_OK) ? count : 0u;
  }

  bool available() const { return packetsWaiting() != 0u; }

  // Copies the next queued frame - complete, from destination MAC to the last
  // payload byte, without the CRC. Returns NB_NO_DATA when nothing is queued
  // and NB_BUFFER_TOO_SMALL (having dropped the frame) when it will not fit.
  Status receiveFrame(MutableBuffer buffer, size_t* bytes_read) {
    return readNextFrame(buffer, bytes_read, /*count_overflow_as_loss=*/true);
  }

  // Throws away the oldest queued frame without copying it. A deliberate
  // discard is not a lost frame, so it does not touch the loss counters.
  Status dropFrame() {
    uint8_t scratch[1];
    size_t read = 0;
    const Status status = readNextFrame(MutableBuffer(scratch, 1), &read,
                                        /*count_overflow_as_loss=*/false);
    return (status == NB_BUFFER_TOO_SMALL) ? NB_OK : status;
  }

 private:
  // The worker behind both. `count_overflow_as_loss` is false for a deliberate
  // discard, so dropFrame() does not make a healthy link look lossy.
  Status readNextFrame(MutableBuffer buffer, size_t* bytes_read,
                       bool count_overflow_as_loss) {
    if (!buffer.valid() || bytes_read == 0) return NB_INVALID_ARGUMENT;
    *bytes_read = 0;

    if (packetsWaiting() == 0u) return NB_NO_DATA;

    Status status = writeRegisterPair(kErdPtL, next_packet_);
    if (status != NB_OK) return status;

    // Every queued frame is prefixed by a 6-byte header: the address of the
    // next frame, then a four-byte status vector whose first 16 bits are the
    // received byte count.
    uint8_t header[6] = {0};
    status = readBufferMemory(header, sizeof(header));
    if (status != NB_OK) return status;

    const uint16_t next = le::get16(header);
    uint16_t length = le::get16(header + 2);
    const uint16_t status_bits = le::get16(header + 4);

    // A next-packet pointer outside the receive window means the buffer state
    // is corrupt - almost always an SPI wiring or speed problem. Restarting the
    // receiver is the only safe move.
    if (next < kRxStart || next > kRxEnd) {
      restartReceiver();
      return NB_FRAME_ERROR;
    }

    if (length >= 4u) length = static_cast<uint16_t>(length - 4u);   // strip CRC
    if (length > NIUSBUS_ENC28J60_MAX_FRAME) length = NIUSBUS_ENC28J60_MAX_FRAME;

    const bool crc_ok = (status_bits & 0x0080u) != 0u;
    Status result = NB_OK;
    if (!crc_ok) {
      ++diagnostics_.crc_errors;
      diagnostics_.last_error = ETH_ERR_CRC;
      result = NB_CRC_MISMATCH;
    } else if (length > buffer.size) {
      if (count_overflow_as_loss) ++diagnostics_.frames_dropped;
      // A full buffer is exactly when the chip raises RXERIF, and it must be
      // cleared here or the receiver stays unhappy until someone calls
      // diagnostics() - which an application has no reason to do in its
      // receive loop.
      uint8_t eir = 0;
      if (readControlRegister(kEir, &eir) == NB_OK) noteHardwareErrors(eir);
      result = NB_BUFFER_TOO_SMALL;
    } else {
      status = readBufferMemory(buffer.data, length);
      if (status != NB_OK) return status;
      ++diagnostics_.frames_received;
      *bytes_read = length;
    }

    next_packet_ = next;
    // Errata 14: ERXRDPT must never be given an even value, or the receive
    // hardware can lose a frame. Step back one from the next packet, wrapping
    // to the end of the window.
    const uint16_t read_pointer =
        (next == kRxStart) ? kRxEnd : static_cast<uint16_t>(next - 1u);
    status = writeRegisterPair(kErxRdPtL, read_pointer);
    status = chain(status, bitFieldSet(kEcon2, kEcon2PktDec));
    if (status != NB_OK) return status;
    return result;
  }

 public:
  // Link state, the last fault, and the running frame totals - including the
  // two that matter most on a raw MAC: frames dropped because the MCU did not
  // read them in time, and frames the hardware rejected on CRC.
  Status diagnostics(EthDiagnostics* out) {
    if (out == 0) return NB_INVALID_ARGUMENT;

    uint8_t eir = 0;
    Status status = readControlRegister(kEir, &eir);
    if (status != NB_OK) return status;

    diagnostics_.link.up = linkUp();
    diagnostics_.link.speed_100m = false;   // the ENC28J60 is 10BASE-T only

    // Independent, not chained: a set receive flag used to hide a set transmit
    // flag entirely, so a link dropping frames in both directions only ever
    // reported one of them.
    noteHardwareErrors(eir);
    if (!diagnostics_.link.up) diagnostics_.last_error = ETH_ERR_LINK_DOWN;

    *out = diagnostics_;
    return NB_OK;
  }

  void clearDiagnostics() { diagnostics_ = EthDiagnostics(); }

  // Counts and clears the hardware error flags.
  //
  // These latch, so leaving them set means the next event is invisible - and
  // RXERIF in particular has to be cleared before the receiver behaves again.
  // Doing this only inside diagnostics() meant the count measured how often
  // the application asked rather than how often the chip overflowed: poll once
  // at the end of a run and a thousand lost frames read as one.
  void noteHardwareErrors(uint8_t eir) {
    if ((eir & kEirRxErIf) != 0u) {
      ++diagnostics_.frames_dropped;
      diagnostics_.last_error = ETH_ERR_RX_OVERFLOW;
      bitFieldClear(kEir, kEirRxErIf);
    }
    if ((eir & kEirTxErIf) != 0u) {
      ++diagnostics_.send_failures;
      diagnostics_.last_error = ETH_ERR_SEND_TIMEOUT;
      bitFieldClear(kEir, kEirTxErIf);
    }
  }

  EthError lastError() const { return diagnostics_.last_error; }

  // How many frames are queued in the chip right now.
  uint8_t queued() const { return packetsWaiting(); }

  // Clears an overflow and starts the receiver again. Call it when
  // Enc28j60Stats::receive_overflow comes back true.
  Status restartReceiver() {
    Status status = bitFieldClear(kEcon1, kEcon1RxEn);
    status = chain(status, configureBuffers());
    status = chain(status, bitFieldClear(kEir, kEirRxErIf));
    next_packet_ = kRxStart;
    return chain(status, bitFieldSet(kEcon1, kEcon1RxEn));
  }

  bool interruptAsserted() const {
    return bus_.interrupt_pin.valid() && !bus_.interrupt_pin.get();
  }

  // -- Debugging -------------------------------------------------------------

  Status probe(ProbeVisitor visit, void* context) const {
    if (visit == 0) return NB_INVALID_ARGUMENT;

    uint8_t value = 0;
    Status status = readControlRegister(kERevId, &value);
    if (status != NB_OK) return status;
    visit(RegisterProbe(NB_TEXT("EREVID"), 0x12, value, 1,
                        (value == 0x00u || value == 0xFFu)
                            ? NB_TEXT("NO ANSWER - link is dead")
                            : NB_TEXT("silicon present")),
          context);

    status = chain(status, emit(visit, context, NB_TEXT("ECON1"), kEcon1, 0x1F));
    status = chain(status, emit(visit, context, NB_TEXT("ECON2"), kEcon2, 0x1E));

    status = chain(status, readControlRegister(kEStat, &value));
    if (status == NB_OK) {
      visit(RegisterProbe(NB_TEXT("ESTAT"), 0x1D, value, 1, statusText(value)), context);
    }

    status = chain(status, readControlRegister(kEir, &value));
    if (status == NB_OK) {
      visit(RegisterProbe(NB_TEXT("EIR"), 0x1C, value, 1, interruptText(value)), context);
    }

    status = chain(status, emit(visit, context, NB_TEXT("EPKTCNT"), kEPktCnt, 0x19));
    status = chain(status, emit(visit, context, NB_TEXT("ERXFCON"), kErxFCon, 0x18));
    status = chain(status, emit(visit, context, NB_TEXT("MACON1"), kMaCon1, 0x00));
    status = chain(status, emit(visit, context, NB_TEXT("MACON3"), kMaCon3, 0x02));
    status = chain(status, emitPair(visit, context, NB_TEXT("ERXST"), kErxStL, 0x08));
    status = chain(status, emitPair(visit, context, NB_TEXT("ERXND"), kErxNdL, 0x0A));
    status = chain(status, emitPair(visit, context, NB_TEXT("ERXRDPT"), kErxRdPtL, 0x0C));
    status = chain(status, emitPair(visit, context, NB_TEXT("ETXST"), kEtxStL, 0x04));
    status = chain(status, emitPair(visit, context, NB_TEXT("ETXND"), kEtxNdL, 0x06));

    uint16_t phy = 0;
    status = chain(status, readPhy(kPhStat2, &phy));
    if (status == NB_OK) {
      visit(RegisterProbe(NB_TEXT("PHSTAT2"), kPhStat2, phy, 2,
                          ((phy & 0x0400u) != 0u) ? NB_TEXT("link up") : NB_TEXT("NO CARRIER")),
            context);
    }
    return status;
  }

  Status selfTest(SelfTestResult* out) {
    if (out == 0) return NB_INVALID_ARGUMENT;
    *out = SelfTestResult();

    out->stage = PROBE_STAGE_WIRING;
    if (!bus_.valid()) {
      out->fail(PROBE_STAGE_WIRING, NB_INVALID_ARGUMENT,
                NB_TEXT("the SPI bus, chip select or clock adapter is not set up"));
      return NB_OK;
    }

    out->stage = PROBE_STAGE_SPI_LINK;
    uint8_t revision = 0;
    Status status = readControlRegister(kERevId, &revision);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_SPI_LINK, status, NB_TEXT("the SPI transfer itself failed"));
      return NB_OK;
    }
    if (revision == 0x00u || revision == 0xFFu) {
      out->fail(PROBE_STAGE_SPI_LINK, NB_DEVICE_NOT_FOUND,
                NB_TEXT("no answer - check CS, that SO goes to MISO, and that the board "
                        "has its own 3.3 V supply; it draws far more than an Uno can give"),
                NB_TEXT("EREVID"), 0x12, revision, 0x06u);
      return NB_OK;
    }

    out->stage = PROBE_STAGE_OSCILLATOR;
    uint8_t estat = 0;
    status = readControlRegister(kEStat, &estat);
    if (status == NB_OK && (estat & kEStatClkRdy) == 0u) {
      out->fail(PROBE_STAGE_OSCILLATOR, NB_NOT_READY,
                NB_TEXT("the clock is not ready - the 25 MHz crystal is not running"),
                NB_TEXT("ESTAT"), 0x1D, estat, kEStatClkRdy);
      return NB_OK;
    }

    // Writes have to stick. The receive end pointer is restored afterwards.
    out->stage = PROBE_STAGE_CONFIG;
    uint8_t saved_low = 0, saved_high = 0;
    readControlRegister(kErxNdL, &saved_low);
    readControlRegister(static_cast<uint8_t>(kErxNdL + 1u), &saved_high);
    writeRegisterPair(kErxNdL, 0x1234);
    uint8_t low = 0, high = 0;
    readControlRegister(kErxNdL, &low);
    status = readControlRegister(static_cast<uint8_t>(kErxNdL + 1u), &high);
    writeControlRegister(kErxNdL, saved_low);
    writeControlRegister(static_cast<uint8_t>(kErxNdL + 1u), saved_high);
    if (status != NB_OK || low != 0x34u || high != 0x12u) {
      out->fail(PROBE_STAGE_CONFIG, NB_IO_ERROR,
                NB_TEXT("a register write did not stick - MOSI may be disconnected, or "
                        "the SPI clock is too fast for the wiring"),
                NB_TEXT("ERXND"), 0x0A,
                static_cast<uint32_t>(low) | (static_cast<uint32_t>(high) << 8),
                0x1234u);
      return NB_OK;
    }

    out->stage = PROBE_STAGE_LINK;
    uint16_t phy = 0;
    status = readPhy(kPhStat2, &phy);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_LINK, status,
                NB_TEXT("the MII bridge did not answer, so the PHY is unreachable"),
                NB_TEXT("PHSTAT2"), kPhStat2, 0, 0x0400u);
      return NB_OK;
    }
    if ((phy & 0x0400u) == 0u) {
      out->fail(PROBE_STAGE_LINK, NB_BUS_ERROR,
                NB_TEXT("no carrier - check the cable and the switch port"),
                NB_TEXT("PHSTAT2"), kPhStat2, phy, phy | 0x0400u);
      return NB_OK;
    }

    out->pass();
    return NB_OK;
  }

  // -- Register access -------------------------------------------------------
  //
  // Register identifiers pack the bank into bits 6-5 and a "MAC or MII" flag
  // into bit 7, because those registers answer a read one byte later than the
  // Ethernet ones do.

  Status readControlRegister(uint8_t reg, uint8_t* value) const {
    if (value == 0) return NB_INVALID_ARGUMENT;
    Status status = const_cast<Enc28j60Driver*>(this)->selectBank(reg);
    if (status != NB_OK) return status;

    const uint8_t address = static_cast<uint8_t>(reg & kAddressMask);
    const bool needs_dummy = (reg & kMacMiiFlag) != 0u;
    const uint8_t instruction = static_cast<uint8_t>(kCmdReadControl | address);
    uint8_t reply[2] = {0, 0};

    SpiSelection selection(bus_.spi, bus_.chip_select);
    status = selection.transfer(&instruction, 0, 1);
    status = chain(status, selection.transfer(0, reply, needs_dummy ? 2u : 1u));
    if (status != NB_OK) return status;
    *value = needs_dummy ? reply[1] : reply[0];
    return NB_OK;
  }

  Status writeControlRegister(uint8_t reg, uint8_t value) {
    Status status = selectBank(reg);
    if (status != NB_OK) return status;
    const uint8_t frame[2] = {
        static_cast<uint8_t>(kCmdWriteControl | (reg & kAddressMask)), value};
    SpiSelection selection(bus_.spi, bus_.chip_select);
    return selection.transfer(frame, 0, 2);
  }

  // PHY registers are reached through the MII bridge, which needs a handful of
  // register writes and a poll for each access.
  Status readPhy(uint8_t phy_register, uint16_t* value) const {
    if (value == 0) return NB_INVALID_ARGUMENT;
    Enc28j60Driver* self = const_cast<Enc28j60Driver*>(this);
    Status status = self->writeControlRegister(kMiRegAdr, phy_register);
    status = chain(status, self->writeControlRegister(kMiCmd, 0x01u));   // MIIRD
    if (status != NB_OK) return status;

    status = self->waitForMiiIdle();
    if (status != NB_OK) return status;
    status = self->writeControlRegister(kMiCmd, 0x00u);
    if (status != NB_OK) return status;

    uint8_t low = 0, high = 0;
    status = readControlRegister(kMiRdL, &low);
    status = chain(status, readControlRegister(kMiRdH, &high));
    if (status != NB_OK) return status;
    *value = static_cast<uint16_t>(low | (static_cast<uint16_t>(high) << 8));
    return NB_OK;
  }

  Status writePhy(uint8_t phy_register, uint16_t value) {
    Status status = writeControlRegister(kMiRegAdr, phy_register);
    status = chain(status, writeControlRegister(kMiWrL, static_cast<uint8_t>(value)));
    // Writing the high byte starts the transaction, so it must come last.
    status = chain(status, writeControlRegister(kMiWrH,
                                                static_cast<uint8_t>(value >> 8)));
    if (status != NB_OK) return status;
    return waitForMiiIdle();
  }

 private:
  // The probe reports the datasheet address, which is the low five bits of the
  // encoded register identifier the driver uses internally.
  Status emit(ProbeVisitor visit, void* context, const char* name,
              uint8_t reg, uint16_t datasheet_address) const {
    uint8_t value = 0;
    const Status status = readControlRegister(reg, &value);
    if (status == NB_OK) {
      visit(RegisterProbe(name, datasheet_address, value, 1), context);
    }
    return status;
  }

  Status emitPair(ProbeVisitor visit, void* context, const char* name,
                  uint8_t low_register, uint16_t datasheet_address) const {
    uint8_t low = 0, high = 0;
    Status status = readControlRegister(low_register, &low);
    status = chain(status, readControlRegister(
                               static_cast<uint8_t>(low_register + 1u), &high));
    if (status == NB_OK) {
      visit(RegisterProbe(name, datasheet_address,
                          static_cast<uint32_t>(low) |
                              (static_cast<uint32_t>(high) << 8),
                          2),
            context);
    }
    return status;
  }

  static const char* statusText(uint8_t estat) {
    if ((estat & 0x01u) == 0u) return NB_TEXT("CLOCK NOT READY");
    if ((estat & 0x02u) != 0u) return NB_TEXT("transmit aborted");
    if ((estat & 0x40u) != 0u) return NB_TEXT("receive busy");
    return NB_TEXT("ready");
  }

  static const char* interruptText(uint8_t eir) {
    if ((eir & 0x01u) != 0u) return NB_TEXT("RECEIVE OVERFLOW - frames dropped");
    if ((eir & 0x02u) != 0u) return NB_TEXT("transmit error");
    if ((eir & 0x40u) != 0u) return NB_TEXT("packet waiting");
    return NB_TEXT("nothing pending");
  }

  // SPI instructions
  static const uint8_t kCmdReadControl = 0x00;
  static const uint8_t kCmdReadBuffer = 0x3A;
  static const uint8_t kCmdWriteControl = 0x40;
  static const uint8_t kCmdWriteBuffer = 0x7A;
  static const uint8_t kCmdBitFieldSet = 0x80;
  static const uint8_t kCmdBitFieldClear = 0xA0;
  static const uint8_t kCmdSystemReset = 0xFF;

  static const uint8_t kAddressMask = 0x1F;
  static const uint8_t kBankMask = 0x60;
  static const uint8_t kMacMiiFlag = 0x80;

  // Registers, encoded as (mac_mii << 7) | (bank << 5) | address.
  static const uint8_t kErdPtL = 0x00;
  static const uint8_t kEwrPtL = 0x02;
  static const uint8_t kEtxStL = 0x04;
  static const uint8_t kEtxNdL = 0x06;
  static const uint8_t kErxStL = 0x08;
  static const uint8_t kErxNdL = 0x0A;
  static const uint8_t kErxRdPtL = 0x0C;

  static const uint8_t kErxFCon = 0x38;   // bank 1, 0x18
  static const uint8_t kEPktCnt = 0x39;   // bank 1, 0x19

  static const uint8_t kMaCon1 = 0xC0;    // bank 2, 0x00, MAC
  static const uint8_t kMaCon3 = 0xC2;
  static const uint8_t kMaCon4 = 0xC3;
  static const uint8_t kMaBbIpg = 0xC4;
  static const uint8_t kMaIpgL = 0xC6;
  static const uint8_t kMaIpgH = 0xC7;
  static const uint8_t kMaMxFlL = 0xCA;
  static const uint8_t kMaMxFlH = 0xCB;
  static const uint8_t kMiCmd = 0xD2;     // bank 2, 0x12, MII
  static const uint8_t kMiRegAdr = 0xD4;
  static const uint8_t kMiWrL = 0xD6;
  static const uint8_t kMiWrH = 0xD7;
  static const uint8_t kMiRdL = 0xD8;
  static const uint8_t kMiRdH = 0xD9;

  static const uint8_t kMaAdr5 = 0xE0;    // bank 3, 0x00, MAC
  static const uint8_t kMaAdr6 = 0xE1;
  static const uint8_t kMaAdr3 = 0xE2;
  static const uint8_t kMaAdr4 = 0xE3;
  static const uint8_t kMaAdr1 = 0xE4;
  static const uint8_t kMaAdr2 = 0xE5;
  static const uint8_t kMiStat = 0xEA;    // bank 3, 0x0A, MII
  static const uint8_t kERevId = 0x72;    // bank 3, 0x12, ETH

  // Present in every bank, so no bank switch is needed.
  static const uint8_t kEir = 0x1C;
  static const uint8_t kEStat = 0x1D;
  static const uint8_t kEcon2 = 0x1E;
  static const uint8_t kEcon1 = 0x1F;

  static const uint8_t kEcon1RxEn = 0x04;
  static const uint8_t kEcon1TxRts = 0x08;
  static const uint8_t kEcon1TxRst = 0x80;
  static const uint8_t kEcon2PktDec = 0x40;
  static const uint8_t kEStatClkRdy = 0x01;
  static const uint8_t kEirTxIf = 0x08;
  static const uint8_t kEirTxErIf = 0x02;
  static const uint8_t kEirRxErIf = 0x01;

  // PHY registers
  static const uint8_t kPhCon1 = 0x00;
  static const uint8_t kPhCon2 = 0x10;
  static const uint8_t kPhStat2 = 0x11;
  static const uint8_t kPhLcon = 0x14;

  // Buffer layout. The receive window has to start at 0 to dodge errata 5, and
  // it gets the lion's share of the 8 KB because frames arrive unbidden.
  static const uint16_t kRxStart = 0x0000;
  static const uint16_t kRxEnd = 0x19FF;
  static const uint16_t kTxStart = 0x1A00;
  static const uint16_t kTxEnd = 0x1FFF;

  Status selectBank(uint8_t reg) {
    // The four common registers live in every bank; switching for them would
    // waste two SPI frames per access.
    const uint8_t address = static_cast<uint8_t>(reg & kAddressMask);
    if (address >= 0x1Bu) return NB_OK;

    const uint8_t bank = static_cast<uint8_t>((reg & kBankMask) >> 5);
    if (bank == current_bank_) return NB_OK;

    Status status = bitFieldClear(kEcon1, 0x03u);
    status = chain(status, bitFieldSet(kEcon1, bank));
    if (status == NB_OK) current_bank_ = bank;
    return status;
  }

  // The bit-field instructions only work on the Ethernet registers, never on
  // the MAC or MII ones - the datasheet is explicit about it.
  Status bitFieldSet(uint8_t reg, uint8_t mask) {
    Status status = selectBank(reg);
    if (status != NB_OK) return status;
    const uint8_t frame[2] = {
        static_cast<uint8_t>(kCmdBitFieldSet | (reg & kAddressMask)), mask};
    SpiSelection selection(bus_.spi, bus_.chip_select);
    return selection.transfer(frame, 0, 2);
  }

  Status bitFieldClear(uint8_t reg, uint8_t mask) {
    Status status = selectBank(reg);
    if (status != NB_OK) return status;
    const uint8_t frame[2] = {
        static_cast<uint8_t>(kCmdBitFieldClear | (reg & kAddressMask)), mask};
    SpiSelection selection(bus_.spi, bus_.chip_select);
    return selection.transfer(frame, 0, 2);
  }

  // Pointer registers come in low/high pairs at consecutive addresses.
  Status writeRegisterPair(uint8_t low_register, uint16_t value) {
    Status status = writeControlRegister(low_register, static_cast<uint8_t>(value));
    return chain(status, writeControlRegister(static_cast<uint8_t>(low_register + 1u),
                                              static_cast<uint8_t>(value >> 8)));
  }

  Status readBufferMemory(uint8_t* data, uint16_t length) const {
    const uint8_t instruction = kCmdReadBuffer;
    SpiSelection selection(bus_.spi, bus_.chip_select);
    const Status status = selection.transfer(&instruction, 0, 1);
    return chain(status, selection.transfer(0, data, length));
  }

  Status writeBufferMemory(const uint8_t* data, size_t length) {
    const uint8_t instruction = kCmdWriteBuffer;
    SpiSelection selection(bus_.spi, bus_.chip_select);
    const Status status = selection.transfer(&instruction, 0, 1);
    return chain(status, selection.transfer(data, 0, length));
  }

  Status waitForMiiIdle() {
    Deadline deadline(bus_.clock, 20);
    while (!deadline.expired()) {
      uint8_t mistat = 0;
      const Status status = readControlRegister(kMiStat, &mistat);
      if (status != NB_OK) return status;
      if ((mistat & 0x01u) == 0u) return NB_OK;   // BUSY
      bus_.clock.waitUs(50);
    }
    return NB_TIMEOUT;
  }

  Status configureBuffers() {
    Status status = writeRegisterPair(kErxStL, kRxStart);
    status = chain(status, writeRegisterPair(kErxNdL, kRxEnd));
    status = chain(status, writeRegisterPair(kErdPtL, kRxStart));
    status = chain(status, writeRegisterPair(kErxRdPtL, kRxEnd));   // odd, errata 14
    status = chain(status, writeRegisterPair(kEtxStL, kTxStart));
    return chain(status, writeRegisterPair(kEtxNdL, kTxEnd));
  }

  Status configureFilter(const Enc28j60Filter& filter) {
    if (filter.promiscuous) return writeControlRegister(kErxFCon, 0x00u);
    uint8_t value = 0;
    if (filter.unicast) value |= 0x80u;    // UCEN
    if (filter.require_crc) value |= 0x20u;// CRCEN
    if (filter.multicast) value |= 0x02u;  // MCEN
    if (filter.broadcast) value |= 0x01u;  // BCEN
    return writeControlRegister(kErxFCon, value);
  }

  Status configureMac(const MacAddress& address, bool full_duplex) {
    // MACON1: enable reception, and in full duplex also honour pause frames.
    uint8_t macon1 = 0x01u;                              // MARXEN
    if (full_duplex) macon1 |= 0x0Cu;                    // TXPAUS | RXPAUS
    Status status = writeControlRegister(kMaCon1, macon1);

    // MACON3: pad short frames to 60 bytes and append the CRC, so the caller
    // never has to think about either; check the length field as well.
    uint8_t macon3 = 0x32u;                              // PADCFG=001, TXCRCEN, FRMLNEN
    if (full_duplex) macon3 |= 0x01u;                    // FULDPX
    status = chain(status, writeControlRegister(kMaCon3, macon3));
    status = chain(status, writeControlRegister(kMaCon4, 0x40u));    // DEFER

    status = chain(status, writeControlRegister(
        kMaMxFlL, static_cast<uint8_t>(NIUSBUS_ENC28J60_MAX_FRAME)));
    status = chain(status, writeControlRegister(
        kMaMxFlH, static_cast<uint8_t>(NIUSBUS_ENC28J60_MAX_FRAME >> 8)));

    // Inter-packet gaps. The datasheet gives one set of magic numbers for each
    // duplex mode and no way to derive them.
    status = chain(status, writeControlRegister(kMaBbIpg, full_duplex ? 0x15u : 0x12u));
    status = chain(status, writeControlRegister(kMaIpgL, 0x12u));
    if (!full_duplex) {
      status = chain(status, writeControlRegister(kMaIpgH, 0x0Cu));
    }
    return chain(status, setMac(address));
  }

  Status configurePhy(bool full_duplex) {
    // The ENC28J60 has no auto-negotiation: whatever you set here has to match
    // what the switch on the other end decided, and switches default to half
    // duplex against a 10BASE-T-only partner.
    Status status = writePhy(kPhCon1, full_duplex ? 0x0100u : 0x0000u);
    if (!full_duplex) {
      // HDLDIS stops the PHY looping transmitted frames back into the receiver.
      status = chain(status, writePhy(kPhCon2, 0x0100u));
    }
    return status;
  }

  Enc28j60Bus bus_;
  EthDiagnostics diagnostics_;
  uint8_t current_bank_;
  uint16_t next_packet_;
  uint8_t revision_;
};

}  // namespace niusbus

#endif  // NIUSBUS_ENC28J60_H
