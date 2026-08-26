// niusbus/Can.h - the CAN types and the one API both CAN drivers implement.
//
// Every CAN controller in this library - MCP2515, MCP2518FD and ESP32 TWAI -
// offers the same calls for the same jobs, so a sketch written for one runs on
// another after changing the object's type. Where a chip cannot do something,
// the call exists and returns NB_UNSUPPORTED rather than being missing.
//
//   begin(crystal_hz, bitrate_bps)                 classic CAN 2.0
//   beginCanFd(crystal_hz, nominal_bps, data_bps)  CAN FD (MCP2515: unsupported)
//   setMode(mode)
//   send(frame) / sendAndWait(frame, timeout_ms)
//   available() / receive(&frame)
//   setFilter(index, id, mask, extended)
//   acceptOnly(id, extended) / acceptAll()
//   errorCounters(&counters)
//   diagnostics(&diagnostics) / clearDiagnostics()
//   abortPendingTransmissions()
//
// Frequencies and bit rates are plain numbers in hertz and bits per second.
// The crystal is the number printed on the metal can next to the controller.

#ifndef NIUSBUS_CAN_H
#define NIUSBUS_CAN_H

#include "Adapters.h"
#include "Probe.h"

namespace niusbus {

// --- Frames -----------------------------------------------------------------

// A classic CAN 2.0 frame: an 11- or 29-bit identifier and up to 8 data bytes.
struct CanFrame {
  uint32_t id;             // 0..0x7FF, or 0..0x1FFFFFFF when extended
  uint8_t data[8];
  uint8_t length;          // 0..8
  bool extended;           // true = 29-bit identifier (IDE)
  bool remote_request;     // true = RTR: carries no data, asks a node to answer

  CanFrame() : id(0), length(0), extended(false), remote_request(false) {
    fillBytes(data, sizeof(data), 0);
  }
};

// Validates a frame without changing it. Controller drivers call this at their
// boundary so a malformed identifier or oversized payload is never silently
// put on the wire.
inline Status validateCanFrame(const CanFrame& frame) {
  if (frame.length > 8u) return NB_INVALID_ARGUMENT;
  if (frame.extended) {
    if (frame.id > 0x1FFFFFFFul) return NB_INVALID_ARGUMENT;
  } else if (frame.id > 0x7FFul) {
    return NB_INVALID_ARGUMENT;
  }
  return NB_OK;
}

// Strict builder for code that accepts values from configuration or a network.
// Unlike the convenience builders below, this never masks an identifier or
// clamps a payload. The output is unchanged when validation fails.
inline Status makeCanFrame(uint32_t id, const uint8_t* payload, uint8_t size,
                           bool extended, CanFrame* out) {
  if (out == 0 || size > 8u || (size != 0u && payload == 0)) {
    return NB_INVALID_ARGUMENT;
  }
  CanFrame candidate;
  candidate.id = id;
  candidate.length = size;
  candidate.extended = extended;
  if (payload != 0) copyBytes(candidate.data, payload, size);
  const Status status = validateCanFrame(candidate);
  if (status == NB_OK) *out = candidate;
  return status;
}

// Builds an 11-bit data frame.
//   id      0..0x7FF
//   payload up to 8 bytes; anything longer is clamped
//   size    number of bytes in `payload`
//
//   uint8_t data[3] = {1, 2, 3};
//   CanFrame frame = canFrame(0x123, data, 3);
inline CanFrame canFrame(uint16_t id, const uint8_t* payload, uint8_t size) {
  CanFrame frame;
  frame.id = id & 0x7FFu;
  frame.length = (size > 8u) ? 8u : size;
  if (payload) copyBytes(frame.data, payload, frame.length);
  return frame;
}

// Builds a 29-bit data frame.
//   id      0..0x1FFFFFFF
//
//   CanFrame frame = canFrameExt(0x18DB33F1, data, 8);
inline CanFrame canFrameExt(uint32_t id, const uint8_t* payload, uint8_t size) {
  CanFrame frame = canFrame(0, payload, size);
  frame.id = id & 0x1FFFFFFFul;
  frame.extended = true;
  return frame;
}

// Builds a remote-request frame, which asks another node to send that
// identifier's data rather than carrying data itself.
//   requested_length  how many bytes the answer should hold, 0..8
//   extended          true for a 29-bit identifier
inline CanFrame canRemoteFrame(uint32_t id, uint8_t requested_length,
                               bool extended = false) {
  CanFrame frame;
  frame.id = extended ? (id & 0x1FFFFFFFul) : (id & 0x7FFu);
  frame.length = (requested_length > 8u) ? 8u : requested_length;
  frame.extended = extended;
  frame.remote_request = true;
  return frame;
}

// --- Controller mode --------------------------------------------------------

enum CanMode : uint8_t {
  CAN_NORMAL,        // take part in the bus: transmit and acknowledge
  CAN_LISTEN_ONLY,   // receive without acknowledging - safe on a live bus
  CAN_LOOPBACK,      // internal self-test; nothing reaches the wire
  CAN_SLEEP,
  CAN_CONFIG
};

inline const char* toString(CanMode mode) {
  switch (mode) {
    case CAN_NORMAL:      return "normal";
    case CAN_LISTEN_ONLY: return "listen-only";
    case CAN_LOOPBACK:    return "loopback";
    case CAN_SLEEP:       return "sleep";
    case CAN_CONFIG:      return "configuration";
  }
  return "unknown";
}

// --- Error state ------------------------------------------------------------

// A CAN node counts its own faults. Reading these is the single most useful
// diagnostic when a bus "does not work": a transmit count stuck at 128 means
// nobody is acknowledging - wrong bit rate, missing 120 ohm terminator, or
// CANH and CANL swapped.
struct CanErrorCounters {
  uint8_t transmit_errors;   // TEC
  uint8_t receive_errors;    // REC
  bool error_warning;        // either counter has reached 96
  bool error_passive;        // either counter has reached 128
  bool bus_off;              // 256 transmit errors: the node left the bus
  bool rx_overflow;          // a frame was dropped, the buffers were full

  CanErrorCounters()
      : transmit_errors(0), receive_errors(0), error_warning(false),
        error_passive(false), bus_off(false), rx_overflow(false) {}

  bool healthy() const { return !error_warning && !error_passive && !bus_off; }
};

// --- Bus errors -------------------------------------------------------------
//
// Status says what a call did. CanBusError says what the bus did, which is
// what you actually need when frames are going missing.
//
// The MCP2518FD reports the exact fault the protocol engine saw. The MCP2515
// has no such register, so its driver reports what it can work out from the
// error flags and says CAN_ERR_UNKNOWN rather than guessing.

enum CanBusError : uint8_t {
  CAN_ERR_NONE,
  CAN_ERR_NO_ACK,             // nobody acknowledged: alone on the bus, wrong
                              // bit rate, no terminator, or CANH/CANL swapped
  CAN_ERR_STUFF,              // bit-stuffing violation - almost always timing
  CAN_ERR_FORM,               // a fixed-form field had the wrong value
  CAN_ERR_CRC,                // a frame arrived corrupted
  CAN_ERR_BIT,                // the level read back differs from the one sent
  CAN_ERR_ARBITRATION_LOST,   // normal on a busy bus, not a fault on its own
  CAN_ERR_RX_OVERFLOW,        // a frame was dropped; the MCU fell behind
  CAN_ERR_TX_TIMEOUT,         // the frame was never sent and has been abandoned
  CAN_ERR_BUS_OFF,            // the node took itself off the bus
  CAN_ERR_UNKNOWN             // something went wrong; the chip cannot say what
};

inline const char* toString(CanBusError error) {
  switch (error) {
    case CAN_ERR_NONE:              return "none";
    case CAN_ERR_NO_ACK:            return "no acknowledgement";
    case CAN_ERR_STUFF:             return "bit stuffing error";
    case CAN_ERR_FORM:              return "form error";
    case CAN_ERR_CRC:               return "CRC error";
    case CAN_ERR_BIT:               return "bit error";
    case CAN_ERR_ARBITRATION_LOST:  return "arbitration lost";
    case CAN_ERR_RX_OVERFLOW:       return "receive overflow";
    case CAN_ERR_TX_TIMEOUT:        return "transmit timeout";
    case CAN_ERR_BUS_OFF:           return "bus off";
    case CAN_ERR_UNKNOWN:           return "unspecified bus error";
  }
  return "unknown";
}

// Everything a sketch needs to tell a healthy bus from a sick one, including
// the running totals that reveal slow packet loss.
struct CanDiagnostics {
  CanErrorCounters counters;
  CanBusError last_error;

  uint16_t frames_sent;
  uint16_t frames_received;
  uint16_t frames_dropped;      // receive OVERFLOW EVENTS since begin(), not
                                // frames: the MCP2515 has one sticky flag per
                                // buffer rather than a counter, so one event
                                // means at least one frame was lost and may
                                // mean hundreds. Put a sequence number in your
                                // payload if you need the true figure.
  uint16_t send_failures;       // sends abandoned after a timeout
  uint16_t error_free_messages; // MCP2518FD only; 0 on the MCP2515

  CanDiagnostics()
      : last_error(CAN_ERR_NONE), frames_sent(0), frames_received(0),
        frames_dropped(0), send_failures(0), error_free_messages(0) {}

  bool healthy() const {
    return counters.healthy() && frames_dropped == 0 && send_failures == 0;
  }

  // Share of attempted transmissions that were abandoned, in parts per
  // thousand. A steady non-zero figure means the bus is marginal even if
  // nothing has gone bus-off yet.
  uint16_t sendLossPermille() const {
    const uint32_t total = static_cast<uint32_t>(frames_sent) + send_failures;
    if (total == 0) return 0;
    return static_cast<uint16_t>((static_cast<uint32_t>(send_failures) * 1000ul) /
                                 total);
  }
};

// --- Interrupt flags --------------------------------------------------------
//
// Passed to and returned by the MCP2515's interrupt calls. The MCP2518FD has
// its own wider set in Mcp2518fd.h.

static const uint8_t CAN_INT_RX0 = 0x01;
static const uint8_t CAN_INT_RX1 = 0x02;
static const uint8_t CAN_INT_TX0 = 0x04;
static const uint8_t CAN_INT_TX1 = 0x08;
static const uint8_t CAN_INT_TX2 = 0x10;
static const uint8_t CAN_INT_ERROR = 0x20;
static const uint8_t CAN_INT_WAKEUP = 0x40;
static const uint8_t CAN_INT_MESSAGE_ERROR = 0x80;
static const uint8_t CAN_INT_ALL_RX = CAN_INT_RX0 | CAN_INT_RX1;
static const uint8_t CAN_INT_ALL_TX = CAN_INT_TX0 | CAN_INT_TX1 | CAN_INT_TX2;

// --- Controller pins --------------------------------------------------------
//
// Both controllers bring out pins beyond SPI and INT. They are not on every
// breakout - the HW-184 leaves all of them unpopulated - but the bigger boards
// and any custom PCB have them, and they are the difference between polling
// over SPI and reacting in hardware.

// What an MCP2515 RXnBF pin does. The chip has two, one per receive buffer.
enum CanBufferPinMode : uint8_t {
  CAN_PIN_DISABLED,      // high impedance; the pin is not driven at all
  CAN_PIN_RX_INTERRUPT,  // goes LOW when that receive buffer fills
  CAN_PIN_OUTPUT         // a plain digital output you drive yourself
};

// What an MCP2515 TXnRTS pin does. The chip has three, one per transmit buffer.
enum CanRequestPinMode : uint8_t {
  CAN_PIN_INPUT,         // a plain digital input you read
  CAN_PIN_TX_REQUEST     // a falling edge starts that buffer transmitting,
                         // with no SPI involved at all
};

// Which of four queues a transmit buffer joins. On a bus where a late frame is
// worse than a dropped one, put the urgent traffic in a higher class: the
// controller sends everything at CAN_PRIORITY_HIGHEST before anything below.
enum CanTransmitPriority : uint8_t {
  CAN_PRIORITY_LOWEST = 0,
  CAN_PRIORITY_LOW = 1,
  CAN_PRIORITY_HIGH = 2,
  CAN_PRIORITY_HIGHEST = 3
};

// --- Clock output -----------------------------------------------------------

enum CanClockOut : uint8_t {
  CAN_CLKOUT_OFF,
  CAN_CLKOUT_DIV1,
  CAN_CLKOUT_DIV2,
  CAN_CLKOUT_DIV4,
  CAN_CLKOUT_DIV8
};

// --- The shared driver interface --------------------------------------------
//
// Both controllers implement this, so a sketch can hold a CanDriver* and not
// care which chip is on the other end of the SPI bus.

class CanDriver {
 public:
  virtual ~CanDriver() {}

  // Classic CAN 2.0.
  //   crystal_hz   the number printed on the metal can, in hertz
  //   bitrate_bps  125000, 250000, 500000, 1000000, or anything the chip can hit
  virtual Status begin(uint32_t crystal_hz, uint32_t bitrate_bps) = 0;

  // The same, starting in a mode other than CAN_NORMAL.
  virtual Status begin(uint32_t crystal_hz, uint32_t bitrate_bps,
                       CanMode mode) = 0;

  // CAN FD. `nominal_bps` is the rate every node arbitrates at; `data_bps` is
  // the faster rate used for the payload of frames that ask for it.
  // Returns NB_UNSUPPORTED on a controller that has no CAN FD.
  virtual Status beginCanFd(uint32_t crystal_hz, uint32_t nominal_bps,
                            uint32_t data_bps) = 0;

  virtual Status setMode(CanMode mode) = 0;

  // Queues a frame. NB_NOT_READY when every transmit buffer is still busy.
  virtual Status send(const CanFrame& frame) = 0;

  // Queues a frame and blocks until another node acknowledges it, or the
  // timeout runs out. On a bus with no other node this always reports
  // NB_TIMEOUT - which is correct, not a fault.
  virtual Status sendAndWait(const CanFrame& frame, uint32_t timeout_ms = 50) = 0;

  // NB_NO_DATA when nothing is queued.
  virtual Status receive(CanFrame* frame) = 0;
  virtual bool available() = 0;

  // Hardware acceptance filtering. A bit set in `mask` means "this bit of the
  // identifier must equal the same bit of `id`"; a clear bit means "don't
  // care". An all-zero mask accepts everything.
  //
  //   setFilter(0, 0x120, 0x7F0, false);   // accepts 0x120 .. 0x12F
  virtual Status setFilter(uint8_t index, uint32_t id, uint32_t mask,
                           bool extended) = 0;

  virtual Status acceptOnly(uint32_t id, bool extended) = 0;
  virtual Status acceptAll() = 0;

  virtual Status errorCounters(CanErrorCounters* counters) = 0;

  // The error counters plus the last fault and the running frame totals.
  // This is the call to reach for when frames are going missing.
  virtual Status diagnostics(CanDiagnostics* out) = 0;

  // Zeroes the software counters and the chip's own latched error flags.
  virtual Status clearDiagnostics() = 0;

  // Drops everything queued for transmission. Use it to recover after a
  // sendAndWait() timeout, or the next frame waits behind the dead one.
  virtual Status abortPendingTransmissions() = 0;

  // Some controllers expose an explicit bus-off recovery lifecycle. Drivers
  // without one retain the common API and report NB_UNSUPPORTED.
  virtual Status recoverBusOff(uint32_t timeout_ms = 1000) {
    (void)timeout_ms;
    return NB_UNSUPPORTED;
  }
};

// --- Transceiver control pin ------------------------------------------------
//
// A CAN controller only produces logic-level TX and RX; the transceiver turns
// that into the differential pair. Every common transceiver board brings out
// one control pin, and it is nearly always why a brand-new module stays silent:
// the pin floats, the chip sits in standby, and nothing reaches CANH.
//
//   silkscreen "RS"  SN65HVD230, MCP2551: slope and standby control
//   silkscreen "S"   TJA1050, TJA1051: HIGH = silent, LOW = normal
//   silkscreen "STB" ATA6560, TJA1042, MCP2562: HIGH = standby
//   silkscreen "EN"  some isolated boards: HIGH = enabled
//
// Tie the pin to the level you want in hardware, or hand it to this class and
// call normal() once in setup().

enum CanTransceiverControl : uint8_t {
  XCVR_PIN_UNUSED,     // the pin is hard-wired on the board - nothing to do
  XCVR_STANDBY_HIGH,   // STB / S: HIGH = standby, LOW = normal
  XCVR_STANDBY_LOW,    // inverted variants: LOW = standby
  XCVR_ENABLE_HIGH,    // EN: HIGH = enabled
  XCVR_SLOPE_RS        // RS with a resistor to ground: LOW = full speed
};

class CanTransceiver {
 public:
  CanTransceiver() : mode_(XCVR_PIN_UNUSED) {}

  CanTransceiver(const DigitalOut& control_pin, CanTransceiverControl mode)
      : pin_(control_pin), mode_(mode) {}

  // Full-speed, fully participating mode. Call this in setup(), before the
  // controller starts.
  Status normal() {
    switch (mode_) {
      case XCVR_PIN_UNUSED:   return NB_OK;
      case XCVR_STANDBY_HIGH: pin_.low();  return NB_OK;
      case XCVR_STANDBY_LOW:  pin_.high(); return NB_OK;
      case XCVR_ENABLE_HIGH:  pin_.high(); return NB_OK;
      case XCVR_SLOPE_RS:     pin_.low();  return NB_OK;
    }
    return NB_UNSUPPORTED;
  }

  // Low-power state. Parts that support it still watch the bus for a wake
  // pattern, but the driver is off.
  Status standby() {
    switch (mode_) {
      case XCVR_PIN_UNUSED:   return NB_UNSUPPORTED;
      case XCVR_STANDBY_HIGH: pin_.high(); return NB_OK;
      case XCVR_STANDBY_LOW:  pin_.low();  return NB_OK;
      case XCVR_ENABLE_HIGH:  pin_.low();  return NB_OK;
      case XCVR_SLOPE_RS:     pin_.high(); return NB_OK;
    }
    return NB_UNSUPPORTED;
  }

  bool controllable() const { return mode_ != XCVR_PIN_UNUSED && pin_.valid(); }

 private:
  DigitalOut pin_;
  CanTransceiverControl mode_;
};

}  // namespace niusbus

#endif  // NIUSBUS_CAN_H
