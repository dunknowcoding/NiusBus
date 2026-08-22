// niusbus/Rs485.h - half-duplex RS-485 over any UART.
//
// RS-485 puts one differential pair to work in both directions, so exactly one
// node may drive the line at a time. The transceiver has two enables:
//
//   DE  (Driver Enable)   active HIGH - turns the transmitter on
//   RE  (Receiver Enable) active LOW  - turns the receiver on
//
// Boards this drives, with the labels printed on them:
//
//   MAX485 / MAX3485 / SP3485 breakout
//       Silkscreen: VCC A B GND | RO RE DE DI VCC GND
//       Two MCU pins, or jumper RE to DE and use one.
//   XY-017, XY-K485 and most "automatic flow control" boards
//       Silkscreen: VCC GND TXD RXD | A B  - no enable pin at all.
//   Isolated modules with a B0505S brick
//       Silkscreen: VCC GND RXD TXD EN | A B  - EN behaves like DE+RE tied.
//
// A is the non-inverting line (also printed D+ or TR+), B the inverting one
// (D-, TR-). Swapping them is the second most common wiring fault, after
// forgetting the 120 ohm terminator at each end of a long run.

#ifndef NIUSBUS_RS485_H
#define NIUSBUS_RS485_H

#include "Adapters.h"
#include "Probe.h"

namespace niusbus {

enum Rs485Direction : uint8_t {
  RS485_SEPARATE_ENABLES,  // DE and RE go to two MCU pins
  RS485_SHARED_ENABLE,     // DE and RE jumpered together, driven from one pin
  RS485_AUTO_DIRECTION     // the board switches itself; no MCU pin involved
};

inline const char* toString(Rs485Direction direction) {
  switch (direction) {
    case RS485_SEPARATE_ENABLES: return "separate DE/RE";
    case RS485_SHARED_ENABLE:    return "shared DE+RE";
    case RS485_AUTO_DIRECTION:   return "automatic";
  }
  return "unknown";
}

// --- Wiring -----------------------------------------------------------------

struct Rs485Wiring {
  SerialPort port;
  DigitalOut driver_enable;     // silkscreen DE (or the shared DE+RE / EN pin)
  DigitalOut receiver_enable;   // silkscreen RE
  Rs485Direction direction;
  bool de_active_high;          // true for every transceiver in the list above
  bool re_active_low;           // true for every transceiver in the list above
  bool listen_while_idle;       // keep the receiver on between transmissions

  // Discard anything sitting in the receive buffer once a transmission ends.
  //
  // Boards that switch direction automatically have no way to mute their own
  // receiver, so every byte you send comes straight back. Left in place it
  // becomes the "reply" to the request that produced it, and a Modbus master
  // reads its own request back as a corrupt frame. Boards with a real RE pin
  // do not echo, because the driver holds the receiver off while transmitting.
  bool suppress_echo;

  // Hold the line quiet for one inter-frame gap between one transmission and
  // the next. Modbus RTU requires 3.5 character times of silence to delimit a
  // frame, and a master that polls back-to-back without it will be ignored by
  // strict slaves.
  bool enforce_frame_gap;

  // Guard time after the UART reports the last byte gone, before the driver is
  // switched off. Zero lets the library derive it from the baud rate, which is
  // right unless your core's flush() returns early.
  uint32_t turnaround_us;

  Rs485Wiring()
      : direction(RS485_AUTO_DIRECTION), de_active_high(true),
        re_active_low(true), listen_while_idle(true), suppress_echo(false),
        enforce_frame_gap(true), turnaround_us(0) {}

  bool valid() const {
    if (!port.valid()) return false;
    if (direction == RS485_AUTO_DIRECTION) return true;
    if (!driver_enable.valid()) return false;
    if (direction == RS485_SEPARATE_ENABLES && !receiver_enable.valid()) {
      return false;
    }
    return true;
  }
};

// --- Wiring builders --------------------------------------------------------

// MAX485 / MAX3485 / SP3485 breakout with DE and RE on separate MCU pins.
//   port  the UART plus its clock, from platform::serialPort(stream, baud)
//   de    the pin wired to DE, driver enable, active HIGH
//   re    the pin wired to RE, receiver enable, active LOW
inline Rs485Wiring rs485SeparateEnables(const SerialPort& port, const DigitalOut& de,
                                        const DigitalOut& re) {
  Rs485Wiring wiring;
  wiring.port = port;
  wiring.driver_enable = de;
  wiring.receiver_enable = re;
  wiring.direction = RS485_SEPARATE_ENABLES;
  return wiring;
}

// The same breakout with RE soldered to DE, so one pin drives both:
// HIGH transmits, LOW listens.
inline Rs485Wiring rs485SharedEnable(const SerialPort& port,
                                     const DigitalOut& de_re) {
  Rs485Wiring wiring;
  wiring.port = port;
  wiring.driver_enable = de_re;
  wiring.direction = RS485_SHARED_ENABLE;
  return wiring;
}

// XY-017 and other automatic-direction boards: nothing to control.
//
// Echo suppression is on by default here. These boards cannot mute their own
// receiver, so without it every transmission is read straight back.
inline Rs485Wiring rs485AutoDirection(const SerialPort& port) {
  Rs485Wiring wiring;
  wiring.port = port;
  wiring.direction = RS485_AUTO_DIRECTION;
  wiring.suppress_echo = true;
  return wiring;
}

// --- Driver -----------------------------------------------------------------

class Rs485Driver : public HalfDuplexTransport {
 public:
  explicit Rs485Driver(const Rs485Wiring& wiring)
      : wiring_(wiring), last_activity_us_(0), transmitting_(false) {}

  // Puts the transceiver in its idle (listening) state. Call once in setup().
  Status begin() {
    if (!wiring_.valid()) return NB_INVALID_ARGUMENT;
    listen();
    return NB_OK;
  }

  // Sends every byte, waits for the last stop bit to leave the wire, then hands
  // the line back to the receiver. On return it is safe for the peer to answer.
  Status transmit(ConstBuffer payload) {
    if (!payload.valid()) return NB_INVALID_ARGUMENT;
    if (!wiring_.valid()) return NB_INVALID_ARGUMENT;

    // Modbus RTU delimits frames by silence, so a new one may not start until
    // the line has been quiet for 3.5 character times. Waiting here rather
    // than in the protocol layer keeps every user of the transport honest.
    if (wiring_.enforce_frame_gap) awaitFrameGap();

    // Anything still in the receive buffer is an echo or a stale reply; it must
    // not be mistaken for the answer to the request we are about to send.
    drain();
    talk();

    const ByteStream& stream = wiring_.port.stream;
    size_t sent = 0;
    Deadline deadline(wiring_.port.clock, writeTimeoutMs(payload.size));
    while (sent < payload.size) {
      const size_t written =
          stream.write(payload.data + sent, payload.size - sent, stream.context);
      if (written == 0) {
        if (deadline.expired()) { listen(); return NB_TIMEOUT; }
        wiring_.port.clock.waitUs(100);
        continue;
      }
      sent += written;
    }

    stream.flush(stream.context);
    // flush() means "the FIFO is empty" on some cores and "the shift register is
    // empty" on others. One extra character time covers the difference; drop the
    // driver too early and the peer sees a truncated last byte.
    wiring_.port.clock.waitUs(turnaroundUs());
    listen();

    // On an automatic-direction board our own transmission has just landed in
    // the receive buffer. Take out whatever is there now - and only what is
    // there now, with no waiting, so a quick reply cannot be swallowed by a
    // board that turns out not to echo after all.
    if (wiring_.suppress_echo) drain();

    last_activity_us_ = wiring_.port.clock.nowUs();
    return NB_OK;
  }

  // Waits up to `timeout_ms` for the first byte, then keeps reading until the
  // line has been silent for one inter-frame gap or the buffer is full.
  // Returns kTimeout only when nothing at all arrived.
  Status receive(MutableBuffer payload, size_t* bytes_read, uint32_t timeout_ms) {
    if (!payload.valid() || bytes_read == 0) return NB_INVALID_ARGUMENT;
    listen();
    *bytes_read = 0;

    const ByteStream& stream = wiring_.port.stream;
    const Clock& clock = wiring_.port.clock;
    const uint32_t gap_us = wiring_.port.frameGapUs();

    Deadline first_byte(clock, timeout_ms);
    while (stream.available(stream.context) == 0) {
      if (first_byte.expired()) return NB_TIMEOUT;
      clock.waitUs(50);
    }

    uint32_t last_byte_us = clock.nowUs();
    while (*bytes_read < payload.size) {
      const size_t got = stream.read(payload.data + *bytes_read,
                                     payload.size - *bytes_read, stream.context);
      if (got != 0) {
        *bytes_read += got;
        last_byte_us = clock.nowUs();
        continue;
      }
      if (elapsed(last_byte_us, clock.nowUs(), gap_us)) break;   // frame finished
      clock.waitUs(20);
    }
    last_activity_us_ = clock.nowUs();
    return NB_OK;
  }

  // Reads exactly `payload.size` bytes, which is what a protocol does once it
  // knows how long the answer must be. Much faster than waiting for silence.
  Status receiveExactly(MutableBuffer payload, uint32_t timeout_ms) {
    if (!payload.valid()) return NB_INVALID_ARGUMENT;
    listen();

    const ByteStream& stream = wiring_.port.stream;
    const Clock& clock = wiring_.port.clock;
    size_t received = 0;
    Deadline deadline(clock, timeout_ms);

    while (received < payload.size) {
      const size_t got = stream.read(payload.data + received,
                                     payload.size - received, stream.context);
      if (got != 0) {
        received += got;
        continue;
      }
      if (deadline.expired()) return NB_TIMEOUT;
      clock.waitUs(50);
    }
    last_activity_us_ = clock.nowUs();
    return NB_OK;
  }

  void drain() {
    const ByteStream& stream = wiring_.port.stream;
    uint8_t scratch[16];
    while (stream.available(stream.context) != 0) {
      if (stream.read(scratch, sizeof(scratch), stream.context) == 0) break;
    }
  }

  // Blocks until the line has been quiet for one inter-frame gap. Modbus RTU
  // requires this silence before a new request may start.
  void waitForIdleLine() {
    const ByteStream& stream = wiring_.port.stream;
    const Clock& clock = wiring_.port.clock;
    const uint32_t gap_us = wiring_.port.frameGapUs();
    uint32_t quiet_since = clock.nowUs();
    while (!elapsed(quiet_since, clock.nowUs(), gap_us)) {
      if (stream.available(stream.context) != 0) {
        drain();
        quiet_since = clock.nowUs();
      }
    }
  }

  // -- Debugging -------------------------------------------------------------

  // RS-485 has no registers to read, so the self-test checks the two things
  // that can be checked without a peer: that the wiring description is
  // complete, and that the line is not stuck.
  //
  // A line held at a constant level by a driver that never releases it is the
  // classic multi-drop failure, and it looks from here like a peer that never
  // answers. `listen_ms` is how long to watch for that.
  Status selfTest(SelfTestResult* out, uint32_t listen_ms = 100) {
    if (out == 0) return NB_INVALID_ARGUMENT;
    *out = SelfTestResult();

    out->stage = PROBE_STAGE_WIRING;
    if (!wiring_.port.valid()) {
      out->fail(PROBE_STAGE_WIRING, NB_INVALID_ARGUMENT,
                NB_TEXT("the stream or clock adapter is not set up"));
      return NB_OK;
    }
    if (wiring_.direction != RS485_AUTO_DIRECTION &&
        !wiring_.driver_enable.valid()) {
      out->fail(PROBE_STAGE_WIRING, NB_INVALID_ARGUMENT,
                NB_TEXT("this wiring mode needs a DE pin and none was given"));
      return NB_OK;
    }
    if (wiring_.direction == RS485_SEPARATE_ENABLES &&
        !wiring_.receiver_enable.valid()) {
      out->fail(PROBE_STAGE_WIRING, NB_INVALID_ARGUMENT,
                NB_TEXT("separate-enable wiring needs an RE pin and none was given"));
      return NB_OK;
    }

    out->stage = PROBE_STAGE_CONFIG;
    if (wiring_.port.baud_rate == 0u) {
      out->fail(PROBE_STAGE_CONFIG, NB_INVALID_ARGUMENT,
                NB_TEXT("no baud rate was given, so the turnaround and end-of-frame "
                        "timings cannot be derived"));
      return NB_OK;
    }

    // Watch the line. Continuous traffic when nothing should be talking means
    // a stuck driver or a peer babbling at the wrong baud rate.
    out->stage = PROBE_STAGE_LINK;
    listen();
    drain();

    const ByteStream& stream = wiring_.port.stream;
    const Clock& clock = wiring_.port.clock;
    Deadline deadline(clock, listen_ms);
    uint16_t bytes_seen = 0;
    while (!deadline.expired()) {
      uint8_t scratch[16];
      const size_t got = stream.read(scratch, sizeof(scratch), stream.context);
      bytes_seen = static_cast<uint16_t>(bytes_seen + got);
      clock.waitUs(200);
    }

    if (bytes_seen > 64u) {
      out->fail(PROBE_STAGE_LINK, NB_BUS_ERROR,
                NB_TEXT("the line is never idle - another node is stuck transmitting, "
                        "or a peer is running at a different baud rate"));
      return NB_OK;
    }

    out->pass();
    return NB_OK;
  }

  bool transmitting() const { return transmitting_; }
  const SerialPort& port() const { return wiring_.port; }

 private:
  // Blocks until one inter-frame gap has passed since the line last carried a
  // byte. Returns at once when that much time has already gone by, which is
  // the usual case in a loop that does anything else between polls.
  void awaitFrameGap() {
    const Clock& clock = wiring_.port.clock;
    const uint32_t gap_us = wiring_.port.frameGapUs();
    while (!elapsed(last_activity_us_, clock.nowUs(), gap_us)) {
      clock.waitUs(20);
    }
  }

  uint32_t turnaroundUs() const {
    if (wiring_.turnaround_us != 0) return wiring_.turnaround_us;
    const uint32_t one_char = wiring_.port.charTimeUs();
    return (one_char < 100u) ? 100u : one_char;
  }

  uint32_t writeTimeoutMs(size_t length) const {
    // Generous: the whole payload at the configured baud rate, plus 100 ms.
    const uint32_t per_byte_us = wiring_.port.charTimeUs();
    return 100u + static_cast<uint32_t>(((length + 1u) * per_byte_us) / 1000u);
  }

  void talk() {
    if (wiring_.direction == RS485_AUTO_DIRECTION) {
      transmitting_ = true;
      return;
    }
    if (wiring_.direction == RS485_SEPARATE_ENABLES) {
      // Disable the receiver first so the driver never fights our own echo.
      wiring_.receiver_enable.set(!wiring_.re_active_low);
    }
    wiring_.driver_enable.set(wiring_.de_active_high);
    transmitting_ = true;
  }

  void listen() {
    if (wiring_.direction == RS485_AUTO_DIRECTION) {
      transmitting_ = false;
      return;
    }
    wiring_.driver_enable.set(!wiring_.de_active_high);
    if (wiring_.direction == RS485_SEPARATE_ENABLES) {
      const bool enabled = wiring_.listen_while_idle;
      wiring_.receiver_enable.set(enabled ? wiring_.re_active_low
                                          : !wiring_.re_active_low);
    }
    transmitting_ = false;
  }

  Rs485Wiring wiring_;
  uint32_t last_activity_us_;   // when the line last carried a byte
  bool transmitting_;
};

}  // namespace niusbus

#endif  // NIUSBUS_RS485_H
