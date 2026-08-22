// niusbus/Adapters.h — the hardware seam.
//
// Every driver in this library talks to the world through the four small
// function-pointer structs below. Nothing here knows about Arduino, so the same
// driver code runs on an Uno, on an ESP-IDF project, or in a host-side unit test.
// niusbus/Platform.h supplies ready-made Arduino implementations.

#ifndef NIUSBUS_ADAPTERS_H
#define NIUSBUS_ADAPTERS_H

#include "Core.h"

namespace niusbus {

// ─── Clock ───────────────────────────────────────────────────────────────────
// Timeouts are measured against a real clock, never by counting delay() calls,
// so they stay correct whatever else the sketch is doing.

struct Clock {
  uint32_t (*millis)(void* ctx);
  uint32_t (*micros)(void* ctx);
  void (*delayMicros)(uint32_t us, void* ctx);
  void* context;

  Clock() : millis(0), micros(0), delayMicros(0), context(0) {}

  bool valid() const { return millis != 0 && micros != 0 && delayMicros != 0; }

  uint32_t nowMs() const { return millis(context); }
  uint32_t nowUs() const { return micros(context); }
  void waitUs(uint32_t us) const { delayMicros(us, context); }
  void waitMs(uint32_t ms) const {
    // Split so a 32-bit microsecond counter cannot overflow mid-wait.
    while (ms >= 10u) { delayMicros(10000u, context); ms -= 10u; }
    if (ms != 0u) delayMicros(ms * 1000u, context);
  }
};

// A deadline you can carry into a helper without recomputing the base time.
class Deadline {
 public:
  Deadline(const Clock& clock, uint32_t timeout_ms)
      : clock_(&clock), start_(clock.nowMs()), span_(timeout_ms) {}

  bool expired() const { return elapsed(start_, clock_->nowMs(), span_); }
  uint32_t remainingMs() const {
    const uint32_t used = clock_->nowMs() - start_;
    return (used >= span_) ? 0u : (span_ - used);
  }
  void restart() { start_ = clock_->nowMs(); }

 private:
  const Clock* clock_;
  uint32_t start_;
  uint32_t span_;
};

// ─── Digital lines ───────────────────────────────────────────────────────────

struct DigitalOut {
  void (*write)(bool level, void* ctx);
  void* context;

  DigitalOut() : write(0), context(0) {}

  bool valid() const { return write != 0; }
  void set(bool level) const { if (write) write(level, context); }
  void high() const { set(true); }
  void low() const { set(false); }
};

struct DigitalIn {
  bool (*read)(void* ctx);
  void* context;

  DigitalIn() : read(0), context(0) {}

  bool valid() const { return read != 0; }
  bool get() const { return read != 0 && read(context); }
};

// ─── SPI ─────────────────────────────────────────────────────────────────────
// `beginTransaction`/`endTransaction` bracket a whole chip conversation, so a
// multi-part transfer (header, then payload) stays atomic against other SPI
// users. `transfer` may be called any number of times in between; passing a
// null `tx` clocks out 0x00, passing a null `rx` discards the reply.

struct SpiBus {
  void (*beginTransaction)(void* ctx);
  void (*endTransaction)(void* ctx);
  bool (*transfer)(const uint8_t* tx, uint8_t* rx, size_t length, void* ctx);
  void* context;

  SpiBus() : beginTransaction(0), endTransaction(0), transfer(0), context(0) {}

  bool valid() const { return transfer != 0; }
};

// RAII-ish helper used by the SPI drivers: asserts CS on construction and
// releases it on destruction, so no early return can leave the bus held.
class SpiSelection {
 public:
  SpiSelection(const SpiBus& bus, const DigitalOut& chip_select)
      : bus_(bus), chip_select_(chip_select) {
    if (bus_.beginTransaction) bus_.beginTransaction(bus_.context);
    chip_select_.low();
  }

  ~SpiSelection() {
    chip_select_.high();
    if (bus_.endTransaction) bus_.endTransaction(bus_.context);
  }

  Status transfer(const uint8_t* tx, uint8_t* rx, size_t length) const {
    if (length == 0) return NB_OK;
    return bus_.transfer(tx, rx, length, bus_.context) ? NB_OK : NB_IO_ERROR;
  }

 private:
  SpiSelection(const SpiSelection&);
  SpiSelection& operator=(const SpiSelection&);

  const SpiBus& bus_;
  const DigitalOut& chip_select_;
};

// ─── Byte stream (UART / socket) ─────────────────────────────────────────────
// Block oriented on purpose: reading one byte at a time through a function
// pointer is what makes naive RS-485 code drop characters above 19200 baud.
// `read` is non-blocking and returns however many bytes were already buffered.

struct ByteStream {
  size_t (*write)(const uint8_t* data, size_t length, void* ctx);
  size_t (*read)(uint8_t* data, size_t capacity, void* ctx);
  size_t (*available)(void* ctx);
  void (*flush)(void* ctx);   // block until the last bit has left the shift register
  void* context;

  ByteStream() : write(0), read(0), available(0), flush(0), context(0) {}

  bool valid() const { return write != 0 && read != 0 && available != 0 && flush != 0; }
};

// ─── Combined UART bundle ────────────────────────────────────────────────────
// Serial protocols need the stream and a clock together; passing one struct
// keeps the driver constructors short.

struct SerialPort {
  ByteStream stream;
  Clock clock;
  uint32_t baud_rate;   // used to derive Modbus character times; 0 = unknown

  SerialPort() : baud_rate(0) {}

  bool valid() const { return stream.valid() && clock.valid(); }

  // Duration of one 11-bit character (start + 8 data + parity/stop) in µs.
  uint32_t charTimeUs() const {
    if (baud_rate == 0) return 1146u;               // assume 9600 baud
    if (baud_rate > 19200u) return 500u;            // Modbus spec: fixed 750 µs / 1.75 ms above 19200
    return (11u * 1000000u) / baud_rate;
  }

  // Modbus RTU inter-frame silence (3.5 characters, floored per the spec).
  uint32_t frameGapUs() const {
    if (baud_rate > 19200u) return 1750u;
    return (charTimeUs() * 7u) / 2u;
  }
};

// ─── Byte transports ─────────────────────────────────────────────────────────
// Protocol code (Modbus, the serial bridges) is written against these two
// interfaces, so the same master drives RS-485, TCP, or a loopback test double.

class HalfDuplexTransport {
 public:
  virtual ~HalfDuplexTransport() {}

  // Send the whole payload, then return with the line handed back to receive.
  virtual Status transmit(ConstBuffer payload) = 0;

  // Wait up to `timeout_ms` for the first byte, then keep reading until the
  // line has been quiet for the transport's inter-byte gap or the buffer fills.
  virtual Status receive(MutableBuffer payload, size_t* bytes_read,
                         uint32_t timeout_ms) = 0;

  // Throw away anything already buffered (stale replies from a timed-out poll).
  virtual void drain() = 0;
};

class FullDuplexTransport {
 public:
  virtual ~FullDuplexTransport() {}

  virtual Status write(ConstBuffer payload) = 0;

  // Read exactly `payload.size` bytes or fail with kTimeout.
  virtual Status readExactly(MutableBuffer payload, uint32_t timeout_ms) = 0;

  // Read whatever is available right now (0 bytes is reported as kNoData).
  virtual Status readSome(MutableBuffer payload, size_t* bytes_read) = 0;

  virtual bool connected() const = 0;
};

}  // namespace niusbus

#endif  // NIUSBUS_ADAPTERS_H
