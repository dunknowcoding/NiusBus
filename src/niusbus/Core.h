// niusbus/Core.h — status codes, buffer views and small shared helpers.
//
// Every fallible call in NiusBus returns a `Status`. Nothing throws, nothing
// allocates, and no call blocks longer than the timeout you hand it.

#ifndef NIUSBUS_CORE_H
#define NIUSBUS_CORE_H

#include <stddef.h>
#include <stdint.h>

#define NIUSBUS_VERSION_MAJOR 0
#define NIUSBUS_VERSION_MINOR 2
#define NIUSBUS_VERSION_PATCH 0
#define NIUSBUS_VERSION_STRING "0.2.0"

namespace niusbus {

// ─── Status ──────────────────────────────────────────────────────────────────
//
// Every fallible call returns one of these. Compare it directly:
//
//   Status status = can.begin(8000000, 500000);
//   if (status != NB_OK) Serial.println(toString(status));

enum Status : uint8_t {
  NB_OK = 0,
  NB_INVALID_ARGUMENT,   // a null pointer, an index out of range, a zero size
  NB_UNSUPPORTED,        // the chip or the driver cannot do what you asked
  NB_IO_ERROR,           // the SPI or UART layer reported a failure
  NB_TIMEOUT,            // the peer or the chip did not answer in time
  NB_BUFFER_TOO_SMALL,   // the buffer you supplied cannot hold the result
  NB_NOT_READY,          // busy, unconfigured, or in the wrong mode
  NB_NO_DATA,            // nothing to read right now — not an error, poll again
  NB_CRC_MISMATCH,       // the frame arrived but its checksum is wrong
  NB_FRAME_ERROR,        // malformed, or shorter than its own header claims
  NB_DEVICE_NOT_FOUND,   // the chip did not answer its identity register
  NB_BUS_ERROR,          // CAN error-passive or bus-off, Ethernet link down
  NB_PROTOCOL_ERROR      // the peer answered, but not the answer we asked for
};

inline const char* toString(Status status) {
  switch (status) {
    case NB_OK:                return "OK";
    case NB_INVALID_ARGUMENT:  return "invalid argument";
    case NB_UNSUPPORTED:       return "unsupported";
    case NB_IO_ERROR:          return "I/O error";
    case NB_TIMEOUT:           return "timeout";
    case NB_BUFFER_TOO_SMALL:  return "buffer too small";
    case NB_NOT_READY:         return "not ready";
    case NB_NO_DATA:           return "no data";
    case NB_CRC_MISMATCH:      return "CRC mismatch";
    case NB_FRAME_ERROR:       return "frame error";
    case NB_DEVICE_NOT_FOUND:  return "device not found";
    case NB_BUS_ERROR:         return "bus error";
    case NB_PROTOCOL_ERROR:    return "protocol error";
  }
  return "unknown";
}

// Returns the first failing status of the two. Lets a driver chain register
// writes without a pyramid of early returns:
//   Status s = writeA(); s = chain(s, writeB()); s = chain(s, writeC());
inline Status chain(Status previous, Status next) {
  return (previous == NB_OK) ? next : previous;
}

// ─── Buffer views ────────────────────────────────────────────────────────────

struct ConstBuffer {
  const uint8_t* data;
  size_t size;

  ConstBuffer() : data(0), size(0) {}
  ConstBuffer(const uint8_t* d, size_t n) : data(d), size(n) {}

  bool valid() const { return data != 0 && size != 0; }
};

struct MutableBuffer {
  uint8_t* data;
  size_t size;

  MutableBuffer() : data(0), size(0) {}
  MutableBuffer(uint8_t* d, size_t n) : data(d), size(n) {}

  bool valid() const { return data != 0 && size != 0; }
  ConstBuffer asConst() const { return ConstBuffer(data, size); }
};

// Wraps a C array without repeating its length: bufferOf(my_array).
template <size_t N>
inline MutableBuffer bufferOf(uint8_t (&array)[N]) {
  return MutableBuffer(array, N);
}

template <size_t N>
inline ConstBuffer bufferOf(const uint8_t (&array)[N]) {
  return ConstBuffer(array, N);
}

// ─── Byte order helpers ──────────────────────────────────────────────────────
// Bus protocols are big-endian ("network order") almost without exception;
// the two little-endian helpers exist for the MCP2518FD register file.

namespace be {

inline uint16_t get16(const uint8_t* p) {
  return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

inline uint32_t get32(const uint8_t* p) {
  return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

inline void put16(uint8_t* p, uint16_t value) {
  p[0] = static_cast<uint8_t>(value >> 8);
  p[1] = static_cast<uint8_t>(value);
}

inline void put32(uint8_t* p, uint32_t value) {
  p[0] = static_cast<uint8_t>(value >> 24);
  p[1] = static_cast<uint8_t>(value >> 16);
  p[2] = static_cast<uint8_t>(value >> 8);
  p[3] = static_cast<uint8_t>(value);
}

}  // namespace be

namespace le {

inline uint16_t get16(const uint8_t* p) {
  return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

inline uint32_t get32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

inline void put16(uint8_t* p, uint16_t value) {
  p[0] = static_cast<uint8_t>(value);
  p[1] = static_cast<uint8_t>(value >> 8);
}

inline void put32(uint8_t* p, uint32_t value) {
  p[0] = static_cast<uint8_t>(value);
  p[1] = static_cast<uint8_t>(value >> 8);
  p[2] = static_cast<uint8_t>(value >> 16);
  p[3] = static_cast<uint8_t>(value >> 24);
}

}  // namespace le

// ─── Misc ────────────────────────────────────────────────────────────────────

inline void fillBytes(uint8_t* data, size_t size, uint8_t value) {
  for (size_t i = 0; i < size; ++i) data[i] = value;
}

inline void copyBytes(uint8_t* dst, const uint8_t* src, size_t size) {
  for (size_t i = 0; i < size; ++i) dst[i] = src[i];
}

inline bool equalBytes(const uint8_t* a, const uint8_t* b, size_t size) {
  for (size_t i = 0; i < size; ++i) {
    if (a[i] != b[i]) return false;
  }
  return true;
}

// Wrap-safe elapsed-time test for free-running millis()/micros() counters.
inline bool elapsed(uint32_t start, uint32_t now, uint32_t span) {
  return static_cast<uint32_t>(now - start) >= span;
}

}  // namespace niusbus

#endif  // NIUSBUS_CORE_H
