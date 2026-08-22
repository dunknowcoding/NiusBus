// niusbus/CanFd.h - CAN FD frame type and the DLC encoding it shares with
// every CAN FD controller.
//
// Classic CAN maps DLC 0-8 straight onto a byte count. CAN FD reuses the same
// four bits for the jump to 12, 16, 20, 24, 32, 48 and 64 bytes, which is why a
// frame length is never just "the DLC" once FD is involved.

#ifndef NIUSBUS_CANFD_H
#define NIUSBUS_CANFD_H

#include "Can.h"

// A 64-byte payload per frame costs real RAM. Sketches on an AVR that only ever
// move short frames can shrink it:  #define NIUSBUS_CANFD_MAX_PAYLOAD 16
#ifndef NIUSBUS_CANFD_MAX_PAYLOAD
#define NIUSBUS_CANFD_MAX_PAYLOAD 64
#endif

namespace niusbus {

// --- DLC <-> length ---------------------------------------------------------

// Number of payload bytes a given DLC stands for in a CAN FD frame.
inline uint8_t canFdDlcToLength(uint8_t dlc) {
  static const uint8_t kLengths[16] = {0,  1,  2,  3,  4,  5,  6,  7,
                                       8, 12, 16, 20, 24, 32, 48, 64};
  return kLengths[dlc & 0x0Fu];
}

// Smallest DLC that can carry `length` bytes. CAN FD has no DLC for 9, 10 or
// 11 bytes, so a 9-byte payload is sent as a 12-byte frame.
inline uint8_t canFdLengthToDlc(uint8_t length) {
  if (length <= 8u) return length;
  if (length <= 12u) return 9u;
  if (length <= 16u) return 10u;
  if (length <= 20u) return 11u;
  if (length <= 24u) return 12u;
  if (length <= 32u) return 13u;
  if (length <= 48u) return 14u;
  return 15u;
}

// The length actually put on the wire for `length` bytes of user data - i.e.
// how many padding bytes the controller will append.
inline uint8_t canFdPaddedLength(uint8_t length) {
  return canFdDlcToLength(canFdLengthToDlc(length));
}

// --- Frame ------------------------------------------------------------------

struct CanFdFrame {
  uint32_t id;
  uint8_t data[NIUSBUS_CANFD_MAX_PAYLOAD];
  uint8_t length;
  bool extended;        // 29-bit identifier
  bool remote_request;  // classic CAN only - CAN FD has no remote frames
  bool fd_format;       // FDF: an FD frame, so DLC 9-15 mean 12-64 bytes
  bool bit_rate_switch; // BRS: send the payload at the faster data bit rate
  bool error_state;     // ESI, receive only: the sender is error-passive

  CanFdFrame()
      : id(0), length(0), extended(false), remote_request(false),
        fd_format(false), bit_rate_switch(false), error_state(false) {
    fillBytes(data, sizeof(data), 0);
  }

  // Copies out the classic-CAN view of this frame; fails if it will not fit.
  Status toClassic(CanFrame* out) const {
    if (out == 0) return NB_INVALID_ARGUMENT;
    if (length > 8u) return NB_BUFFER_TOO_SMALL;
    out->id = id;
    out->length = length;
    out->extended = extended;
    out->remote_request = remote_request;
    copyBytes(out->data, data, length);
    return NB_OK;
  }
};

// --- Frame builders ---------------------------------------------------------

// A true CAN FD frame.
//   id                0..0x7FF, or 0..0x1FFFFFFF when `extended`
//   payload           up to NIUSBUS_CANFD_MAX_PAYLOAD bytes (64 by default)
//   size              number of bytes in `payload`
//   switch_bit_rate   true sends the payload at the faster data rate. Turn it
//                     off if the other nodes are not configured for BRS.
//   extended          true for a 29-bit identifier
//
//   uint8_t payload[32];
//   CanFdFrame frame = canFdFrame(0x321, payload, 32);
inline CanFdFrame canFdFrame(uint32_t id, const uint8_t* payload, uint8_t size,
                             bool switch_bit_rate = true, bool extended = false) {
  CanFdFrame frame;
  frame.id = id;
  frame.extended = extended;
  frame.fd_format = true;
  frame.bit_rate_switch = switch_bit_rate;
  const uint8_t capacity = static_cast<uint8_t>(NIUSBUS_CANFD_MAX_PAYLOAD);
  frame.length = (size > capacity) ? capacity : size;
  if (payload) copyBytes(frame.data, payload, frame.length);
  return frame;
}

// A classic CAN 2.0 frame carried by the CAN FD controller: at most 8 bytes,
// no bit-rate switch, and it is accepted by plain CAN 2.0 nodes on the bus.
inline CanFdFrame canFdClassicFrame(uint32_t id, const uint8_t* payload,
                                    uint8_t size, bool extended = false) {
  CanFdFrame frame;
  frame.id = id;
  frame.extended = extended;
  frame.length = (size > 8u) ? 8u : size;
  if (payload) copyBytes(frame.data, payload, frame.length);
  return frame;
}

inline CanFdFrame canFdFromClassic(const CanFrame& in) {
  CanFdFrame frame;
  frame.id = in.id;
  frame.length = in.length;
  frame.extended = in.extended;
  frame.remote_request = in.remote_request;
  copyBytes(frame.data, in.data, in.length);
  return frame;
}

}  // namespace niusbus

#endif  // NIUSBUS_CANFD_H
