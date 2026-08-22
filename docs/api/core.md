# Core types

[← API index](README.md) · [← the book](../README.md)

`niusbus/Core.h`. Included by everything.

- [Status](#status)
- [chain](#chain)
- [Buffers](#buffers)
- [Byte order](#byte-order)
- [Helpers](#helpers)

---

## Status

```cpp
enum Status : uint8_t { NB_OK = 0, NB_INVALID_ARGUMENT, ... };
```

Returned by every call that can fail. Compare it directly against `NB_OK` — no
helper, no wrapper:

```cpp
Status status = can.begin(8000000, 500000);
if (status != NB_OK) {
  Serial.println(toString(status));
}
```

| Value | Meaning | Usual cause |
| --- | --- | --- |
| `NB_OK` | Success. | |
| `NB_INVALID_ARGUMENT` | A null pointer, an index out of range, or a zero size. | A bug in the calling code, caught before it reached the hardware. |
| `NB_UNSUPPORTED` | The chip or the driver cannot do what was asked. | A bit rate the crystal cannot reach; CAN FD on an MCP2515. |
| `NB_IO_ERROR` | The SPI or UART layer reported a failure. | The adapter's transfer function returned false. |
| `NB_TIMEOUT` | The peer or the chip did not answer in time. | Nobody there, or too slow. |
| `NB_BUFFER_TOO_SMALL` | The buffer you supplied cannot hold the result. | Asking for more registers than `NIUSBUS_MODBUS_BUFFER` allows. |
| `NB_NOT_READY` | Busy, unconfigured, or in the wrong mode. | Every CAN transmit buffer still full; a socket that is not connected. |
| `NB_NO_DATA` | Nothing queued right now. **Not an error** — poll again. | The normal answer from `receive()` on an idle bus. |
| `NB_CRC_MISMATCH` | The frame arrived but its checksum is wrong. | Noise, a missing terminator, a baud rate that is close but not exact. |
| `NB_FRAME_ERROR` | Malformed, or shorter than its own header claims. | A truncated reply; a device that does not quite follow the protocol. |
| `NB_DEVICE_NOT_FOUND` | The chip did not answer its identity register. | Wrong CS pin, MISO and MOSI swapped, or the board is unpowered. |
| `NB_BUS_ERROR` | CAN error-passive or bus-off; Ethernet link down. | A wiring fault on the bus itself. |
| `NB_PROTOCOL_ERROR` | The peer answered, but not the answer we asked for. | A reply from the wrong slave, or a late reply from a previous timeout. |

`NB_NO_DATA` is worth singling out: it is what a receive call says when the bus
is simply quiet, so treating it as a failure produces a sketch that reports
errors constantly while working perfectly.

### `const char* toString(Status status)`

The status as short lowercase text, e.g. `"device not found"`. The pointer is to
a string literal, so it is always valid and costs no RAM to hold.

```cpp
Serial.println(toString(NB_TIMEOUT));   // "timeout"
```

---

## chain

### `Status chain(Status previous, Status next)`

Returns the first of the two that is not `NB_OK`. It lets a driver run a
sequence of register writes without a pyramid of early returns, while still
reporting the *first* thing that went wrong rather than the last.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `previous` | `Status` | The result so far. |
| `next` | `Status` | The result of the step just taken. |

**Returns** — `previous` if it is a failure, otherwise `next`.

```cpp
Status status = writeRegister(kCnf1, timing.cnf1);
status = chain(status, writeRegister(kCnf2, timing.cnf2));
status = chain(status, writeRegister(kCnf3, timing.cnf3));
if (status != NB_OK) return status;
```

Both arguments are evaluated, so every write in the chain is attempted. That is
usually what you want when bringing a chip up; when it is not, use early
returns.

---

## Buffers

Two views over memory you own. Neither allocates or frees anything.

```cpp
struct ConstBuffer {
  const uint8_t* data;
  size_t size;

  ConstBuffer();                              // empty
  ConstBuffer(const uint8_t* data, size_t size);
  bool valid() const;                         // data != null and size != 0
};

struct MutableBuffer {
  uint8_t* data;
  size_t size;

  MutableBuffer();
  MutableBuffer(uint8_t* data, size_t size);
  bool valid() const;
  ConstBuffer asConst() const;
};
```

`ConstBuffer` is for data going out, `MutableBuffer` for space being filled in.

```cpp
uint8_t payload[8] = {1, 2, 3, 4, 5, 6, 7, 8};
socket.write(ConstBuffer(payload, sizeof(payload)));

uint8_t reply[64];
size_t received = 0;
socket.readSome(MutableBuffer(reply, sizeof(reply)), &received);
```

### `bufferOf(array)`

```cpp
template <size_t N> MutableBuffer bufferOf(uint8_t (&array)[N]);
template <size_t N> ConstBuffer   bufferOf(const uint8_t (&array)[N]);
```

Wraps a C array without repeating its length, so the size can never drift out of
step with the declaration. Only works on real arrays, not on pointers — which is
the point.

```cpp
uint8_t frame[128];
enc.driver().receiveFrame(bufferOf(frame), &length);
```

---

## Byte order

Bus protocols are big-endian almost without exception; `le::` exists for the
MCP2518FD register file, which is not.

| Function | Type | Description |
| --- | --- | --- |
| `be::get16(const uint8_t* p)` | `uint16_t` | Two bytes, high byte first. |
| `be::get32(const uint8_t* p)` | `uint32_t` | Four bytes, high byte first. |
| `be::put16(uint8_t* p, uint16_t value)` | `void` | |
| `be::put32(uint8_t* p, uint32_t value)` | `void` | |
| `le::get16` / `le::get32` / `le::put16` / `le::put32` | | The same, low byte first. |

None of them check bounds — the caller has already decided there are enough
bytes there.

```cpp
uint8_t header[4];
be::put16(header, 0x1234);        // header[0] = 0x12, header[1] = 0x34
be::put16(header + 2, 6);
```

---

## Helpers

| Function | Description |
| --- | --- |
| `void fillBytes(uint8_t* data, size_t size, uint8_t value)` | Sets every byte. |
| `void copyBytes(uint8_t* dst, const uint8_t* src, size_t size)` | Copies forward; the regions must not overlap. |
| `bool equalBytes(const uint8_t* a, const uint8_t* b, size_t size)` | Byte comparison. Not constant-time — this is not for secrets. |

### `bool elapsed(uint32_t start, uint32_t now, uint32_t span)`

Wrap-safe elapsed-time test for a free-running counter such as `millis()`.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `start` | `uint32_t` | The counter value when the interval began. |
| `now` | `uint32_t` | The counter value now. |
| `span` | `uint32_t` | How long the interval should be, in the counter's units. |

**Returns** — `true` once at least `span` has passed.

```cpp
static uint32_t last = 0;
if (elapsed(last, millis(), 1000)) {
  last = millis();
  // once a second
}
```

`millis()` wraps to zero after about 49 days. Writing `millis() - last >= 1000`
happens to survive that; writing `millis() >= last + 1000` does not, and stops
working for 49 days when it happens. This function is the safe form, and the
library uses it everywhere internally.
