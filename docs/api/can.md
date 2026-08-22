# CAN and CAN FD

[← API index](README.md) · [← the book](../README.md)

`niusbus/Can.h`, `niusbus/CanFd.h`, `niusbus/Mcp2515.h`, `niusbus/Mcp2518fd.h`

Both controllers offer **the same calls for the same jobs**. A sketch written
against an MCP2515 runs on an MCP2518FD after changing one line — the type of
the object. Where a chip genuinely cannot do something, the call still exists
and returns `NB_UNSUPPORTED`.

- [The shared surface](#the-shared-surface)
- [Frames](#frames) · [CAN FD frames](#can-fd-frames)
- [Modes](#modes)
- [Mcp2515](#mcp2515) · [Mcp2518fd](#mcp2518fd)
- [Filtering](#filtering)
- [Diagnostics](#diagnostics)
- [Controller pins](#controller-pins)
- [CanTransceiver](#cantransceiver)
- [Debugging](#debugging)
- [Bit-timing solvers](#bit-timing-solvers)

---

## The shared surface

```cpp
Status begin(uint32_t crystal_hz, uint32_t bitrate_bps);
Status begin(uint32_t crystal_hz, uint32_t bitrate_bps, CanMode mode);
Status beginCanFd(uint32_t crystal_hz, uint32_t nominal_bps, uint32_t data_bps);

Status setMode(CanMode mode);

Status send(const CanFrame& frame);
Status sendAndWait(const CanFrame& frame, uint32_t timeout_ms = 50);
bool   available();
Status receive(CanFrame* frame);

Status setFilter(uint8_t index, uint32_t id, uint32_t mask, bool extended);
Status acceptOnly(uint32_t id, bool extended);
Status acceptAll();

Status errorCounters(CanErrorCounters* counters);
Status diagnostics(CanDiagnostics* out);
Status clearDiagnostics();
Status abortPendingTransmissions();
```

`Mcp2518fd` adds `send`, `sendAndWait` and `receive` overloads taking a
`CanFdFrame`. Everything else is identical.

---

## Frames

```cpp
struct CanFrame {
  uint32_t id;             // 0..0x7FF, or 0..0x1FFFFFFF when extended
  uint8_t  data[8];
  uint8_t  length;         // 0..8
  bool     extended;       // true = 29-bit identifier
  bool     remote_request; // true = RTR, carries no data
};
```

Build one with a factory rather than filling the fields by hand — the factories
clamp the length and mask the identifier for you.

### `CanFrame canFrame(uint16_t id, const uint8_t* payload, uint8_t size)`

An ordinary 11-bit data frame.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `id` | `uint16_t` | Identifier, `0`–`0x7FF`. Higher bits are masked off. |
| `payload` | `const uint8_t*` | The data. May be null if `size` is 0. |
| `size` | `uint8_t` | Bytes to copy. Anything above 8 is clamped to 8. |

**Returns** — a `CanFrame` by value; there is nothing to free.

```cpp
uint8_t payload[3] = {0x11, 0x22, 0x33};
can.send(canFrame(0x123, payload, 3));
```

### `CanFrame canFrameExt(uint32_t id, const uint8_t* payload, uint8_t size)`

The same with a 29-bit identifier, `0`–`0x1FFFFFFF`. Used by J1939, OBD-II
functional addressing, and most vehicle diagnostics.

```cpp
can.send(canFrameExt(0x18DB33F1, payload, 8));
```

### `CanFrame canRemoteFrame(uint32_t id, uint8_t requested_length, bool extended = false)`

A remote-request frame: it carries no data and asks whichever node owns that
identifier to transmit it.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `id` | `uint32_t` | Identifier to request. |
| `requested_length` | `uint8_t` | How many bytes the answer should hold, 0–8. |
| `extended` | `bool` | `true` for a 29-bit identifier. |

Remote frames do not exist in CAN FD. Sending one from an MCP2518FD configured
for FD is refused.

---

## CAN FD frames

```cpp
struct CanFdFrame {
  uint32_t id;
  uint8_t  data[NIUSBUS_CANFD_MAX_PAYLOAD];   // 64 by default
  uint8_t  length;
  bool     extended;
  bool     remote_request;    // classic only
  bool     fd_format;         // FDF: DLC 9-15 mean 12-64 bytes
  bool     bit_rate_switch;   // BRS: payload at the faster rate
  bool     error_state;       // ESI, receive only: the sender is error-passive
};
```

`error_state` is worth watching. It is set on frames from a node whose own error
counters have passed 128 — the frame arrived intact, but the node that sent it
is in trouble and will drop off the bus if nothing changes.

### `CanFdFrame canFdFrame(uint32_t id, const uint8_t* payload, uint8_t size, bool switch_bit_rate = true, bool extended = false)`

A true CAN FD frame.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `id` | `uint32_t` | Identifier. |
| `payload` | `const uint8_t*` | The data. |
| `size` | `uint8_t` | Bytes to copy, up to `NIUSBUS_CANFD_MAX_PAYLOAD`. |
| `switch_bit_rate` | `bool` | `true` sends the payload at the data rate. Turn it off if other nodes are not configured for BRS. |
| `extended` | `bool` | `true` for a 29-bit identifier. |

```cpp
uint8_t payload[32];
canfd.send(canFdFrame(0x321, payload, 32));
```

### `CanFdFrame canFdClassicFrame(uint32_t id, const uint8_t* payload, uint8_t size, bool extended = false)`

At most 8 bytes, no bit-rate switch — a frame plain CAN 2.0 nodes on the same
bus will accept.

### `CanFdFrame canFdFromClassic(const CanFrame& in)`

### `Status CanFdFrame::toClassic(CanFrame* out) const`

Converts between the two. `toClassic` returns `NB_BUFFER_TOO_SMALL` if the frame
carries more than 8 bytes.

### DLC conversion

CAN FD reuses the four DLC bits for 12, 16, 20, 24, 32, 48 and 64 bytes, so a
length is never simply "the DLC".

| Function | Returns | Description |
| --- | --- | --- |
| `canFdDlcToLength(uint8_t dlc)` | `uint8_t` | Bytes a DLC stands for. |
| `canFdLengthToDlc(uint8_t length)` | `uint8_t` | Smallest DLC that fits. |
| `canFdPaddedLength(uint8_t length)` | `uint8_t` | What actually goes on the wire. |

There is no DLC for 9, 10 or 11 bytes, so a 9-byte payload is transmitted as a
12-byte frame with three padding bytes. `canFdPaddedLength(9)` returns 12.

---

## Modes

```cpp
enum CanMode : uint8_t {
  CAN_NORMAL,       // transmit and acknowledge
  CAN_LISTEN_ONLY,  // receive without acknowledging
  CAN_LOOPBACK,     // internal self-test; nothing reaches the wire
  CAN_SLEEP,
  CAN_CONFIG
};
```

`CAN_LOOPBACK` is the first thing to try when a board seems dead: it exercises
the controller and the SPI link with no bus attached at all. If loopback works
and the real bus does not, the fault is off the board.

`CAN_LISTEN_ONLY` never drives the wire, not even an acknowledgement, so it is
safe to attach to a live vehicle or machine bus without disturbing it. Note that
a bus where *every* node is listen-only will show constant `CAN_ERR_NO_ACK`,
because nobody is acknowledging anything.

`const char* toString(CanMode mode)` renders it for printing.

---

## Mcp2515

```cpp
Mcp2515 can(uint8_t cs_pin,
            uint8_t int_pin = NB_NO_PIN,
            SPIClass* spi = &SPI,
            uint32_t spi_hz = 8000000);
```

| Parameter | Type | Meaning |
| --- | --- | --- |
| `cs_pin` | `uint8_t` | The pin wired to the module's `CS`. |
| `int_pin` | `uint8_t` | The pin wired to `INT`, active LOW. `NB_NO_PIN` if unwired. |
| `spi` | `SPIClass*` | Which SPI bus, on boards with more than one. |
| `spi_hz` | `uint32_t` | SPI clock. The MCP2515 is rated to 10 MHz. |

The constructor sets the pin modes and drives CS high; it does not touch the
chip. Nothing happens on the wire until `begin()`.

### `Status begin(uint32_t crystal_hz, uint32_t bitrate_bps)`

Starts SPI, resets the controller, proves it answered, computes and programs the
bit timing, and enters normal mode.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `crystal_hz` | `uint32_t` | **The number printed on the metal can**: `8000000`, `16000000` or `20000000`. |
| `bitrate_bps` | `uint32_t` | Bus bit rate: `125000`, `250000`, `500000`, `1000000`, or any rate the crystal reaches within 0.5 %. |

**Returns**

| Status | Meaning |
| --- | --- |
| `NB_OK` | Running. |
| `NB_DEVICE_NOT_FOUND` | No answer. Check `CS`, and that `SO` goes to MISO and `SI` to MOSI. |
| `NB_UNSUPPORTED` | That crystal cannot produce that bit rate. |
| `NB_INVALID_ARGUMENT` | A pin or the SPI bus was not set up. |

```cpp
Status status = can.begin(8000000, 500000);
if (status != NB_OK) Serial.println(toString(status));
```

Getting `crystal_hz` wrong is the single most common MCP2515 problem. An 8 MHz
board told it has 16 MHz runs every bit rate at half speed and receives nothing
at all, with no error to show for it — the symptom looks exactly like bad
wiring.

### `Status begin(uint32_t crystal_hz, uint32_t bitrate_bps, CanMode mode)`

The same, starting in `CAN_LISTEN_ONLY` or `CAN_LOOPBACK` instead of normal.

### `Status beginCanFd(uint32_t crystal_hz, uint32_t nominal_bps, uint32_t data_bps)`

Always returns `NB_UNSUPPORTED`. It exists so the same sketch compiles against
either controller.

### `Status begin(const Mcp2515Config& config)`

For the settings the short forms do not reach.

```cpp
struct Mcp2515Config {
  uint32_t crystal_hz;       // default 8000000
  uint32_t bitrate_bps;      // default 500000
  CanMode  mode;             // default CAN_NORMAL
  uint8_t  sample_point_pct; // default 75
  bool     one_shot;         // default false
  bool     rollover;         // default true
};
```

| Field | Type | Meaning |
| --- | --- | --- |
| `sample_point_pct` | `uint8_t` | Where in the bit to sample, 50–90. 75 suits almost everything; some CANopen and J1939 profiles specify 87. |
| `one_shot` | `bool` | `true` gives up after the first failed attempt instead of retransmitting. Useful on a bus with no other node, where retransmission is pointless and drives TEC up. |
| `rollover` | `bool` | `true` lets receive buffer 0 spill into buffer 1, which halves the chance of dropping a frame during a burst. |

### Sending

#### `Status send(const CanFrame& frame)`

Queues the frame in the first free transmit buffer and returns immediately.

**Returns** — `NB_OK` queued; `NB_NOT_READY` all three buffers still busy;
`NB_INVALID_ARGUMENT` the frame carries more than 8 bytes.

#### `Status sendAndWait(const CanFrame& frame, uint32_t timeout_ms = 50)`

Queues it and blocks until another node acknowledges, or the timeout runs out.

**Returns** — `NB_OK` acknowledged; `NB_TIMEOUT` nobody acknowledged;
`NB_BUS_ERROR` the controller reported a transmit fault.

On a bus with only one node this **always** returns `NB_TIMEOUT`, and that is
correct: CAN requires a second node to acknowledge every frame. It is not a
library fault, and [diagnostics](#diagnostics) will show `CAN_ERR_NO_ACK`
alongside it.

After a failure the frame is still queued. Call `abortPendingTransmissions()`
or the next frame waits behind the dead one forever.

### Receiving

#### `bool available()`

`true` when at least one frame is waiting. One SPI round trip.

#### `Status receive(CanFrame* frame)`

Pulls the oldest frame out of receive buffer 0, or buffer 1 if 0 is empty.

**Returns** — `NB_OK` a frame was written to `*frame`; `NB_NO_DATA` nothing
queued, which is the normal answer on an idle bus.

```cpp
while (can.available()) {
  CanFrame frame;
  if (can.receive(&frame) != NB_OK) break;
  Serial.println(frame.id, HEX);
}
```

### Other calls

| Signature | Description |
| --- | --- |
| `Status setMode(CanMode mode)` | Switch mode; waits for the chip to confirm. |
| `Status mode(CanMode* out) const` | Read the current mode. |
| `Status abortPendingTransmissions()` | Drop everything queued. |
| `const Mcp2515Timing& timing() const` | What the solver produced — see [below](#bit-timing-solvers). |
| `Status reset()` | Hardware reset via the SPI reset instruction. |
| `Status sleep()` / `Status wake()` | Low-power mode. |
| `Status setOneShot(bool enabled)` | Toggle one-shot at runtime. |
| `Status setClockOut(CanClockOut setting)` | `CAN_CLKOUT_OFF`, `CAN_CLKOUT_DIV1`, `_DIV2`, `_DIV4`, `_DIV8`. Clocks a second chip off this board's crystal. |
| `Status enableInterrupts(uint8_t mask)` | Bits: `CAN_INT_RX0`, `CAN_INT_RX1`, `CAN_INT_TX0..2`, `CAN_INT_ERROR`, `CAN_INT_WAKEUP`, `CAN_INT_MESSAGE_ERROR`, `CAN_INT_ALL_RX`, `CAN_INT_ALL_TX`. |
| `Status interruptFlags(uint8_t* flags) const` | Read `CANINTF`. |
| `Status clearInterrupts(uint8_t mask)` | |
| `bool interruptAsserted() const` | `true` while `INT` is low, if you wired it. |
| `Status readRegister` / `writeRegister` / `writeRegisters` / `bitModify` / `readStatus` | Raw register access. |

Everything except the wrapper's own methods lives on `can.driver()`.

---

## Mcp2518fd

```cpp
Mcp2518fd canfd(uint8_t cs_pin,
                uint8_t int_pin = NB_NO_PIN,
                uint8_t stby_pin = NB_NO_PIN,
                SPIClass* spi = &SPI,
                uint32_t spi_hz = 10000000);
```

| Parameter | Type | Meaning |
| --- | --- | --- |
| `cs_pin` | `uint8_t` | The pin wired to `CS`. |
| `int_pin` | `uint8_t` | The pin wired to `INT`, active LOW. |
| `stby_pin` | `uint8_t` | The pin wired to `STBY`. **Held LOW for you.** |
| `spi_hz` | `uint32_t` | SPI clock. The MCP2518FD is rated to 20 MHz. |

`STBY` controls the transceiver, not the controller. Left floating, the
transceiver sits in standby: the controller reports every transmission as a
success and nothing reaches the wire. Pass the pin here, or tie it to ground.

### `Status begin(uint32_t crystal_hz, uint32_t bitrate_bps)`

Classic CAN 2.0 — the drop-in MCP2515 replacement case. No FD frames in either
direction.

### `Status beginCanFd(uint32_t crystal_hz, uint32_t nominal_bps, uint32_t data_bps)`

| Parameter | Type | Meaning |
| --- | --- | --- |
| `crystal_hz` | `uint32_t` | `40000000` on nearly every clone, `20000000` on a few, `4000000` on Microchip's own boards (the driver switches on the internal 10× PLL for that one). Anything else is `NB_UNSUPPORTED`. |
| `nominal_bps` | `uint32_t` | The arbitration rate every node must agree on. Typically `500000`. |
| `data_bps` | `uint32_t` | The faster rate for the payload of frames with BRS set. Typically `2000000`. |

**Returns** — `NB_OK`; `NB_DEVICE_NOT_FOUND`; `NB_UNSUPPORTED` when the crystal
cannot hit both rates exactly. CAN FD leaves no room for an approximate data
phase, so unlike the MCP2515 there is no tolerance band here.

```cpp
Status status = canfd.beginCanFd(40000000, 500000, 2000000);
```

Above 1 Mbps the driver also enables transmitter delay compensation. Without it
the controller samples its own transmission in the wrong place and the data
phase fails in ways that look like noise.

### `Status begin(const Mcp2518fdConfig& config)`

```cpp
struct Mcp2518fdConfig {
  uint32_t     crystal_hz;       // default 40000000
  CanFdBitRate bit_rate;         // default 500000 / 2000000
  CanMode      mode;             // default CAN_NORMAL
  bool         classic_can_only; // default false
  bool         iso_crc;          // default true
  bool         retransmit;       // default true
  uint8_t      tx_queue_depth;   // default 4, range 1-32
  uint8_t      rx_fifo_depth;    // default 8, range 1-32
  uint8_t      payload_bytes;    // default 64: 8,12,16,20,24,32,48,64
};
```

| Field | Type | Meaning |
| --- | --- | --- |
| `iso_crc` | `bool` | ISO 11898-1:2015 CRC. Turn it off only for pre-ISO "Bosch CAN FD" hardware, which is rare and will not interoperate either way. |
| `retransmit` | `bool` | `false` gives one-shot behaviour. |
| `tx_queue_depth` | `uint8_t` | Messages the transmit queue holds. |
| `rx_fifo_depth` | `uint8_t` | Messages the receive FIFO holds. Deeper survives longer bursts, at the cost of the chip's 2 KB of RAM. |
| `payload_bytes` | `uint8_t` | RAM slot per message. A frame longer than this is refused with `NB_BUFFER_TOO_SMALL`. Must be one of the eight listed values. |

Two builders save filling it in by hand:

```cpp
Mcp2518fdConfig classicCanConfig(uint32_t crystal_hz, uint32_t bitrate_bps);
Mcp2518fdConfig canFdConfig(uint32_t crystal_hz, uint32_t nominal_bps,
                            uint32_t data_bps);
```

### CAN FD specific calls

| Signature | Description |
| --- | --- |
| `Status send(const CanFdFrame& frame)` | |
| `Status sendAndWait(const CanFdFrame& frame, uint32_t timeout_ms = 50)` | |
| `Status receive(CanFdFrame* frame)` | |
| `Status deviceId(uint8_t* family, uint8_t* revision) const` | Part family and silicon revision. |
| `Status requestRawMode(uint8_t op_mode)` | For the two modes `CanMode` does not name: `CANFD_OP_EXTERNAL_LOOPBACK` and `CANFD_OP_RESTRICTED`. |
| `Status currentRawMode(uint8_t* op_mode) const` | |
| `Status enableInterrupts(uint16_t mask)` | Bits: `CANFD_INT_TX_FIFO`, `CANFD_INT_RX_FIFO`, `CANFD_INT_TX_ATTEMPTS`, `CANFD_INT_RX_OVERFLOW`, `CANFD_INT_SYSTEM_ERROR`, `CANFD_INT_BUS_ERROR`, `CANFD_INT_WAKEUP`, `CANFD_INT_INVALID_MESSAGE`. |
| `Status setFilter(uint8_t index, uint32_t id, uint32_t mask, bool extended, uint8_t fifo)` | The five-argument form, for routing to a FIFO other than 1. |
| `Status readWord` / `writeWord` / `readByte` / `writeByte` / `readBytes` / `writeBytes` / `bitModifyWord` | Raw register access. |

---

## Filtering

Hardware filtering means the MCU never sees traffic it does not want — which on
a busy vehicle bus is the difference between a sketch that keeps up and one that
does not.

### `Status setFilter(uint8_t index, uint32_t id, uint32_t mask, bool extended)`

| Parameter | Type | Meaning |
| --- | --- | --- |
| `index` | `uint8_t` | Filter slot. 0–5 on the MCP2515, 0–31 on the MCP2518FD. |
| `id` | `uint32_t` | The identifier to match. |
| `mask` | `uint32_t` | A **set** bit means "this bit of the identifier must equal the same bit of `id`". A **clear** bit means "don't care". An all-zero mask accepts everything. |
| `extended` | `bool` | `true` matches 29-bit identifiers, `false` matches 11-bit. |

```cpp
can.setFilter(0, 0x120, 0x7F0, false);   // accepts 0x120 .. 0x12F
can.setFilter(1, 0x200, 0x7FF, false);   // accepts exactly 0x200
can.setFilter(2, 0x000, 0x000, false);   // accepts everything
```

**A difference between the chips that the shared API cannot hide.** The MCP2515
has six filters but only two mask registers: filters 0–1 share one and filters
2–5 share the other. Within a group, the last mask written is the one that
applies. The MCP2518FD gives every filter its own mask. If you need several
different masks at once, that is a reason to prefer the MCP2518FD.

On the MCP2515 the call also steps the chip through configuration mode and back,
because that is the only state in which its filter registers accept a write. It
is therefore not something to call in a tight loop.

### `Status acceptOnly(uint32_t id, bool extended)`

Sets every filter and mask so nothing but that one identifier gets through.

### `Status acceptAll()`

Undoes it.

---

## Diagnostics

Two vocabularies, answering different questions:

- **`Status`** — what the *call* did. `NB_TIMEOUT`, `NB_OK`.
- **`CanBusError`** — what the *bus* did. `CAN_ERR_NO_ACK`, `CAN_ERR_STUFF`.

A send that returns `NB_TIMEOUT` tells you the frame did not get out. The
`CanBusError` tells you why, which is the part you can act on.

### `enum CanBusError : uint8_t`

| Value | Meaning | Where to look |
| --- | --- | --- |
| `CAN_ERR_NONE` | Nothing has gone wrong. | |
| `CAN_ERR_NO_ACK` | Nobody acknowledged. | Alone on the bus, wrong bit rate, missing terminator, or CANH/CANL swapped. **The most common result by a wide margin.** |
| `CAN_ERR_STUFF` | Bit-stuffing violation. | Bit rate slightly off, or a noisy line. |
| `CAN_ERR_FORM` | A fixed-form field held the wrong value. | Usually the same causes as a stuff error. |
| `CAN_ERR_CRC` | A frame arrived corrupted. | Noise, reflections, missing terminators. |
| `CAN_ERR_BIT` | The level read back differs from the one driven. | A shorted pair, or two nodes at different rates. |
| `CAN_ERR_ARBITRATION_LOST` | Another node won the bus. | Normal on a busy bus; not a fault on its own. |
| `CAN_ERR_RX_OVERFLOW` | A frame was dropped. | The bus is fine; the sketch is too slow. Filter harder or poll more often. |
| `CAN_ERR_TX_TIMEOUT` | The frame was abandoned. | Follows `sendAndWait` giving up. |
| `CAN_ERR_BUS_OFF` | The node removed itself after 256 transmit errors. | Fix the wiring, then re-enter `CAN_NORMAL`. |
| `CAN_ERR_UNKNOWN` | Something went wrong and the chip cannot say what. | MCP2515 only. |

`const char* toString(CanBusError error)` renders it.

### `struct CanErrorCounters`

```cpp
uint8_t transmit_errors;   // TEC
uint8_t receive_errors;    // REC
bool    error_warning;     // either counter has reached 96
bool    error_passive;     // either has reached 128
bool    bus_off;           // 256 transmit errors; the node left the bus
bool    rx_overflow;       // a frame was dropped
bool    healthy() const;
```

Every CAN node counts its own faults, and reading those counters is the single
most useful thing you can do on a bus that "does not work". A transmit count
that climbs to 128 and stops means nothing is acknowledging.

### `struct CanDiagnostics`

```cpp
CanErrorCounters counters;
CanBusError      last_error;
uint16_t         frames_sent;
uint16_t         frames_received;
uint16_t         frames_dropped;       // receive overflows since begin()
uint16_t         send_failures;        // sends abandoned after a timeout
uint16_t         error_free_messages;  // MCP2518FD only; 0 on the MCP2515

bool     healthy() const;
uint16_t sendLossPermille() const;
```

`sendLossPermille()` is the number to watch. It is the share of attempted
transmissions that were abandoned, in parts per thousand. A steady non-zero
figure means the bus is marginal even though nothing has gone bus-off yet —
exactly the failure that otherwise goes unnoticed until it becomes total.

`error_free_messages` comes from the MCP2518FD's own counter of frames that went
through without a single fault. When it stops keeping pace with
`frames_received`, the bus is retrying.

### `Status diagnostics(CanDiagnostics* out)`

Reads the counters, works out the last fault, and returns the running totals.

**On the MCP2518FD** `last_error` is *measured*: the part records which protocol
fault its engine saw, separately for the arbitration and data phases.

**On the MCP2515** it is *inferred*, because there is no such register. Bus-off
and receive overflow are exact; a message-error interrupt becomes
`CAN_ERR_UNKNOWN`; and a transmit count that has climbed while nothing has been
received is reported as `CAN_ERR_NO_ACK`, which is what it nearly always is.

```cpp
CanDiagnostics health;
if (can.driver().diagnostics(&health) == NB_OK) {
  Serial.print(F("TEC "));   Serial.print(health.counters.transmit_errors);
  Serial.print(F("  lost ")); Serial.print(health.sendLossPermille());
  Serial.print(F("/1000  ")); Serial.println(toString(health.last_error));
}
```

### `Status clearDiagnostics()`

Zeroes the software counters and the chip's latched error flags.

### `Status errorCounters(CanErrorCounters* counters)`

Just the counters, when the full picture is more than you need.

---

## Controller pins

Both controllers bring out pins beyond SPI and `INT`. Most breakouts leave them
unpopulated - the HW-184 has pads for all six and fits none - but the larger
boards and any custom PCB have them, and they are the difference between polling
over SPI and reacting in hardware.

### MCP2515: `RXnBF` and `TXnRTS`

#### `Status setBufferPin(uint8_t index, CanBufferPinMode mode)`

| Parameter | Type | Meaning |
| --- | --- | --- |
| `index` | `uint8_t` | 0 for `RX0BF`, 1 for `RX1BF`. |
| `mode` | `CanBufferPinMode` | `CAN_PIN_DISABLED` (high impedance), `CAN_PIN_RX_INTERRUPT` (goes LOW when that buffer fills), `CAN_PIN_OUTPUT` (a plain digital output). |

```cpp
can.driver().setBufferPin(0, CAN_PIN_RX_INTERRUPT);
```

A **per-buffer** receive interrupt rather than the one shared `INT` line, so an
ISR knows which buffer to read without an SPI transaction first.

#### `Status writeBufferPin(uint8_t index, bool level)`

Drives a pin that is in `CAN_PIN_OUTPUT` mode - two spare outputs on the far
side of the SPI bus.

#### `Status setRequestPin(uint8_t index, CanRequestPinMode mode)`

| Parameter | Type | Meaning |
| --- | --- | --- |
| `index` | `uint8_t` | 0, 1 or 2, matching the transmit buffer. |
| `mode` | `CanRequestPinMode` | `CAN_PIN_INPUT` or `CAN_PIN_TX_REQUEST`. |

In `CAN_PIN_TX_REQUEST` mode **a falling edge transmits whatever is already
loaded in that buffer**, with no SPI involved. That is how you get a frame onto
the wire with deterministic latency regardless of what the SPI bus is doing.

Only writable in configuration mode.

```cpp
can.driver().setMode(CAN_CONFIG);
can.driver().setRequestPin(0, CAN_PIN_TX_REQUEST);
can.driver().setMode(CAN_NORMAL);

can.driver().stageFrame(0, frame);     // load it, do not send
// a falling edge on TX0RTS now puts it on the wire
```

#### `Status readRequestPin(uint8_t index, bool* level) const`

Reads a `TXnRTS` pin in `CAN_PIN_INPUT` mode. The state is readable in either
mode, so this also confirms that a hardware trigger is idle.

#### `Status stageFrame(uint8_t buffer_index, const CanFrame& frame)`

Loads a frame into one specific buffer **without transmitting**. Release it
either with a falling edge on `TXnRTS` (see `setRequestPin`) or in software
with `requestSend`.

A staged buffer has no `TXREQ` set, so `send()` still counts it as free and
**will overwrite it**. Release what you stage before calling `send()` again, or
stage into `TXB2` and leave the lower buffers for ordinary traffic.

#### `Status requestSend(uint8_t buffer_index)`

The software half of `stageFrame`. Without it a staged frame can only be
released by a hardware edge, and most breakouts - the HW-184 among them - leave
the `TXnRTS` pins unpopulated.

#### `Status requestSendMask(uint8_t mask)`

Releases several staged buffers in **one SPI transaction**, which is the only
way to make their transmissions genuinely simultaneous.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `mask` | `uint8_t` | Bit 0 = TXB0, bit 1 = TXB1, bit 2 = TXB2. |

```cpp
can.driver().stageFrame(0, first);
can.driver().stageFrame(1, second);
can.driver().requestSendMask(0x03);    // both, together
```

Which one reaches the wire first is then decided by `setTransmitPriority` -
and, where those are equal, by buffer number, **the highest winning**. That
catches people out, because load order looks like it ought to decide.

#### `Status setTransmitPriority(uint8_t index, CanTransmitPriority priority)`

`CAN_PRIORITY_LOWEST`, `_LOW`, `_HIGH`, `_HIGHEST`. Every buffer starts at
lowest, so raising one is enough to make it jump the queue - useful when a late
frame is worse than a dropped one.

### MCP2518FD: `GPIO0` and `GPIO1`

`INT0` and `INT1` double as general-purpose pins.

| Signature | Description |
| --- | --- |
| `Status setPinMode(uint8_t index, bool general_purpose)` | `false` = interrupt output (the reset default), `true` = GPIO. |
| `Status setPinDirection(uint8_t index, bool is_input)` | |
| `Status writePin(uint8_t index, bool level)` | |
| `Status readPin(uint8_t index, bool* level) const` | |
| `Status setInterruptOpenDrain(bool open_drain)` | Lets several controllers share one interrupt line into the MCU. |
| `Status setStartOfFrameOutput(bool enabled)` | Puts the start-of-frame signal on `CLKO`, which is what a logic analyser needs to trigger on the start of a CAN frame. |

```cpp
canfd.driver().setPinMode(0, /*general_purpose=*/true);
canfd.driver().setPinDirection(0, /*is_input=*/false);
canfd.driver().writePin(0, true);
```

---

## CanTransceiver

For boards with no controller of their own — SN65HVD230, TJA1050/51,
MCP2551/2562, ATA6560 — paired with an MCU that has CAN built in.

There is nothing to drive but the mode pin, and that pin is nearly always why a
brand-new module stays silent: left floating, most of these sit in standby, and
the MCU's CAN peripheral reports no errors at all because it is transmitting
happily into a disconnected transceiver.

```cpp
enum CanTransceiverControl : uint8_t {
  XCVR_PIN_UNUSED,     // the pin is hard-wired on the board
  XCVR_STANDBY_HIGH,   // STB / S: HIGH = standby     (TJA1050, ATA6560)
  XCVR_STANDBY_LOW,    // inverted variants
  XCVR_ENABLE_HIGH,    // EN: HIGH = enabled
  XCVR_SLOPE_RS        // RS with a resistor to GND: LOW = full speed
};
```

| Signature | Description |
| --- | --- |
| `Status normal()` | Full-speed participating mode. Call in `setup()`, before the MCU's CAN peripheral starts. |
| `Status standby()` | Driver off. `NB_UNSUPPORTED` when no pin is configured. |
| `bool controllable() const` | `false` when the board ties the pin down itself. |

Four helpers pick the right polarity for you:

```cpp
CanTransceiver sn65hvd230(uint8_t rs_pin);    // silkscreen RS
CanTransceiver tja1050(uint8_t s_pin);        // silkscreen S
CanTransceiver ata6560(uint8_t stb_pin);      // silkscreen STB
CanTransceiver mcp2551(uint8_t rs_pin);       // silkscreen RS
```

```cpp
CanTransceiver transceiver = sn65hvd230(A0);
void setup() {
  transceiver.normal();     // before the MCU's own CAN driver starts
}
```

---

## Debugging

Both controllers implement the full [probe interface](probe.md):

| Signature | Description |
| --- | --- |
| `Status probe(ProbeVisitor visit, void* context) const` | Dumps every register by datasheet name, decoded. |
| `Status selfTest(SelfTestResult* out, bool include_loopback = false)` | Walks the bring-up chain and stops at the first fault. |

```cpp
SelfTestResult result;
can.selfTest(&result, /*include_loopback=*/true);
printSelfTest(Serial, result);
```

The loopback stage sends a frame through the controller's internal loopback and
checks it comes back byte for byte. It needs no bus at all, so it cleanly
separates "the board is broken" from "the bus is broken".

See [debugging probes](probe.md) for what each controller reports.

---

## Bit-timing solvers

NiusBus computes the timing registers rather than looking them up in a table, so
odd rates and unusual crystals work. Both solvers are plain functions with no
hardware dependency, and both are covered by the host-side tests.

### `Status solveMcp2515Timing(uint32_t crystal_hz, uint32_t bits_per_second, Mcp2515Timing* out, uint8_t sample_point_pct = 75)`

| Parameter | Type | Meaning |
| --- | --- | --- |
| `crystal_hz` | `uint32_t` | `8000000`, `16000000`, `20000000`. |
| `bits_per_second` | `uint32_t` | Any rate, including 33333 for J1939 and 83333. |
| `out` | `Mcp2515Timing*` | Filled in on success. |
| `sample_point_pct` | `uint8_t` | 50–90. |

**Returns** — `NB_UNSUPPORTED` if nothing lands within 0.5 % of the request.

```cpp
struct Mcp2515Timing {
  uint8_t  cnf1, cnf2, cnf3;
  uint32_t actual_bps;
  uint8_t  time_quanta;
  uint8_t  sample_point_pct;
};
```

`actual_bps` is what the registers really produce, which is worth printing — if
it is not what you asked for, that explains a lot.

### `Status solveMcp2518fdTiming(uint32_t crystal_hz, const CanFdBitRate& rate, Mcp2518fdTiming* out, uint8_t nominal_sample_pct = 75, uint8_t data_sample_pct = 75)`

```cpp
struct CanFdBitRate    { uint32_t nominal_bps; uint32_t data_bps; };
struct Mcp2518fdTiming { uint32_t nbtcfg, dbtcfg, tdc;
                         uint32_t actual_nominal_bps, actual_data_bps; };
```

**Returns** — `NB_UNSUPPORTED` when either rate cannot be hit **exactly**, or
the crystal is not one the part can use.

| Helper | Returns | Description |
| --- | --- | --- |
| `mcp2518fdSystemClockHz(uint32_t crystal_hz)` | `uint32_t` | The core clock that crystal produces, or `0` if unusable. |
| `mcp2518fdNeedsPll(uint32_t crystal_hz)` | `bool` | `true` for 4 MHz. |
