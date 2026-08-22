# Architecture

[← the book](README.md)

How the library is put together, the rules it follows, and how to add a driver.

- [Two layers](#two-layers)
- [The hardware seam](#the-hardware-seam)
- [Design rules](#design-rules)
- [One API per category](#one-api-per-category)
- [Memory](#memory)
- [Adding a driver](#adding-a-driver)
- [Testing](#testing)

---

## Two layers

```text
    your sketch
        |
        v
  +---------------------------------------------------+
  |  Boards.h - the Arduino convenience layer          |
  |  Mcp2515  Mcp2518fd  Rs485  W5500  Enc28j60        |
  |  owns the SPI port, the pins, the clock            |
  +---------------------------------------------------+
        |                                    ^
        |  .driver()                         |  Arduino only
        v                                    |
  +---------------------------------------------------+
  |  the driver layer - portable, no Arduino at all    |
  |  Mcp2515Driver  W5500Driver  Rs485Driver  ...      |
  |  protocols: ModbusRtuMaster  ModbusTcpClient       |
  +---------------------------------------------------+
        |
        v
  +---------------------------------------------------+
  |  Adapters.h - four function-pointer structs        |
  |  SpiBus   DigitalOut/In   Clock   ByteStream       |
  +---------------------------------------------------+
        |                        |
        v                        v
   Platform.h              your own port,
   (Arduino)               or a test double
```

**The convenience layer** is what a sketch uses. Each class owns its SPI port,
its pins and its clock, and takes pin numbers in the constructor:

```cpp
Mcp2515 can(10, 2);
can.begin(8000000, 500000);
```

**The driver layer** underneath knows nothing about Arduino. It takes adapter
structs, which is what lets the same code run on an Uno, in an ESP-IDF project,
or in a host-side test with no hardware.

Every convenience object exposes `.driver()`, so reaching for the register level
never means rebuilding anything:

```cpp
can.driver().setClockOut(CAN_CLKOUT_DIV2);
can.driver().diagnostics(&health);
```

That is the whole point of the split: the easy path stays one line, and the hard
path is one call away rather than a different library.

---

## The hardware seam

Four structs, described in full in [the adapter reference](api/adapters.md).

| Struct | Purpose |
| --- | --- |
| `SpiBus` | Transfer bytes, with transaction brackets. |
| `DigitalOut` / `DigitalIn` | One pin. An invalid one is the "not wired" case. |
| `Clock` | `millis`, `micros`, `delayMicros`. |
| `ByteStream` | Block-oriented UART or socket. |

Function pointers rather than virtual methods or templates, for three reasons:

- **No vtable per driver**, which matters on a part with 32 KB of flash.
- **No template instantiation per pin or per port** — one `DigitalOut` type
  handles every pin because the pin number travels inside the `void* context`.
- **A test double is a struct literal**, not a class hierarchy.

The cost is one indirect call per hardware access, which is nothing next to the
SPI transfer it wraps.

### Why the clock is an adapter

Every timeout in the library is measured against `Clock`, never by counting
`delay()` calls. That makes timeouts correct whatever else the sketch is doing —
and it lets the tests drive time forward instantly instead of waiting for real
seconds to pass.

The original version of this library counted `delay(1)` iterations. It was wrong
whenever an interrupt fired, and untestable.

---

## Design rules

| Rule | Why |
| --- | --- |
| No `new`, no `delete`, no `String` | An Uno has 2 KB of RAM and no way to recover from fragmentation. |
| No recursion | The stack depth has to be knowable by reading the code. |
| Every fallible call returns `Status` | No exceptions, no error globals, no silent failure. |
| Nothing blocks without a timeout | A driver that can hang has no place in a control loop. |
| Buffers are members or caller-supplied | Never a large temporary on the stack. |
| Chip presence is verified in `begin()` | A driver that appears to work while doing nothing is worse than one that fails. |
| Every wire-format field is named after the datasheet | `CiFIFOCON1`, `ERXRDPT`, `Sn_TX_FSR` — so the code can be checked against the document. |
| Constants are flat and prefixed | `NB_OK`, `CAN_LOOPBACK`, `SOCKET_ESTABLISHED`. No `::` in user code. |
| Plain numbers for physical quantities | `begin(8000000, 500000)`, not an enum that needs a new entry for every rate. |

### Verifying the chip is there

Every driver reads a known-value register during `begin()`:

| Driver | Register | Expected |
| --- | --- | --- |
| MCP2515 | `CANSTAT` after reset | mode bits = configuration |
| MCP2518FD | `CiCON` after reset | `REQOP` = configuration |
| W5500 | `VERSIONR` | `0x04` |
| ENC28J60 | `EREVID` | 1–7 |

A dead SPI link reads back all-zeroes or all-ones, and neither can fake any of
these. The result is `NB_DEVICE_NOT_FOUND` instead of a driver that runs
silently and never works.

---

## One API per category

Modules of the same kind get the same calls for the same jobs. It is what makes
the library learnable rather than a collection of unrelated drivers.

**CAN.** `Mcp2515` and `Mcp2518fd` both implement `CanDriver`:

```cpp
begin(crystal_hz, bitrate_bps)
beginCanFd(crystal_hz, nominal_bps, data_bps)
setMode / send / sendAndWait / available / receive
setFilter(index, id, mask, extended)
acceptOnly / acceptAll
errorCounters / diagnostics / clearDiagnostics
abortPendingTransmissions
```

A sketch written for one runs on the other after changing the type of the
object. Where a chip cannot do something — CAN FD on an MCP2515 — the call
exists and returns `NB_UNSUPPORTED`, rather than being missing and breaking the
build.

**Where the hardware genuinely differs, the documentation says so** rather than
the API pretending otherwise. The MCP2515 has six filters but only two mask
registers, so filters 0–1 share a mask and 2–5 share another; the MCP2518FD
gives every filter its own. `setFilter` has the same signature on both, and
[the reference](api/can.md#filtering) explains the difference.

**Ethernet.** Both drivers share `MacAddress`, `Ipv4`, `EthLinkStatus`,
`EthError` and `EthDiagnostics`, and both offer `linkUp()`, `waitForLink()`,
`diagnostics()` and `clearDiagnostics()`. Above that they diverge honestly: one
has sockets and the other has frames, because that is what the chips are.

**Modbus.** `ModbusRtuMaster` and `ModbusTcpClient` have the same method names
and the same `ModbusError`, because the register model is identical. Only the
framing differs, and that is entirely inside the two classes.

**Serial bridges.** Both derive from `TextCommandSession`, so only the command
vocabulary differs.

---

## Memory

Everything is a member or caller-supplied. Nothing large is a temporary.

| Object | RAM |
| --- | --- |
| `Mcp2515` | ~40 bytes |
| `Mcp2518fd` | ~50 bytes |
| `Rs485` | ~50 bytes |
| `W5500` | ~50 bytes |
| `Enc28j60` | ~50 bytes |
| `ModbusRtuMaster` | `NIUSBUS_MODBUS_BUFFER` + ~30 bytes |
| `CanFdFrame` | `NIUSBUS_CANFD_MAX_PAYLOAD` + 10 bytes |

Measured on an Uno, whole sketch including `Serial`:

| Example | Flash | RAM |
| --- | --- | --- |
| `01_ModuleCatalog` — all 48 entries | 28 % | 21 % |
| `02_CanBasics` | 31 % | ~20 % |
| `07_ModbusRtuSensor` — with `SoftwareSerial` | 32 % | 44 % |

The catalog is the interesting one. Held as ordinary constants it cost 1812
bytes — 88 % of an Uno's RAM, for a lookup table. Everything in it now lives in
flash, strings included, and it costs 440 bytes with `Serial` included.

That is why the catalog is a separate include: the flash cost is real, and a
sketch that does not need it should not pay.

### Where the DHCP exchange lives

A DHCP message is 300 bytes and a reply can be 548. Building one in RAM on an
Uno is not possible alongside anything else.

Instead the driver assembles the message directly into the W5500's own transmit
buffer in 16-byte pieces, and scans the reply in place through the chip's
random-access peek. The whole exchange costs about 80 bytes of stack.

---

## Adding a driver

### An SPI chip

1. **New header** in `src/niusbus/`, including `Adapters.h`.

2. **A bus struct** naming the pins by their silkscreen labels:

   ```cpp
   struct MyChipBus {
     SpiBus     spi;
     DigitalOut chip_select;    // silkscreen CS
     DigitalOut reset_pin;      // silkscreen RST - optional
     DigitalIn  interrupt_pin;  // silkscreen INT - optional
     Clock      clock;

     bool valid() const {
       return spi.valid() && chip_select.valid() && clock.valid();
     }
   };
   ```

3. **The driver.** Every SPI access goes through `SpiSelection`, so no early
   return can leave CS asserted:

   ```cpp
   Status readRegister(uint8_t address, uint8_t* value) const {
     const uint8_t tx[2] = {address, 0x00};
     uint8_t rx[2] = {0, 0};
     SpiSelection selection(bus_.spi, bus_.chip_select);
     const Status status = selection.transfer(tx, rx, 2);
     if (status == NB_OK) *value = rx[1];
     return status;
   }
   ```

4. **`begin()` must prove the chip is there** before configuring it.

5. **If it belongs to an existing category, implement that category's
   interface** — `CanDriver`, `HalfDuplexTransport`, `FullDuplexTransport` — so
   the protocol layers work with it unchanged.

6. **An Arduino wrapper** in `Boards.h`, with a comment naming every
   constructor parameter.

7. **Include it** from `src/NiusBus.h`.

8. **A catalog entry** in `Catalog.h` with the real silkscreen, the real pin
   order, and the real gotcha.

9. **An example**, wiring table in the header comment.

10. **Tests** for whatever is pure logic — bit timing, frame encoding, a codec.
    That part needs no hardware and is where the bugs live.

### A protocol

Write it against `HalfDuplexTransport` or `FullDuplexTransport` and it will work
over RS-485, over TCP, and against a test double without knowing the difference.
That is how `ModbusRtuMaster` is tested with no hardware attached.

---

## What the seam buys you

Because the driver layer never touches Arduino, the awkward parts can be
checked on a PC, against the primary sources rather than against themselves:

- both bit-timing solvers, decoded back from the registers they produce and
  checked against the requested rate and sample point;
- the MCP2515 identifier encoding, including the `EXIDE` bit that the original
  version of this library never set — which silently turned every 29-bit frame
  into an 11-bit one;
- the MCP2518FD message-object layout, asserted field by field against the
  datasheet's T0/T1 definition;
- the Modbus CRC against the specification's own worked examples, the PDU codec,
  and the register arithmetic including word-swapped floats;
- RS-485 framing and turnaround against a fake UART and a fake clock;
- a full Modbus RTU round trip against a scripted slave — clean replies,
  corrupted CRCs, wrong unit ids, exceptions, silence, retries;
- the statistics and diagnostics accounting.

The fake clock is what makes this work: timeouts that would take real seconds
resolve instantly, because time only moves when the code under test asks it to.

What it cannot cover is the SPI register sequences themselves. Those are checked
by reading them against the datasheets, and by the field notes in
[the module reference](modules.md).
