# Debugging probes

[← API index](README.md) · [← the book](../README.md)

`niusbus/Probe.h`

A `Status` says a call failed. A bus error says roughly why. Neither says what
the silicon actually contains — which is the thing you need when the fault is
subtle, when the board is a clone that behaves differently from the datasheet,
or when whoever is debugging is not in the room.

Every driver answers two questions in a machine-readable way:

| Call | Question it answers |
| --- | --- |
| `selfTest(&result)` | Where does the bring-up chain break, and what is the evidence? |
| `probe(visitor, context)` | What does every register hold right now? |

- [selfTest](#selftest)
- [probe](#probe)
- [Writing a visitor](#writing-a-visitor)
- [Probe strings live in flash](#probe-strings-live-in-flash)
- [What each driver reports](#what-each-driver-reports)

---

## selfTest

### `Status selfTest(SelfTestResult* out)`
### `Status selfTest(SelfTestResult* out, bool include_loopback)` — CAN only

Walks the bring-up chain in order and **stops at the first stage that fails**,
recording the register, the value read, and the value that should have been
there.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `out` | `SelfTestResult*` | Filled in with the verdict. |
| `include_loopback` | `bool` | CAN only. Adds a frame round trip through the controller's internal loopback, which needs no bus but changes mode briefly. |

**Returns** — `NB_OK` when the test *ran*. Whether it *passed* is
`out->passed()`. A returned `NB_INVALID_ARGUMENT` means `out` was null; it does
not mean the hardware is faulty.

```cpp
SelfTestResult result;
can.selfTest(&result, /*include_loopback=*/true);
printSelfTest(Serial, result);
```

```text
self-test: FAIL at stage 'SPI link' - device not found
  cause: no answer from the chip - check CS, and that SO goes to MISO and SI to MOSI
  CANSTAT @0xE read 0x00, expected 0x80
```

### `struct SelfTestResult`

```cpp
ProbeStage  stage;             // the last stage attempted
Status      status;            // NB_OK when every stage passed
const char* detail;            // what went wrong, in plain language
const char* register_name;     // the register that shows it, or null
uint16_t    register_address;
uint32_t    observed;
uint32_t    expected;
bool        has_register;      // false when no single register explains it

bool passed() const;
```

`detail` and `register_name` are [probe strings](#probe-strings-live-in-flash),
not ordinary `const char*`.

### `enum ProbeStage`

The stages run in this order, so the one that fails tells you how far the
hardware got.

| Stage | Meaning | What it points at |
| --- | --- | --- |
| `PROBE_STAGE_WIRING` | The adapter structs are incomplete. | A bug in the sketch, caught before it touched hardware. |
| `PROBE_STAGE_SPI_LINK` | The chip does not answer its identity register. | `CS` on the wrong pin, `SO`/`SI` swapped, or no power. |
| `PROBE_STAGE_RESET` | It answers but will not reset. | A chip held in reset, or a marginal supply. |
| `PROBE_STAGE_OSCILLATOR` | The clock is not running, or the PLL will not lock. | The crystal or its load capacitors. |
| `PROBE_STAGE_CONFIG` | A write did not stick. | **MOSI disconnected**, or too fast an SPI clock. A read alone cannot catch this: a floating MISO can read plausibly. |
| `PROBE_STAGE_TIMING` | No bit timing is programmed. | `begin()` was never called, or the rate is unreachable. |
| `PROBE_STAGE_LOOPBACK` | The chip cannot talk to itself. | The fault is on the board, not out on the bus. |
| `PROBE_STAGE_LINK` | No carrier, no bus partner, no line activity. | Everything on the board is fine; the cable is not. |
| `PROBE_STAGE_COMPLETE` | Everything passed. | |

`toString(ProbeStage)` renders it.

Branching on the stage rather than the text is what lets a sketch react:

```cpp
if (!result.passed() && result.stage == PROBE_STAGE_LINK) {
  // the board is healthy; wait for someone to plug the cable in
  retryLater();
}
```

### The write-back check is the one worth knowing about

Every self-test writes a pattern to a harmless register and reads it back.
That single step separates the two failures that look identical from the
outside: a chip that is not there at all, and a chip you can read but not
write. The second is almost always a disconnected MOSI or an SPI clock the
wiring cannot carry, and no amount of staring at receive code will find it.

---

## probe

### `Status probe(ProbeVisitor visit, void* context) const`
### `Status probe(ProbeVisitor visit, void* context, uint8_t socket) const` — W5500

Reads every register worth looking at and hands each one to `visit`, decoded
where the bits mean something. Nothing is cached — this is the silicon as it
stands.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `visit` | `ProbeVisitor` | Called once per register. |
| `context` | `void*` | Passed straight through to the visitor. |
| `socket` | `uint8_t` | W5500 only. Which socket's block to include; `0xFF` for the common registers alone. |

**Returns** — `NB_OK`, or the status of the first failed read. Registers read
before the failure have already been visited.

```cpp
can.probe(printRegisterProbe, &Serial);
```

```text
  CANSTAT        @0x000E = 0x80  (configuration mode)
  CANCTRL        @0x000F = 0x87
  CNF1           @0x002A = 0xC0
  CNF2           @0x0029 = 0xA5
  CNF3           @0x0028 = 0x03
  EFLG           @0x002D = 0x00  (healthy)
  TEC            @0x001C = 0x00
  REC            @0x001D = 0x00
```

### `struct RegisterProbe`

```cpp
const char* name;         // exactly as the datasheet names it
uint16_t    address;
uint32_t    value;
uint8_t     width_bytes;  // 1, 2 or 4
const char* meaning;      // decoded, or null
```

`name` and `meaning` are [probe strings](#probe-strings-live-in-flash).

**A `meaning` that starts with a capital letter is the driver flagging
something wrong** — `"BUS OFF"`, `"NO CARRIER"`, `"OSCILLATOR NOT RUNNING"`.
Normal states are lower case. That convention lets a visitor spot trouble
without matching on text.

---

## Writing a visitor

`probe()` takes a callback rather than printing, so the readings can be used
for more than a console dump.

```cpp
typedef void (*ProbeVisitor)(const RegisterProbe& probe, void* context);
```

`printRegisterProbe` is the ready-made one; pass a `Print*` as the context.

### Counting what looks wrong

```cpp
struct Summary { uint8_t total; uint8_t suspicious; };

static void summarise(const RegisterProbe& probe, void* context) {
  Summary* summary = static_cast<Summary*>(context);
  ++summary->total;
  if (probe.meaning != 0 &&
      probeCharAt(probe.meaning, 0) >= 'A' &&
      probeCharAt(probe.meaning, 0) <= 'Z') {
    ++summary->suspicious;
  }
}

Summary summary = {0, 0};
can.probe(summarise, &summary);
```

### Comparing against a known-good board

Capture a fingerprint from a board that works, and compare later:

```cpp
static void accumulate(const RegisterProbe& probe, void* context) {
  uint32_t* hash = static_cast<uint32_t*>(context);
  *hash = (*hash * 31u) ^ probe.address ^ probe.value;
}

uint32_t fingerprint = 0;
can.probe(accumulate, &fingerprint);
if (fingerprint != kKnownGood) Serial.println(F("configuration has drifted"));
```

### Watching one register

```cpp
static void findEflg(const RegisterProbe& probe, void* context) {
  if (probe.address != 0x2D) return;
  *static_cast<uint32_t*>(context) = probe.value;
}
```

---

## Probe strings live in flash

Register names and explanations exist only to be read, and there are hundreds
of them. On an AVR an ordinary string literal is copied into RAM at startup,
which would make the debugging layer cost more memory than the driver it
debugs — on the very board most likely to need it.

So every `const char*` in this header points into flash, and must be read
through a helper rather than dereferenced:

| Function | Description |
| --- | --- |
| `char probeCharAt(const char* text, size_t index)` | One character. |
| `size_t probeTextLength(const char* text)` | Length, not counting the terminator. |
| `size_t probeCopyText(const char* text, char* buffer, size_t capacity)` | Copies into RAM, always NUL-terminating. |
| `void probePrintText(Print& out, const char* text)` | Prints without copying. Arduino only. |

```cpp
char name[16];
probeCopyText(probe.name, name, sizeof(name));   // correct

Serial.println(probe.name);                      // WRONG on AVR: prints rubbish
probePrintText(Serial, probe.name);              // correct
```

On every architecture except AVR these compile away to a plain pointer read, so
code written this way is portable either way.

`NB_TEXT("...")` is the macro that puts a literal there in the first place. You
only need it if you are adding probes to a driver of your own.

**What this buys**: `examples/15_HardwareProbe` uses 30 % of an Uno's RAM. Held
as ordinary literals the same sketch used 77 %.

### Printing helpers

| Function | Description |
| --- | --- |
| `void printRegisterProbe(const RegisterProbe&, void* context)` | A visitor that prints one aligned line. Context is a `Print*`. |
| `void printSelfTest(Print& out, const SelfTestResult&)` | Prints the whole verdict, register evidence included. |

Both are Arduino-only.

---

## What each driver reports

### Mcp2515

**Registers**: `CANSTAT` (mode decoded), `CANCTRL`, `CNF1`–`CNF3`, `EFLG`
(health decoded), `TEC`, `REC`, `CANINTE`, `CANINTF`, `RXB0CTRL`, `RXB1CTRL`,
`TXB0CTRL`–`TXB2CTRL`, `BFPCTRL`, `TXRTSCTRL`, `RXM0SIDH`, `RXM1SIDH`.

**Stages**: wiring → SPI link → configuration write-back → bit timing →
loopback (optional).

### Mcp2518fd

**Registers**: `CiCON` (mode decoded), `CiNBTCFG`, `CiDBTCFG`, `CiTDC`,
`CiINT`, `CiRXOVIF`, `CiTXREQ`, `CiTREC` (error state decoded), `CiBDIAG0`,
`CiBDIAG1` (**the exact protocol fault decoded**), `CiTXQCON`, `CiTXQSTA`,
`CiFIFOCON1`, `CiFIFOSTA1`, `CiFLTCON0`, `CiFLTOBJ0`, `CiMASK0`, `OSC` (clock
and PLL state decoded), `IOCON`, `DEVID`.

**Stages**: wiring → SPI link → **oscillator and PLL** → configuration
write-back → bit timing → loopback (optional).

`CiBDIAG1` is why this part is easier to debug than an MCP2515: it records
which fault the protocol engine saw — acknowledgement, stuffing, CRC, form or
bit — separately for the arbitration and data phases.

### W5500

**Registers**: `VERSIONR` (presence decoded), `MR`, `SHAR`, `SIPR`, `SUBR`,
`GAR`, `RTR`, `RCR`, `SIR`, `SIMR`, `PHYCFGR` (speed and duplex decoded). With
a socket index, also `Sn_SR` (state decoded), `Sn_MR`, `Sn_CR`, `Sn_IR` (events
decoded), `Sn_PORT`, `Sn_DPORT`, `Sn_TX_FSR`, `Sn_RX_RSR`, `Sn_RXBUF_SIZE`,
`Sn_TXBUF_SIZE`.

**Stages**: wiring → SPI link → configuration write-back → **MAC address set**
→ carrier.

The MAC check catches the common case of probing before `begin()` ran: an
all-zero `SHAR` means nothing else is configured either.

### Enc28j60

**Registers**: `EREVID` (presence decoded), `ECON1`, `ECON2`, `ESTAT` (decoded),
`EIR` (decoded), `EPKTCNT`, `ERXFCON`, `MACON1`, `MACON3`, `ERXST`, `ERXND`,
`ERXRDPT`, `ETXST`, `ETXND`, `PHSTAT2` (carrier decoded).

**Stages**: wiring → SPI link → **clock ready** → configuration write-back →
carrier.

### Rs485Driver

No registers to read, so the self-test checks what can be checked without a
peer: that the wiring description is complete and consistent, that a baud rate
was supplied, and — by watching the line for `listen_ms` — that nobody is
sitting on the bus transmitting.

```cpp
SelfTestResult result;
bus.selfTest(&result, /*listen_ms=*/100);
```

A stuck driver on a multi-drop line looks exactly like a peer that never
answers, and this is the cheapest way to tell them apart.

---

## Using this from an automated tool

The design goal was that a program — or an agent — can diagnose a board without
a human reading serial output.

```cpp
SelfTestResult result;
device.selfTest(&result);

// Machine-readable: an enum for the stage, an enum for the status, and the
// register evidence as numbers.
Serial.print(F("{\"stage\":"));   Serial.print(result.stage);
Serial.print(F(",\"status\":"));  Serial.print(result.status);
Serial.print(F(",\"reg\":"));     Serial.print(result.register_address);
Serial.print(F(",\"got\":"));     Serial.print(result.observed);
Serial.print(F(",\"want\":"));    Serial.print(result.expected);
Serial.println('}');
```

Every field is a number or an enum. The text fields exist for humans and can be
ignored entirely.

See [`examples/15_HardwareProbe`](../../examples/15_HardwareProbe) for the whole
thing, including a visitor that counts rather than prints.
