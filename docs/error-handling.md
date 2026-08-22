# Error handling

[← the book](README.md)

A driver library is mostly error handling. This page sets out the four error
types NiusBus uses, why there are four rather than one, and how to use them to
*locate* a fault instead of guessing at it.

- [Four types, four questions](#four-types-four-questions)
- [Status](#status-what-the-call-did)
- [CanBusError](#canbuserror-what-the-can-bus-did)
- [ModbusError](#modbuserror-transport-versus-refusal)
- [EthError](#etherror-what-the-network-did)
- [Counting what gets lost](#counting-what-gets-lost)
- [Patterns worth copying](#patterns-worth-copying)

---

## Four types, four questions

| Type | Answers | Where |
| --- | --- | --- |
| `Status` | What did this **call** do? | Everywhere |
| `CanBusError` | What did the **CAN bus** do? | `CanDiagnostics::last_error` |
| `ModbusError` | Did the transport fail, or did the **slave refuse**? | Every Modbus call |
| `EthError` | What did the **network** do? | `EthDiagnostics::last_error` |

The split matters because a single code cannot answer both questions at once.
`sendAndWait()` returning `NB_TIMEOUT` tells you the frame did not get out. It
does not tell you whether you are alone on the bus, whether the bit rate is
wrong, or whether CANH and CANL are swapped. The bus-level error does.

One is *what happened*; the other is *why*. You need both.

---

## Status: what the call did

Returned by every fallible call. Compared directly:

```cpp
Status status = can.begin(8000000, 500000);
if (status != NB_OK) Serial.println(toString(status));
```

The full table is in [core types](api/core.md#status). Three are worth
singling out.

### `NB_NO_DATA` is not an error

It is what a receive call says when the bus is simply quiet. Treating it as a
failure produces a sketch that reports errors constantly while working
perfectly.

```cpp
Status status = can.receive(&frame);
if (status == NB_OK) {
  handle(frame);
} else if (status != NB_NO_DATA) {
  Serial.println(toString(status));    // a real problem
}
```

Or, more simply, poll `available()` first.

### `NB_DEVICE_NOT_FOUND` means the chip never answered

Every driver checks a known-value register during `begin()` — `VERSIONR` on the
W5500, the reset-state mode bits on the MCP2515, the revision register on the
ENC28J60. If that read comes back wrong, you get this instead of a driver that
appears to work and silently does nothing.

It almost always means one of:

- `CS` is on a different pin than the code thinks;
- `SO` and `SI` are swapped (`SO` is the *module's* output, so it goes to MISO);
- the board is not powered, or is on 3.3 V when it needs 5 V.

### `NB_TIMEOUT` versus `NB_NOT_READY`

`NB_NOT_READY` means *this end* is busy — every CAN transmit buffer is full, a
socket is not connected yet. Retry shortly and it will clear.

`NB_TIMEOUT` means *the other end* did not answer. Retrying the same way will
usually fail the same way.

---

## CanBusError: what the CAN bus did

```cpp
CanDiagnostics health;
can.driver().diagnostics(&health);
Serial.println(toString(health.last_error));
```

The full table is in the [CAN reference](api/can.md#diagnostics). What each
value points at:

| Error | Where to look |
| --- | --- |
| `CAN_ERR_NO_ACK` | **The common one.** Alone on the bus, wrong bit rate, missing terminator, or CANH/CANL swapped. |
| `CAN_ERR_STUFF`, `CAN_ERR_CRC`, `CAN_ERR_FORM` | Frames arrive but fail. Bit rate slightly off, or a noisy or unterminated line. |
| `CAN_ERR_BIT` | The wire does not read back what was driven. Shorted pair, or two nodes at different rates. |
| `CAN_ERR_RX_OVERFLOW` | The bus is fine and the sketch is too slow. Filter harder, or poll more often. |
| `CAN_ERR_BUS_OFF` | 256 transmit errors; the node removed itself. Fix the wiring first, then recover. |

### The MCP2515 cannot always tell you

There is no register on an MCP2515 that names the protocol fault. NiusBus
reports what it can work out — bus-off and overflow exactly, `CAN_ERR_NO_ACK`
when the transmit count has climbed while nothing has been received — and says
`CAN_ERR_UNKNOWN` rather than inventing a specific cause.

The MCP2518FD *does* have that register, separately for the arbitration and data
phases, so on that part `last_error` is measured rather than inferred. If you
are choosing a board and expect to debug the bus, that is a real argument for
the MCP2518FD.

### A timeout on a one-node bus is correct

CAN requires a second node to acknowledge every frame. With only one node on the
bus, `sendAndWait()` will always time out and TEC will climb to 128 and stop.
Nothing is broken. `CAN_ERR_NO_ACK` alongside it is the confirmation.

```cpp
if (can.sendAndWait(frame) != NB_OK) {
  CanDiagnostics health;
  can.driver().diagnostics(&health);
  if (health.last_error == CAN_ERR_NO_ACK &&
      health.counters.transmit_errors >= 128) {
    Serial.println(F("Nothing else is on this bus."));
  }
  can.abortPendingTransmissions();   // or it blocks the next frame
}
```

That last line matters: after a failed send the frame is still queued, and
without the abort the next one waits behind it forever.

---

## ModbusError: transport versus refusal

```cpp
ModbusError error = modbus.readHoldingRegisters(1, 0x0000, 4, values);

if (error.ok())            { /* values[] is filled in */ }
else if (error.refused())  { /* the slave said no */ }
else                       { /* nothing usable came back */ }
```

**A refusal is good news.** The slave is present, addressed correctly, and
speaking at the right baud rate — it just does not have the register you asked
for. That eliminates most of the search space in one call.

A timeout eliminates nothing.

| Outcome | What is already proven | What to check |
| --- | --- | --- |
| `refused()` | Wiring, address, baud rate | The register number. Try one lower: many vendors document 1-based addresses. |
| `NB_TIMEOUT` | Nothing | Slave address, then baud rate, then whether A and B are swapped. |
| `NB_CRC_MISMATCH` | Something is transmitting | Terminators, cable length, and whether the baud rate is exactly right. |
| `NB_PROTOCOL_ERROR` | A device answered | Two devices sharing an address, or a late reply from an earlier timeout. |

`describe()` prints whichever applies, so logging is one line:

```cpp
if (!error.ok()) Serial.println(error.describe());
```

---

## EthError: what the network did

```cpp
EthDiagnostics health;
eth.driver().diagnostics(&health);
Serial.println(toString(health.last_error));
```

`NB_TIMEOUT` from `connect()` could be a dead cable or a firewall.
`EthError` separates them:

| Error | Meaning |
| --- | --- |
| `ETH_ERR_LINK_DOWN` | No carrier. Cable, switch port, or PHY. |
| `ETH_ERR_CONNECT_TIMEOUT` | Carrier is fine; nothing answered. Wrong address, or a firewall. |
| `ETH_ERR_CONNECT_REFUSED` | The host is there and nothing is listening on that port. |
| `ETH_ERR_SEND_TIMEOUT` | The peer stopped acknowledging mid-transfer. |
| `ETH_ERR_RX_OVERFLOW` | Frames dropped; the MCU is not keeping up. |
| `ETH_ERR_DHCP_NO_OFFER` | No DHCP server answered. |
| `ETH_ERR_DHCP_NAK` | A server answered and refused — usually the address it picked is already taken. |

---

## Counting what gets lost

Single failures tell you little. **Rates tell you almost everything**, and they
are the only way to catch the failure mode that matters most in the field: a
link that works, mostly, and is slowly getting worse.

All three counters follow the same shape — running totals, a `healthy()`
predicate, and a loss figure in parts per thousand.

### CAN

```cpp
CanDiagnostics health;
can.driver().diagnostics(&health);

health.frames_sent;          // attempted
health.frames_received;
health.frames_dropped;       // receive overflows
health.send_failures;        // abandoned after a timeout
health.error_free_messages;  // MCP2518FD only
health.sendLossPermille();   // failures per thousand attempts
health.healthy();
```

On an MCP2518FD, watch `error_free_messages` against `frames_received`. When it
stops keeping pace, the bus is retrying — degrading, but not yet failing.

### Modbus

```cpp
const ModbusStatistics& s = modbus.statistics();

s.requests;  s.responses;  s.retries;
s.timeouts;  s.crc_errors;  s.frame_errors;  s.protocol_errors;
s.exceptions;
s.lost();            // timeouts + crc + frame + protocol
s.lossPermille();
s.healthy();
```

Modbus has no sequence numbers, so a lost request and a lost response look
identical — both are a timeout. What you *can* separate is the category, and
that is enough to know where to look:

| Dominant counter | Diagnosis |
| --- | --- |
| `timeouts` | Silence. A slave dropping off, or polling faster than it answers. |
| `crc_errors` | Corruption. Terminators, cable, or a baud rate that is close but not exact. |
| `protocol_errors` | Confusion. Shared addresses, or late replies still arriving. |
| `exceptions` | The link is healthy; you are asking for registers that do not exist. |

Retries are counted separately from requests, so one transaction that needed two
attempts is one request and one retry — the loss figure stays honest.

### Ethernet

```cpp
EthDiagnostics health;
enc.driver().diagnostics(&health);

health.frames_received;  health.frames_sent;
health.frames_dropped;   health.crc_errors;
health.send_failures;    health.connect_failures;
health.lossPermille();
health.healthy();
```

### What is normal

| Loss | Verdict |
| --- | --- |
| 0 | Healthy. |
| 1–5 per thousand | Marginal. Worth understanding before it gets worse. |
| 10+ per thousand | Something is wrong. Terminators and cable first. |
| 500+ | Configuration, not cabling. Bit rate, address, or wiring order. |

A watchdog that logs when loss crosses a threshold catches a degrading
installation weeks before it stops working:

```cpp
void checkHealth() {
  const ModbusStatistics& s = modbus.statistics();
  if (s.requests < 100) return;               // too early to judge

  if (s.lossPermille() > 10) {
    Serial.print(F("Modbus link degrading: "));
    Serial.print(s.lossPermille());
    Serial.println(F(" lost per 1000"));
  }
  if (s.requests > 10000) modbus.resetStatistics();   // rolling window
}
```

---

## Patterns worth copying

### Fail loudly at startup, quietly in the loop

A `begin()` that fails means nothing else will work, so stop and say why. A
receive that finds nothing is routine.

```cpp
void setup() {
  Status status = can.begin(8000000, 500000);
  if (status != NB_OK) {
    Serial.print(F("CAN setup failed: "));
    Serial.println(toString(status));
    for (;;) {}                  // no point continuing
  }
}
```

### Turn the status into advice

The examples do this, and it is worth carrying into your own code — the person
debugging at 2 a.m. may not be you.

```cpp
if (status == NB_DEVICE_NOT_FOUND) {
  Serial.println(F("No answer over SPI. Check CS, and check SO goes to MISO "
                   "and SI to MOSI - not the other way round."));
}
```

### Ask the bus, not just the call

```cpp
Status status = can.sendAndWait(frame);
if (status != NB_OK) {
  CanDiagnostics health;
  if (can.driver().diagnostics(&health) == NB_OK) {
    Serial.print(toString(status));
    Serial.print(F(" - bus says: "));
    Serial.println(toString(health.last_error));
  }
}
```

### Recover, do not just report

Some failures leave state behind that will break the *next* operation:

```cpp
can.abortPendingTransmissions();   // after a failed send
enc.driver().restartReceiver();    // after ETH_ERR_RX_OVERFLOW
socket.close();                    // after any TCP transport failure
```

### Never retry a refusal

The slave answered. Sending the same request again will get the same answer,
slower. The Modbus masters already know this and only retry transport failures.

---

## When the error codes are not enough

Sometimes every call returns `NB_OK` and the hardware still misbehaves - a
clone board that differs from the datasheet, a register that did not hold its
value, a configuration that drifted. For that there is a layer below the error
codes:

```cpp
SelfTestResult result;
can.selfTest(&result, /*include_loopback=*/true);
printSelfTest(Serial, result);

can.probe(printRegisterProbe, &Serial);   // every register, decoded
```

`selfTest()` walks the bring-up chain and stops at the first stage that fails,
naming the register, the value read and the value expected. `probe()` dumps
the rest. Both are machine-readable, so a script can diagnose a board without
anyone reading serial output.

The one check worth knowing about: every self-test writes a pattern to a
harmless register and reads it back. That separates a chip that is not there
from a chip you can read but not write - which is nearly always a disconnected
MOSI, and which no amount of staring at receive code will find.

Full details in [debugging probes](api/probe.md).

## See also

- [Troubleshooting](troubleshooting.md) — symptom, cause, fix, per bus.
- [`examples/03_CanDiagnostics`](../examples/03_CanDiagnostics) — the CAN error
  model in a running sketch.
- [`examples/05_CanFdAdvanced`](../examples/05_CanFdAdvanced) — precise fault
  reporting on the MCP2518FD.
- [`examples/08_ModbusRtuAdvanced`](../examples/08_ModbusRtuAdvanced) — Modbus
  statistics and address scanning.
- [`examples/12_Enc28j60RawFrames`](../examples/12_Enc28j60RawFrames) — Ethernet
  frame loss.
- [`examples/15_HardwareProbe`](../examples/15_HardwareProbe) — register dumps
  and self-tests for every module.
