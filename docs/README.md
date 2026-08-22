# The NiusBus book

Everything about the library, in the order you are likely to need it.

---

## Start here

| | |
| --- | --- |
| **[Getting started](getting-started.md)** | Wiring and a first sketch for each of the four buses. Read this one first. |
| **[Module reference](modules.md)** | All 48 boards: what is printed on them, the order of their pins, and the thing that catches everyone out. |
| **[Error handling](error-handling.md)** | The four error types, what each one means, and how to find a fault instead of guessing at it. |
| **[Troubleshooting](troubleshooting.md)** | Symptom, cause, fix — for CAN, RS-485, Modbus and Ethernet. |
| **[Debugging probes](api/probe.md)** | When none of the above is enough: register dumps and staged self-tests. |

## API reference

The full surface, one page per subject. Every entry gives the signature with
datatypes, a table explaining each parameter, what comes back, and a worked
example.

| | |
| --- | --- |
| **[API index](api/README.md)** | Start of the reference, with the cheat sheet. |
| [Core types](api/core.md) | `Status`, buffers, byte order, the shared helpers. |
| [CAN and CAN FD](api/can.md) | Frames, `Mcp2515`, `Mcp2518fd`, transceiver control, diagnostics. |
| [RS-485](api/rs485.md) | `Rs485`, wiring modes, turnaround timing. |
| [Modbus](api/modbus.md) | RTU master, TCP client, the codec, register arithmetic, statistics. |
| [Ethernet](api/ethernet.md) | `W5500` sockets and DHCP, `Enc28j60` raw frames, diagnostics. |
| [Serial bridges](api/serial-bridges.md) | `WizS2E` and `UsrTcp232` configuration sessions. |
| [Debugging probes](api/probe.md) | Register dumps and staged self-tests. |
| [Module catalog](api/catalog.md) | Looking boards up at runtime. |
| [Adapters](api/adapters.md) | The hardware seam, for porting and for testing. |

## Going deeper

| | |
| --- | --- |
| **[Architecture](architecture.md)** | The two layers, the design rules, and how to add a driver. |
| **[Porting](porting.md)** | Running NiusBus outside Arduino, and testing without hardware. |

---

## Conventions used throughout

**Numbers are numbers.** Frequencies are in hertz and bit rates in bits per
second, written out in full:

```cpp
can.begin(8000000, 500000);        // 8 MHz crystal, 500 kbps
```

**Constants are flat and prefixed**, so nothing needs a `::`. `NB_` marks a
status, and everything else takes the name of the bus it belongs to:

```cpp
NB_OK  NB_TIMEOUT  NB_DEVICE_NOT_FOUND
CAN_NORMAL  CAN_LOOPBACK  CAN_ERR_NO_ACK
RS485_AUTO_DIRECTION
MODBUS_READ_HOLDING_REGISTERS  MODBUS_LOW_WORD_FIRST
SOCKET_ESTABLISHED  ETH_ERR_LINK_DOWN
```

**Every fallible call returns a `Status`**, compared directly:

```cpp
Status status = can.begin(8000000, 500000);
if (status != NB_OK) Serial.println(toString(status));
```

**Output parameters are pointers, inputs are values or const references.** A
call that fills something in takes a pointer, so you can see at the call site
which argument is being written:

```cpp
CanFrame frame;
if (can.receive(&frame) == NB_OK) { /* frame is filled in */ }
```

**Nothing allocates.** No `new`, no `String`, no hidden buffers. Where a call
needs somewhere to put results, you supply it.
