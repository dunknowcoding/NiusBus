# API reference

[← back to the book](../README.md)

One page per subject. Every entry gives the signature with its datatypes, a
table explaining each parameter, what comes back, and a worked example.

| Page | Covers |
| --- | --- |
| [Core types](core.md) | `Status`, `ConstBuffer`, `MutableBuffer`, byte order, helpers |
| [CAN and CAN FD](can.md) | `CanFrame`, `CanFdFrame`, `Mcp2515`, `Mcp2518fd`, `CanTransceiver`, diagnostics |
| [RS-485](rs485.md) | `Rs485`, `Rs485Driver`, `Rs485Wiring`, and `SerialLink` for a plain UART or RS-232 |
| [Modbus](modbus.md) | `ModbusRtuMaster`, `ModbusTcpClient`, `ModbusPdu`, register arithmetic, statistics |
| [Ethernet](ethernet.md) | `W5500`, `W5500Socket`, `Enc28j60`, addresses, DHCP, diagnostics |
| [Serial bridges](serial-bridges.md) | `WizS2E`, `UsrTcp232`, `TextCommandSession` |
| [Debugging probes](probe.md) | `probe`, `selfTest`, `RegisterProbe`, `SelfTestResult` |
| [Module catalog](catalog.md) | `catalogCount`, `catalogFind`, `CatalogEntry` |
| [Adapters](adapters.md) | `SpiBus`, `DigitalOut`, `Clock`, `ByteStream`, transports |

---

## The whole library on one page

Everything below is the complete public surface for ordinary use. Each line
links to the page that explains it.

### Setting up a module

```cpp
#include <NiusBus.h>
using namespace niusbus;

//                         cs   int  stby
Mcp2515   can(10, 2);            // MCP2515 CAN board
Mcp2518fd canfd(9, 3, 4);        // MCP2518FD CAN FD board
W5500     eth(10, 9);            // W5500 Ethernet, cs + reset
Enc28j60  enc(10, 9);            // ENC28J60 raw Ethernet, cs + reset
Rs485     bus(Serial1, 9600, 3, 2);   // stream, baud, DE pin, RE pin
```

### Starting it

```cpp
can.begin(8000000, 500000);                 // crystal Hz, bit rate
canfd.beginCanFd(40000000, 500000, 2000000);// crystal, arbitration, data
bus.begin();
eth.begin(localMac(1, 2, 3, 4), Ipv4(192,168,1,50), Ipv4(192,168,1,1));
enc.begin(localMac(1, 2, 3, 5));
```

### Moving data

```cpp
can.send(canFrame(0x123, payload, 4));          // CAN
can.receive(&frame);

bus.transmit(data, length);                     // RS-485
bus.receive(buffer, sizeof(buffer), &n, 500);

modbus.readHoldingRegisters(1, 0x0000, 4, values);   // Modbus
socket.write(ConstBuffer(data, length));             // TCP
enc.sendFrame(frame, length);                        // raw Ethernet
```

### Finding out what went wrong

```cpp
Status status = can.begin(8000000, 500000);
if (status != NB_OK) Serial.println(toString(status));

CanDiagnostics can_health;
can.driver().diagnostics(&can_health);
Serial.println(toString(can_health.last_error));

EthDiagnostics eth_health;
eth.driver().diagnostics(&eth_health);
Serial.println(eth_health.lossPermille());

Serial.println(modbus.statistics().lossPermille());
```

When that is not enough, every driver will dump its registers and walk its own
bring-up chain:

```cpp
SelfTestResult result;
can.selfTest(&result, /*include_loopback=*/true);
printSelfTest(Serial, result);
// self-test: FAIL at stage 'SPI link' - device not found
//   cause: no answer from the chip - check CS, and that SO goes to MISO
//   CANSTAT @0xE read 0x00, expected 0x80

can.probe(printRegisterProbe, &Serial);
```

The whole error model is set out in [error handling](../error-handling.md), and
the debugging layer in [debugging probes](probe.md).

---

## Reading the signatures

Every entry follows the same shape.

> ### `Status begin(uint32_t crystal_hz, uint32_t bitrate_bps)`
>
> One sentence on what it does.
>
> | Parameter | Type | Meaning |
> | --- | --- | --- |
> | `crystal_hz` | `uint32_t` | What the value means and what values are valid. |
>
> **Returns** — the values you may get back and what each implies.
>
> ```cpp
> // a worked example
> ```

Types are spelled out because they matter on an 8-bit MCU: a `uint8_t` count
stops at 255, and a `uint16_t` register address is not the same as the `uint8_t`
unit id sitting next to it in the argument list.

---

## Compile-time options

`#define` these before `#include <NiusBus.h>`.

| Macro | Type | Default | Effect |
| --- | --- | --- | --- |
| `NIUSBUS_MODBUS_BUFFER` | integer | `64` | Largest Modbus message in bytes, and the RAM each master object costs. `260` allows the protocol maximum of 125 registers in one call. |
| `NIUSBUS_CANFD_MAX_PAYLOAD` | integer | `64` | Size of `CanFdFrame::data`. Must be at least the `payload_bytes` the controller is configured with. Drop it to `16` or `8` on an AVR that only moves short frames. |
| `NIUSBUS_ENC28J60_MAX_FRAME` | integer | `1518` | Largest Ethernet frame the ENC28J60 driver will accept. |

```cpp
#define NIUSBUS_MODBUS_BUFFER 260      // room for 125 registers per call
#define NIUSBUS_CANFD_MAX_PAYLOAD 16   // short CAN FD frames only
#include <NiusBus.h>
```

Version identification:

| Macro | Type | Value |
| --- | --- | --- |
| `NIUSBUS_VERSION_STRING` | string literal | `"0.2.1"` |
| `NIUSBUS_VERSION_MAJOR` | integer | `0` |
| `NIUSBUS_VERSION_MINOR` | integer | `2` |
| `NIUSBUS_VERSION_PATCH` | integer | `1` |

| Constant | Type | Meaning |
| --- | --- | --- |
| `NB_NO_PIN` | `uint8_t` (`0xFF`) | Passed where a board does not have that pin wired. |

---

## Headers

`#include <NiusBus.h>` brings in everything except the catalog. The individual
headers are listed here for anyone reading the source.

| Header | Contents |
| --- | --- |
| `niusbus/Core.h` | `Status`, buffers, byte order, helpers |
| `niusbus/Probe.h` | `RegisterProbe`, `SelfTestResult`, flash-string helpers |
| `niusbus/Adapters.h` | `SpiBus`, `DigitalOut`, `Clock`, `ByteStream`, transports |
| `niusbus/Platform.h` | The Arduino implementations of those adapters |
| `niusbus/Can.h` | CAN frames, modes, diagnostics, `CanDriver`, `CanTransceiver` |
| `niusbus/CanFd.h` | `CanFdFrame`, DLC conversion |
| `niusbus/Mcp2515.h` | `Mcp2515Driver`, bit-timing solver |
| `niusbus/Mcp2518fd.h` | `Mcp2518fdDriver`, bit-timing solver |
| `niusbus/Rs485.h` | `Rs485Driver`, `Rs485Wiring` |
| `niusbus/Modbus.h` | Function codes, exceptions, CRC, PDU codec, register arithmetic |
| `niusbus/ModbusMaster.h` | `ModbusRtuMaster`, `ModbusTcpClient`, `ModbusStatistics` |
| `niusbus/Net.h` | `Ipv4`, `MacAddress`, `DhcpLease`, `EthError`, `EthDiagnostics` |
| `niusbus/W5500.h` | `W5500Driver`, `W5500Socket` |
| `niusbus/Enc28j60.h` | `Enc28j60Driver` |
| `niusbus/SerialBridge.h` | `TextCommandSession`, `WizS2EBridge`, `UsrTcp232Bridge` |
| `niusbus/Boards.h` | The Arduino convenience classes |
| `niusbus/Catalog.h` | The module catalog — reached through `<NiusBusCatalog.h>` |
