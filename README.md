<div align="center">

<h1>NiusBus</h1>

<b>Arduino drivers for the CAN, RS-485 and Ethernet modules that actually turn up in the post.</b>

<sub>The HW-184 with the wrong crystal &middot; the blue MAX485 with <code>RO RE DE DI</code> on the silkscreen<br>
the W5500 Lite &middot; the ENC28J60 that needs its own 3.3&nbsp;V supply</sub>

<br><br>

<a href="https://github.com/dunknowcoding/NiusBus"><img alt="version" src="https://img.shields.io/badge/version-0.2.2-1f6feb?style=for-the-badge"></a>
<a href="LICENSE"><img alt="licence" src="https://img.shields.io/badge/licence-MIT-3fb950?style=for-the-badge"></a>
<img alt="boards" src="https://img.shields.io/badge/boards-48-8957e5?style=for-the-badge">
<img alt="dependencies" src="https://img.shields.io/badge/dependencies-none-6e7681?style=for-the-badge">

<img alt="AVR" src="https://img.shields.io/badge/AVR-✓-2ea043?style=flat-square">
<img alt="megaAVR" src="https://img.shields.io/badge/megaAVR-✓-2ea043?style=flat-square">
<img alt="SAMD" src="https://img.shields.io/badge/SAMD-✓-2ea043?style=flat-square">
<img alt="ESP32" src="https://img.shields.io/badge/ESP32-✓-2ea043?style=flat-square">
<img alt="Renesas RA4" src="https://img.shields.io/badge/Renesas%20RA4-✓-2ea043?style=flat-square">

<br><br>

<a href="docs/getting-started.md"><b>Getting started</b></a> &nbsp;&bull;&nbsp;
<a href="docs/modules.md"><b>Module reference</b></a> &nbsp;&bull;&nbsp;
<a href="docs/api/README.md"><b>API book</b></a> &nbsp;&bull;&nbsp;
<a href="docs/troubleshooting.md"><b>Troubleshooting</b></a>

</div>

---

Every driver is written against a real board. Every pin in the documentation is
the label printed on that board. Nothing allocates, nothing blocks without a
timeout, and everything fits on an Uno.

```cpp
#include <NiusBus.h>
using namespace niusbus;

Mcp2515 can(/*cs_pin=*/10, /*int_pin=*/2);

void setup() {
  Serial.begin(115200);

  // begin(crystal_hz, bitrate_bps) - the number on the metal can, and the rate
  Status status = can.begin(8000000, 500000);
  if (status != NB_OK) Serial.println(toString(status));
}

void loop() {
  uint8_t data[] = {1, 2, 3};
  can.send(canFrame(/*id=*/0x100, data, 3));

  CanFrame frame;
  if (can.receive(&frame) == NB_OK) Serial.println(frame.id, HEX);
  delay(500);
}
```

---

## ✦ &nbsp;Why this one

<table>
<tr><td width="50%" valign="top">

**Named after what is printed on the board**

A `HW-184` is not "an MCP2515 module", it is a specific PCB with a specific
crystal and a jumper that ships in the wrong position. All 48 catalogued boards
are keyed by their silkscreen, with the pin order as labelled and the mistake
each one invites.

</td><td width="50%" valign="top">

**One API per category, not per chip**

`Mcp2515`, `Mcp2518fd`, and ESP32's on-chip `Esp32Twai` implement the same
classic-CAN interface, so moving between them changes only construction and
bring-up. Both Ethernet drivers share their address and diagnostic types.
Both Modbus masters share their method names.

</td></tr>
<tr><td valign="top">

**Errors that point somewhere**

`Status` says what the call did. A bus-specific code says what the *hardware*
did — a missing acknowledgement is not a stuff error is not a bus-off. Loss
statistics catch a link degrading weeks before it stops.

</td><td valign="top">

**Debuggable to the register**

Every driver will dump its registers by datasheet name and walk its own
bring-up chain, stopping at the first fault with the value it read and the value
it expected. Machine-readable, so a script can diagnose a board unattended.

</td></tr>
<tr><td valign="top">

**Honest about the hardware**

Where two chips genuinely differ the docs say so rather than the API pretending
otherwise — the MCP2515 has six filters but only two masks, and that is written
down instead of hidden.

</td><td valign="top">

**Sized for the small board**

No `new`, no `String`, no recursion. The 48-module catalog lives in flash and
costs 440 bytes of an Uno's RAM. The register-dump example costs 30 %.

</td></tr>
</table>

---

## ⬢ &nbsp;What it drives

| Module | You will know it by | Class |
| --- | --- | --- |
| MCP2515 + TJA1050 | `HW-184` on the PCB, 8 or 16 MHz can | `Mcp2515` |
| MCP2515 + MCP2551, MCP25625 | `MCP2515 CAN MODULE`, `NiRen MCP2515_CAN` | `Mcp2515` |
| MCP2518FD / MCP2517FD | `MCP2518FD CANFD`, usually with an ATA6560 | `Mcp2518fd` |
| ESP32 on-chip TWAI + transceiver | ESP32 family MCU plus SN65HVD230/TJA105x/compatible physical layer | `Esp32Twai` |
| MAX485 / MAX3485 / SP3485 | `RO RE DE DI` along one edge | `Rs485` |
| XY-017, XY-K485, MAX13487 | four pins, no enable pin | `Rs485` |
| Isolated RS-485 | a `B0505S-1W` brick, or an `ADM2483` | `Rs485` |
| W5500 | `W5500 Lite`, `USR-ES1`, `WIZ850io` | `W5500` |
| ENC28J60 | `ENC28J60`, `HR911105A` on the magnetics | `Enc28j60` |
| SN65HVD230, TJA1050/51/42, MCP2551/2562, ATA6560 | transceiver only, no controller | `CanTransceiver` |
| WIZ750SR, W5500S2E-S1, WIZ550S2E | serial-to-Ethernet bridge | `WizS2E` |
| USR-TCP232-T2 / T24 / K7 | serial-to-Ethernet bridge | `UsrTcp232` |

Protocols on top: **Modbus RTU** over RS-485, **Modbus TCP** over a W5500
socket, raw **Ethernet frames** over an ENC28J60.

`examples/01_ModuleCatalog` prints all 48 boards with their silkscreens, header
order and known gotchas. Full table in **[docs/modules.md](docs/modules.md)**.

---

## ⤓ &nbsp;Install

Copy the folder into your Arduino `libraries` directory, or:

```text
arduino-cli lib install --git-url <this repository>
```

No dependencies beyond `SPI` and, for the RS-485 examples on an Uno,
`SoftwareSerial`.

---

## ⏱ &nbsp;Five minutes to a working bus

<details open>
<summary><b>CAN</b></summary>

```cpp
Mcp2515 can(/*cs_pin=*/10, /*int_pin=*/2);
can.begin(/*crystal_hz=*/8000000, /*bitrate_bps=*/500000);

uint8_t payload[8] = {0};
can.sendAndWait(canFrame(0x7DF, payload, 8));

CanFrame frame;
while (can.available() && can.receive(&frame) == NB_OK) { /* ... */ }
```

Read the oscillator marking before choosing a rate. Examples 02, 03 and
15 use 8 MHz by default. Set `NIUSBUS_EXAMPLE_CAN_CLOCK_HZ` to `16000000UL`
for a confirmed 16 MHz oscillator. An 8 MHz oscillator configured as 16 MHz
halves the bus rate. The reverse doubles it. The clock setting only affects
timing. Confirm the board's supply, pinout and logic levels separately.

| Oscillator | 500 kbps at the default sample point | 1 Mbps |
|---|---|---|
| 8 MHz | 8 TQ, PS2 = 2, SJW = 1 | Rejected before SPI access |
| 16 MHz | 16 TQ, PS2 = 4, SJW = 3 | 8 TQ, PS2 = 2, SJW = 1 |

The solver enforces the [MCP2515 data sheet](https://ww1.microchip.com/downloads/en/DeviceDoc/MCP2515-Stand-Alone-CAN-Controller-with-SPI-20001801J.pdf)
sections 5.5 and 5.7 segment limits. It clamps the requested sample point to
the available segments and reports the computed result in example 03.
Check propagation delay and bit timing on the actual bus. Internal loopback
cannot prove the oscillator value. Table 13-2 permits clock inputs above
25 MHz up to 40 MHz only at 4.5–5.5 V.

The [Waveshare Pico-CAN-B schematic](https://files.waveshare.com/upload/1/13/PICO-CAN-B-sch.pdf)
shows Y1 at 16 MHz and a 3.3 V controller rail. The [product guide](https://www.waveshare.com/wiki/Pico-CAN-B)
names SIT65HVD230DR while the drawing labels SN65HVD230. Inspect the actual
part and solder links. The example's Uno wiring does not describe this carrier.

</details>

<details>
<summary><b>ESP32 on-chip CAN (TWAI)</b></summary>

```cpp
Esp32Twai can(/*tx_pin=*/5, /*rx_pin=*/4);

can.begin(/*bitrate_bps=*/500000);
can.acceptOnly(0x321);

uint8_t payload[2] = {0x12, 0x34};
can.sendAndWait(canFrame(0x321, payload, sizeof(payload)));
```

The ESP32 contains the CAN controller, but still needs an external transceiver
between TX/RX and CANH/CANL. The driver uses finite queues, rejects invalid
frames instead of truncating them, rechecks hardware-filtered frames in
software, retains error/loss diagnostics, and exposes bounded bus-off recovery.
Supported preset rates are 25, 50, 100, 125, 250, 500, 800 kbit/s and 1 Mbit/s.

For bursty or multi-sensor applications, size the receive and transmit queues
for the largest burst that can arrive while the application is servicing other
work. Prefer non-blocking `send()` and drain a bounded number of frames on each
loop pass. `sendAndWait()` is intended for simple request/response sketches; a
long wait can delay unrelated sensor work and allow a small receive queue to
overflow. Queue capacity is fixed at construction, so this remains heap-free.

</details>

<details>
<summary><b>Modbus RTU</b></summary>

```cpp
Rs485 bus(Serial1, 9600, /*de_pin=*/3, /*re_pin=*/2);
ModbusRtuMaster modbus(bus.driver());

Serial1.begin(9600);
bus.begin();

uint16_t values[4];
ModbusError error = modbus.readHoldingRegisters(/*unit=*/1, 0x0000, 4, values);
if (!error.ok()) Serial.println(error.describe());
```

`describe()` says either what the transport did (`timeout`, `CRC mismatch`) or
what the slave said (`illegal data address`). Those are different problems and
the API keeps them apart — a refusal means the wiring and the address are
already right.

</details>

<details>
<summary><b>Ethernet</b></summary>

```cpp
W5500 eth(/*cs_pin=*/10, /*reset_pin=*/9);

DhcpLease lease;
eth.beginDhcp(localMac(0xA1, 0xB2, 0xC3, 0x01), &lease);
```

Or static, or a TCP client, or a listening server — see examples 09 to 11.

</details>

<details>
<summary><b>Raw Ethernet frames</b></summary>

```cpp
Enc28j60 enc(/*cs_pin=*/10, /*reset_pin=*/9);
MacAddress mac = localMac(0xA1, 0xB2, 0xC3, 0x02);
enc.begin(mac);

enc.driver().sendFrame(broadcastMac(), mac, /*ether_type=*/0x88B5,
                       ConstBuffer(payload, length));
```

Two boards running `examples/12` find each other over ordinary Ethernet cable —
a private link between two MCUs with no addressing to configure.

</details>

---

## ⚠ &nbsp;When it does not work

Most of a driver library is error handling, so this one takes it seriously.

**`Status` says what the call did. A bus-specific code says what the hardware
did** — which is the half you can act on:

```cpp
if (can.sendAndWait(frame) != NB_OK) {
  CanDiagnostics health;
  can.driver().diagnostics(&health);
  Serial.println(toString(health.last_error));   // "no acknowledgement"
}
```

**Single failures tell you little; rates tell you almost everything.** Every
category keeps running totals, so a link that is slowly degrading is visible
long before it stops:

```cpp
Serial.println(modbus.statistics().lossPermille());   // lost per 1000
Serial.println(canHealth.sendLossPermille());
Serial.println(ethHealth.lossPermille());
```

**And when the error codes are not enough, go to the registers.** Every driver
walks its own bring-up chain and stops at the first fault:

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

```cpp
can.probe(printRegisterProbe, &Serial);
```

```text
  CANSTAT        @0x000E = 0x80  (configuration mode)
  CNF1           @0x002A = 0xC0
  EFLG           @0x002D = 0x20  (BUS OFF)
  TEC            @0x001C = 0xFF
```

Every field of a self-test is a number or an enum, so a script — or an agent —
can diagnose a board with nobody reading serial output.
See **[docs/api/probe.md](docs/api/probe.md)**.

---

## ▤ &nbsp;Examples

| Sketch | What it is for |
| --- | --- |
| `01_ModuleCatalog` | Identify a board from its silkscreen |
| `02_CanBasics` | Send and receive CAN frames |
| `03_CanDiagnostics` | **Run this when CAN does not work.** Timing report, error counters, filters, loopback |
| `04_CanFdBasics` | CAN FD frames at 500 kbps / 2 Mbps |
| `05_CanFdAdvanced` | Classic mode, filters, and precise fault reporting |
| `06_Rs485Loopback` | Prove RS-485 wiring before adding a protocol |
| `07_ModbusRtuSensor` | Poll a Modbus sensor, including 32-bit floats |
| `08_ModbusRtuAdvanced` | Writes, coils, **address scanning**, lost-packet statistics |
| `09_EthernetSetup` | W5500 link, static address, DHCP |
| `10_ModbusTcpClient` | Modbus TCP with automatic reconnect |
| `11_EthernetTcpServer` | A listening socket that echoes |
| `12_Enc28j60RawFrames` | Raw Ethernet between two boards |
| `13_SerialBridgeConfig` | Configure a WIZnet or USR bridge from the MCU |
| `14_CanTransceiverOnly` | The mode pin on transceiver-only boards |
| `15_HardwareProbe` | **Register dumps and self-tests for every module** |

---

## ⚙ &nbsp;How it is put together

Two layers, and you can work at either.

```text
  your sketch
      |
      v
  Mcp2515  Mcp2518fd  Rs485  W5500  Enc28j60      the Arduino layer:
  owns the SPI port, the pins, the clock          pin numbers in, one line
      |
      |  .driver()
      v
  Mcp2515Driver  W5500Driver  Rs485Driver  ...    the portable layer:
  ModbusRtuMaster  ModbusTcpClient                no Arduino anywhere
      |
      v
  SpiBus   DigitalOut/In   Clock   ByteStream     four function-pointer structs
      |                        |
      v                        v
  Platform.h              your own port,
  (Arduino)               or a test double
```

The driver layer has no idea Arduino exists, which is what makes it portable
and what lets the bit-timing solvers and protocol codecs be verified away from
hardware. Every convenience object exposes `.driver()`, so reaching for a
register never means rebuilding anything:

```cpp
can.driver().setFilter(0, 0x120, 0x7F0, false);
can.driver().setBufferPin(0, CAN_PIN_RX_INTERRUPT);
eth.driver().setRetryPolicy(50, 3);
```

**Memory**: no `new`, no `delete`, no `String`, no recursion. Buffers are
members or caller-supplied. The catalog and every probe string live in flash.

More in **[docs/architecture.md](docs/architecture.md)**.

---

## ▦ &nbsp;Documentation

Start at **[the book](docs/README.md)**.

| | |
| --- | --- |
| **[Getting started](docs/getting-started.md)** | Wiring and first sketch for each bus |
| **[Module reference](docs/modules.md)** | All 48 boards: silkscreens, pin order, quirks |
| **[Error handling](docs/error-handling.md)** | The four error types and how to use them |
| **[Debugging probes](docs/api/probe.md)** | Register dumps and staged self-tests |
| **[Troubleshooting](docs/troubleshooting.md)** | Symptom → cause → fix, per bus |
| **[API reference](docs/api/README.md)** | Every type and method, with parameters and examples |
| **[Architecture](docs/architecture.md)** | Layers, design rules, adding a driver |
| **[Porting](docs/porting.md)** | Running NiusBus outside Arduino |

---

## ✓ &nbsp;Verification

Every example is compiled for AVR, megaAVR, SAMD, ESP32 and Renesas RA4, so a
sketch that builds on one board builds on all of them.

The parts that are hard to get right are checked against the primary sources
rather than against themselves: both CAN bit-timing solvers are decoded back
from the registers they produce and compared with the requested rate and sample
point; the MCP2515 identifier encoding and the MCP2518FD message-object layout
are asserted field by field against the datasheets; the Modbus CRC is checked
against the specification's own worked examples; and RS-485 framing, echo
suppression and inter-frame timing are exercised against a simulated line.

Beyond that, the CAN, RS-485 and Modbus paths have been run on real hardware —
two nodes on a shared bus, with an independent CAN controller and an
independently written Modbus slave at the far end, so neither side of a test is
this library marking its own work.

## ✎ &nbsp;Contributing

Issues and pull requests are welcome. If you are adding support for a board,
[docs/architecture.md](docs/architecture.md) describes the driver layout and
the rules the rest of the library follows; the short version is no heap, no
`String`, no recursion, and strings in flash.

If you hit a board whose silkscreen does not match
[the module reference](docs/modules.md), that is worth reporting on its own —
the clones vary, and a photograph of the board is often the whole bug report.

## ⚖ &nbsp;Licence

MIT — see [LICENSE](LICENSE).

<div align="center">
<br>
<sub>Built by <b>dunknowcoding</b> at <b>NiusRobotLab</b></sub>
<br><br>
<sub><i>If a board in your drawer is not in the catalogue, open an issue with a photograph of the silkscreen.</i></sub>
</div>

### Arduino-ESP32 4.0 and classic TWAI

On ESP32-C5 and S31 the legacy TWAI calls are unavailable at link time.
The node backend handles classic frames only. Use one task per driver and
check the return value of every send. One borrowed TX frame is kept alive
until the completion interrupt. Further sends return `NB_NOT_READY`.
Filtering takes place after the RX queue, so size that queue for total
bus traffic. Mode changes and timeout recovery can recreate the node and
discard buffered RX frames. FD frames are ignored.

For bring-up, check TX/RX against the board labels and connect a compatible
CAN transceiver. Test loopback, then run example 16 on two terminated nodes
at 500 kbit/s. Verify acknowledgments, remote frames, mixed IDs, RX overflow,
a missing peer and bus-off recovery. Compile checks do not verify the bus.

### Hardware probe on an idle bench

Open `15_HardwareProbe` and set the host pins to match your board. The default
is MCP2515. For a W5500 define `PROBE_W5500` before the selector block in
the sketch, or set the Arduino CLI build property
`compiler.cpp.extra_flags=-DPROBE_W5500`. Use only one probe target.

For [WIZ850io](https://docs.wiznet.io/Product/ioModule/WIZ850io), check the
[V1.1 drawing](https://docs.wiznet.io/assets/files/wiz850io_sch_v110-3fcc19fc2acaf16f15c5f08f9c8330cb.pdf).
J1 carries MOSI, SCLK, chip select and INTn. MISO and RSTn are on J2.
Use regulated 3.3 V and common ground. With RSTn wired, the driver requests
600 µs low and 60 ms settling before SPI. Verify these on the actual board.
VERSIONR = 0x04 identifies the W5500 chip only.

Run the self-test before starting traffic. It temporarily changes CNF3 on
MCP2515 or RTR on W5500. Check both the call status and `result.passed()`.
If restoration cannot be verified, reinitialize the controller before using
the bus. A failed PHY register read is an I/O error. A successful read
showing no link is a separate condition. See the [W5500 register map](https://docs.wiznet.io/img/products/w5500/W5500_ds_v110e.pdf).
