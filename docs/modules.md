# Module reference

[← the book](README.md)

Every board NiusBus knows about, with the marking printed on it, the order of
its header pins, and the thing that most often goes wrong.

The same table is available at runtime — see `examples/01_ModuleCatalog`.

**How to read the pin lists.** They are transcribed in header order, left to
right as the labels appear on the board, with `|` separating one connector from
another. Where a seller ships the same PCB under several names, the entry is
keyed by the silkscreen rather than by the listing title.

**Two conventions worth internalising before you wire anything up:**

- `SO` is the *module's* output — it goes to your MCU's **MISO**. `SI` is the
  module's input — it goes to **MOSI**. Boards that instead print `MISO` and
  `MOSI` already mean the MCU's names. Getting this backwards is silent: the
  chip simply never answers, and the driver reports `NB_DEVICE_NOT_FOUND`.
- A pin name with a trailing `n`, a leading `/`, or an overbar is active LOW.
  `RSTn`, `SCSn`, `RE` and `INT` are all active LOW.

---

## CAN controllers (SPI)

These contain a full CAN protocol engine. Any MCU with SPI can drive one.

### MCP2515 + TJA1050 — `HW-184`

The board everybody starts with. Blue, about 40 × 28 mm, with a screw terminal
marked `H` and `L`.

```text
VCC  GND  CS  SO  SI  SCK  INT        |    H    L
```

| Pin | Goes to | Notes |
| --- | --- | --- |
| `VCC` | 5 V | The TJA1050 is a 5 V part. Feeding 3.3 V gives a driver too weak for a real bus. |
| `GND` | GND | |
| `CS` | any digital pin | Pass it to `Mcp2515(cs_pin, …)`. |
| `SO` | MISO | Module output. |
| `SI` | MOSI | Module input. |
| `SCK` | SCK | |
| `INT` | any digital pin | Active LOW. Optional, but it saves polling. |
| `H` / `L` | CANH / CANL | |

**Driver:** `Mcp2515`  ·  **Catalog key:** `mcp2515-hw184`

**The crystal.** Read the number stamped on the silver can next to the MCP2515.
Most HW-184 boards have 8 MHz; a large minority have 16 MHz. Tell the driver the
wrong one and every bit rate comes out at half or double speed, so the node
receives nothing and its TEC climbs. This is not a wiring fault and no amount of
re-soldering fixes it.

**The four headers.** Worth knowing before you put a jumper cap anywhere,
because two of them look alike and only one of them wants a cap:

| Ref | What it is |
| --- | --- |
| `J1` | **120 Ω termination select.** A bare 2-pin header with no labels. Cap on = terminator in circuit. |
| `J2` | The blue KF301-2P screw terminal: CANH / CANL. |
| `J3` | CANH / CANL as a **pin header**, marked `H` and `L`. The same two nets as `J2`, in parallel. |
| `J4` | SPI and power: `VCC GND CS SO SI SCK INT`. |

**Never put a jumper cap on `J3`.** Its two pins *are* CANH and CANL, so a cap
shorts the differential pair. The transceiver can then produce no differential
voltage at all, dominant and recessive become indistinguishable, and the bus is
dead — though the TJA1050 is short-circuit protected, so nothing burns. `J3` is
there so you can wire the bus with Dupont leads instead of a screwdriver: wire
*to* it, never *across* it.

**Termination.** `J1` fits the 120 Ω resistor, and it ships fitted. A CAN bus
wants exactly two — one at each physical end. Three nodes with all three
jumpers in place will not work.

If the silkscreen is unclear, settle it with a meter rather than guessing. With
the board disconnected, measure across the two screws of the CAN terminal:
**~120 Ω with the cap on and open with it off** is the terminator jumper. Near
0 Ω means a cap is shorting `H` to `L` somewhere.

**5 V logic.** The MCP2515's outputs swing to 5 V. Driving an ESP32, a Pi Pico
or any other 3.3 V MCU directly from `SO` will damage it over time. Use a level
shifter, or a divider on that one line.

---

### MCP2515 + TJA1050, 16 MHz — `HW-184 / 16.000`

Physically the same board with a different can.

**Driver:** `Mcp2515`, with a crystal of `16000000`
**Catalog key:** `mcp2515-16mhz`

---

### MCP2515 + MCP2551 — `MCP2515 CAN MODULE`

```text
VCC  GND  CS  SO  SI  SCK  INT        |    CANH  CANL
```

Same as the HW-184 except for the transceiver. The MCP2551 is strictly 5 V —
below about 4.5 V it stops driving the bus altogether while still looking
perfectly healthy from the MCU's side.

**Driver:** `Mcp2515`  ·  **Catalog key:** `mcp2515-mcp2551`

---

### NiRen MCP2515 — `NiRen MCP2515_CAN`

A common variant with the maker's name on the silkscreen. Same pinout as the
HW-184. Ships with the terminator jumper fitted.

**Driver:** `Mcp2515`  ·  **Catalog key:** `mcp2515-niren`

---

### Seeed CAN-BUS Shield — `CAN-BUS Shield V2.0`

An Uno shield with a DB9 connector and an SD card slot.

| Signal | Pin |
| --- | --- |
| CS | D9 on V2, D10 on V1 — selected by a solder jumper |
| INT | D2 |
| SPI | the usual D11 / D12 / D13 |

16 MHz crystal. If the shield seems dead, check which pad the CS jumper is on
before anything else.

**Driver:** `Mcp2515`, with a crystal of `16000000`
**Catalog key:** `seeed-can-shield`

---

### MCP25625 - `MCP25625`

```text
VCC  GND  CS  SO  SI  SCK  INT        |    CANH  CANL
```

An MCP2515 and a transceiver in one package, so the board is smaller and there
is one less thing to get wrong. Register-identical to the MCP2515, so the same
driver and the same crystal rules apply.

**Driver:** `Mcp2515`  ·  **Catalog key:** `mcp25625`

---

### Waveshare RS485 CAN HAT - `RS485 CAN HAT`

An MCP2515 on SPI plus an SP3485 on the UART, on one board.

**A 12 MHz crystal on most revisions** - not 8 and not 16. Read the can before
setting the bit rate; this is the board that catches out people who assume.

**Driver:** `Mcp2515`, with a crystal of `12000000`
**Catalog key:** `rs485-can-hat`

---

## CAN FD controllers (SPI)

### MCP2518FD + ATA6560 — `MCP2518FD CANFD`

```text
VCC  GND  CS  SO  SI  SCK  INT  STBY   |    H    L
```

| Pin | Goes to | Notes |
| --- | --- | --- |
| `VCC` | 3.3 V or 5 V | Check the regulator. The controller itself is 3.3 V. |
| `CS` | any digital pin | |
| `SO` / `SI` / `SCK` | MISO / MOSI / SCK | Good to 20 MHz SPI. |
| `INT` | any digital pin | Active LOW. |
| `STBY` | any digital pin, or GND | **Active HIGH.** Must be LOW to transmit. |

**Driver:** `Mcp2518fd`  ·  **Catalog key:** `mcp2518fd-ata6560`

**`STBY` is the one that catches people.** It controls the transceiver, not the
controller. Left floating, the ATA6560 sits in standby: the MCP2518FD reports a
perfectly successful transmission and nothing reaches the wire. Pass the pin to
the constructor — `Mcp2518fd can(9, 3, 4)` — and the library holds it low, or
tie it to ground.

**The clock.** Nearly every clone runs a 40 MHz can. A few run 20 MHz. The
Microchip evaluation boards use 4 MHz through the internal 10× PLL - pass
`4000000` and the driver switches the PLL on for you.

**Two bit rates.** CAN FD arbitrates at the nominal rate and — for frames with
BRS set — carries the payload at the data rate. Both ends must agree on both.
500 kbps / 2 Mbps is what most tools default to.

---

### MikroE CAN FD Click — `CAN FD click`

MCP2517FD with a 40 MHz can. Identical register file, identical driver. Signals
are mikroBUS-standard: `CS`, `SCK`, `MISO`, `MOSI`, `INT`, `STB`.

**Driver:** `Mcp2518fd`  ·  **Catalog key:** `mcp2517fd-click`

---

## CAN transceivers (no controller)

These are the physical layer only. They need an MCU that already has a CAN
peripheral — ESP32, STM32, Teensy 4.x, Arduino Uno R4 — and its own CAN library.
NiusBus contributes only the mode pin, via `CanTransceiver`.

See `examples/14_CanTransceiverOnly`.

### SN65HVD230 — `SN65HVD230` (the Waveshare "CAN Board" and its clones)

Sold as "VP230", which is the marking on the chip rather than a part number.
**Most of these boards do not bring `RS` out at all** — it is tied to ground
through a fixed 10 kΩ, and the header carries only four pins:

```text
3.3V  GND  RX  TX             |    CANH  CANL
```

| Pin | Notes |
| --- | --- |
| `3.3V` | **3.3 V only.** Not 5 V tolerant anywhere. |
| `GND` | |
| `TX` | to the transceiver's `D` input — wire it to the MCU's CAN **transmit** pin. Straight through, not crossed. |
| `RX` | from the transceiver's `R` output — wire it to the MCU's CAN **receive** pin. |
| `CANH` / `CANL` | usually a screw terminal, and often a 2-pin header in parallel with it. **That header is a bus tap, not a jumper** — a cap across it shorts CANH to CANL. The 120 Ω (marked `121`) is permanent. |

**The `RS` resistor is worth knowing about.** Look for an SMD part marked
`103` near the chip: that is 10 kΩ from `RS` to ground, which selects **slope
control at 15 V/µs**, not high-speed mode. Per the TI datasheet that raises the
transceiver's propagation delay from 85/120 ns (high speed) to 125/180 ns, and
pulse skew from 35 ns to 60 ns.

At 125–500 kbit/s that is comfortable. At **1 Mbit/s** a 180 ns high-to-low
delay is 18 % of the bit time and eats real margin at the sample point — so if
a bus is solid at 500 k and flaky at 1 M, this resistor is the first suspect,
not the bit-timing solver. Replacing `103` with a 0 Ω link gives high-speed
mode.

A part marked `121` is the 120 Ω terminator itself.

**Helper:** `sn65hvd230(rs_pin)`, for the minority of boards that do expose
`RS`  ·  **Catalog key:** `sn65hvd230`

---

### TJA1050 — `TJA1050`

```text
VCC  GND  TXD  RXD  S         |    CANH  CANL
```

5 V part. `S` LOW is normal, `S` HIGH is silent. Floating `S` is the reason a
brand-new board never transmits. The 5 V `RXD` output will damage a 3.3 V MCU.

**Helper:** `tja1050(s_pin)`  ·  **Catalog key:** `tja1050`

---

### TJA1051 — `TJA1051T/3`

Same shape as the TJA1050. The `/3` suffix adds a `VIO` pin so a 3.3 V MCU can
drive a transceiver running from 5 V — which is the clean fix for the level
problem above.

**Helper:** `tja1050(s_pin)`  ·  **Catalog key:** `tja1051`

---

### MCP2551 — `MCP2551`

```text
VCC  GND  TXD  RXD  RS        |    CANH  CANL
```

5 V only, 5 V `RXD`. `RS` behaves like the SN65HVD230's.

**Helper:** `mcp2551(rs_pin)`  ·  **Catalog key:** `mcp2551`

---

### TJA1042 — `TJA1042T/3`

```text
VCC  VIO  GND  TXD  RXD  STB  |    CANH  CANL
```

`STB` is active HIGH. The `/3` suffix adds `VIO` so a 3.3 V MCU can drive a
transceiver running from 5 V.

**Helper:** `ata6560(stb_pin)`  ·  **Catalog key:** `tja1042`

---

### SIT65HVD230 — `SIT65HVD230`

A common SN65HVD230 clone with the same pins, the same `RS` behaviour and the
same 3.3 V limit. If a board is marked this way, treat it as an SN65HVD230.

**Helper:** `sn65hvd230(rs_pin)`  ·  **Catalog key:** `sit65hvd230`

---

### MCP2562FD — `MCP2562FD`

```text
VDD  VIO  GND  TXD  RXD  STBY  |    CANH  CANL
```

CAN FD capable to 5 Mbps. `VIO` sets the logic level independently of `VDD`, so
a 3.3 V MCU and a 5 V bus supply coexist. `STBY` is active HIGH.

**Helper:** `ata6560(stby_pin)`  ·  **Catalog key:** `mcp2562`

---

### ATA6560 — `ATA6560`

```text
VCC  GND  TXD  RXD  STB       |    CANH  CANL
```

`STB` active HIGH — pull it LOW or the board is deaf and mute.

**Helper:** `ata6560(stb_pin)`  ·  **Catalog key:** `ata6560`

---

## RS-485

### MAX485 breakout — `RO RE DE DI`

The blue board, about 44 × 14 mm, with two screw terminals.

```text
VCC  A  B  GND                |    RO  RE  DE  DI  VCC  GND
```

| Pin | Goes to | Notes |
| --- | --- | --- |
| `VCC` | 5 V | The genuine MAX485 is 5 V only. |
| `RO` | UART RX | Receiver Output — the module's output. |
| `RE` | any digital pin | Receiver Enable, **active LOW**. |
| `DE` | any digital pin | Driver Enable, active HIGH. |
| `DI` | UART TX | Driver Input — the module's input. |
| `A` / `B` | the bus | `A` is non-inverting, `B` is inverting. |

**Driver:** `Rs485`  ·  **Catalog key:** `max485`

**Two pins or one.** `RE` and `DE` are always driven to opposite states, so
soldering them together and driving both from one pin costs nothing:

```cpp
Rs485 bus(Serial1, 9600, /*DE=*/3, /*RE=*/2);   // separate
Rs485 bus(Serial1, 9600, /*DE+RE=*/3);          // jumpered together
```

**Termination and bias.** 120 Ω across `A` and `B` at each physical end of the
run, and nowhere else. Long idle lines also want bias resistors (a few kΩ from
`A` to VCC and `B` to GND) so the receivers see a defined idle state rather than
noise; many boards have these fitted already.

**`A` and `B` labels are not reliable.** Some vendors print `D+`/`D-`, and some
print them the other way round from the standard. Swapping them costs nothing to
try and is the second thing to check after the baud rate.

---

### HW-0519 MAX485 board — `HW-0519`

Same pinout as above. Worth knowing: the chip fitted is often a 3.3 V clone
despite the 5 V marking on the board, so it will work from either supply.

**Driver:** `Rs485`  ·  **Catalog key:** `hw-0519`

---

### MAX3485 — `MAX3485` · SP3485 — `SP3485`

```text
VCC  A  B  GND                |    RO  RE  DE  DI  VCC  GND
```

The 3.3 V drop-ins for the MAX485. Identical pinout, identical `DE`/`RE`
polarity, so the same code drives them. These are what to use with an ESP32,
an STM32 or a Pi Pico.

**Driver:** `Rs485`  ·  **Catalog keys:** `max3485`, `sp3485`

---

### XY-017 — `XY-017` · XY-K485 — `XY-K485`

```text
VCC  GND  TXD  RXD            |    A  B
```

Automatic direction control: the board watches the UART's start bit and switches
the driver on itself. No enable pin, no timing to get right, one fewer MCU pin.

```cpp
Rs485 bus(Serial1, 9600);       // no enable pin at all
```

**Driver:** `Rs485` (`rs485AutoDirection`)
**Catalog keys:** `xy-017`, `xy-k485`

The trade-off is a fixed turnaround delay built into the hardware, which limits
the top baud rate — usually fine to 115200, and always fine at Modbus speeds.

---

### MAX13487E — `MAX13487`

```text
VCC  GND  RO  DI    |    A  B
```

Automatic direction control implemented *inside the transceiver* rather than by
an external timer, so unlike the XY-017 it works at any baud rate with no fixed
turnaround penalty. Use `rs485AutoDirection`.

**Driver:** `Rs485`  ·  **Catalog key:** `max13487`

---

### ADM2483 — `ADM2483`

```text
VDD1  GND1  RXD  TXD  DE   |    A  B  GND2
```

Magnetically isolated to 2.5 kV, with a real `DE` pin — so use
`rs485SharedEnable`, or `rs485SeparateEnables` if `RE` is broken out too. The
second ground belongs to the isolated side and must not be joined to the first.

**Driver:** `Rs485`  ·  **Catalog key:** `adm2483`

---

### Isolated RS-485 — `B0505S-1W`

```text
VCC  GND  RXD  TXD  EN        |    A  B  GND
```

An isolated DC-DC brick and optocouplers, so the bus side shares no ground with
the MCU. This is what to use between buildings, between machines with their own
earth, or anywhere a ground loop is plausible. `EN` behaves like `DE` and `RE`
tied together.

Note the third terminal on the bus side: that is the **isolated** ground, and it
must not be connected back to the MCU's.

**Driver:** `Rs485` (`rs485SharedEnable`)
**Catalog key:** `rs485-isolated`

---

### Waveshare RS485 boards

| Silkscreen | Pins | Notes |
| --- | --- | --- |
| `TTL TO RS485` | `VCC GND RXD TXD RSE` \| `A B` | 5 V. `RSE` is the direction pin. |
| `TTL TO RS485 (C)` | `VCC GND RXD TXD` \| `A B` | Isolated, automatic direction. |
| `RS485 TO TTL (B)` | `VCC GND RXD TXD` \| `A B GND` | DIN-rail, isolated. Terminator on a switch. |

**Driver:** `Rs485`
**Catalog keys:** `waveshare-rs485-5v`, `waveshare-rs485-iso`,
`waveshare-rs485-rail`

---

## Ethernet with the TCP/IP stack in hardware

The W5500 runs ARP, IP, ICMP, TCP and UDP inside the chip across eight sockets.
An 8-bit MCU only has to move payload bytes.

### W5500 Lite — `W5500 Lite` · USR-ES1 — `USR-ES1`

```text
NC  INT  RST  MISO  MOSI  SCS  SCLK  GND  3.3V  5V
```

| Pin | Goes to | Notes |
| --- | --- | --- |
| `3.3V` | 3.3 V | **Never 5 V here.** |
| `5V` | 5 V | Only on boards with their own regulator. Use one or the other, not both. |
| `SCS` | any digital pin | Active LOW. |
| `SCLK` / `MOSI` / `MISO` | SCK / MOSI / MISO | Already in MCU naming. Good to 80 MHz SPI on paper, 14 MHz in practice on jumper wires. |
| `RST` | any digital pin | Active LOW. Optional, but it makes reset reliable. |
| `INT` | any digital pin | Active LOW. Optional. |

**Driver:** `W5500`  ·  **Catalog keys:** `w5500-lite`, `usr-es1`

The signal pins are 5 V tolerant on genuine WIZnet silicon, so an Uno can drive
them without shifting. The supply pin marked `3.3V` is not, and 5 V there
destroys the board.

The magnetics can is usually marked `HanRun HR911105A` — that is the RJ45
jack's part number, not the controller's, and it appears on ENC28J60 boards too.
Do not identify a board by it.

---

### W5500 Ethernet Shield — `W5500 Ethernet Shield`

| Signal | Pin |
| --- | --- |
| SCS | D10 |
| SPI | D11 / D12 / D13 |
| SD card CS | D4 |

Pass `cs_pin` 10. **Drive D4 high before using the network**, or the SD card
slot fights the W5500 for MISO and both stop working — which looks exactly like
a dead Ethernet board.

**Driver:** `W5500`  ·  **Catalog key:** `w5500-shield`

---

### WIZ550io PoE — `WIZ550io PoE`

The same W5500 silicon behind a Power-over-Ethernet front end. Wait for `RDY`
after reset, as with the plain WIZ550io.

**Driver:** `W5500`  ·  **Catalog key:** `wiz550io-poe`

---

### WIZ850io — `WIZ850io` · WIZ550io — `WIZ550io`

```text
3.3V  GND  RSTn  SCSn  SCLK  MISO  MOSI  INTn          (WIZ550io adds RDY)
```

Genuine WIZnet modules with the magnetics on board. 3.3 V supply only. The
WIZ550io additionally carries a factory-assigned MAC address and a `RDY` pin —
wait for `RDY` to go high after reset before the first SPI access.

For the [WIZ850io two-header module](https://docs.wiznet.io/Product/ioModule/WIZ850io#pin-information),
J1 pins 1/2 are GND, 3 MOSI, 4 SCLK, 5 active-low chip select, and 6 INTn;
J2 pins 1–6 are GND, 3V3D, 3V3D, NC, RSTn, and MISO. Use the vendor's pin-1
orientation. Do not power it from the UNO R3 3.3 V pin; see [wiring](getting-started.md#ethernet-with-a-w5500).

**Driver:** `W5500`  ·  **Catalog keys:** `wiz850io`, `wiz550io`

---

### Listed for reference, not driven

| Board | Silkscreen | Why not |
| --- | --- | --- |
| Arduino Ethernet Shield | `W5100` | The W5100 uses a different SPI framing and a fixed memory map. Use the stock `Ethernet.h`. |
| WIZ820io | `WIZ820io` | W5200 silicon; its SPI frame differs from the W5500's. |
| LAN8720 | `LAN8720` | An RMII PHY, not an SPI device. Needs an MCU with an Ethernet MAC (ESP32, some STM32). |

---

## Ethernet MAC only

### ENC28J60 Ethernet Shield — `ENC28J60 SHIELD`

The shield form of the mini board: `CS` on D10, SPI on D11-D13. Still 3.3 V
logic and still around 180 mA, which the shield's own regulator may or may not
be sized for — measure it.

**Driver:** `Enc28j60`  ·  **Catalog key:** `enc28j60-shield`

---

### ENC28J60 — `ENC28J60` (or `HR911105A` on the magnetics)

```text
CLKOUT  INT  WOL  SO  SI  SCK  CS  RST  VCC  GND
```

| Pin | Goes to | Notes |
| --- | --- | --- |
| `VCC` | 3.3 V | **3.3 V only.** Draws ~180 mA — an Uno's on-board regulator cannot supply it. |
| `SO` | MISO | Module output, swings to 3.3 V. |
| `SI` | MOSI | 5 V tolerant on most modules; series resistors from an Uno are safer. |
| `SCK` | SCK | |
| `CS` | any digital pin | |
| `RST` | any digital pin | Active LOW. Optional. |
| `INT` | any digital pin | Active LOW. Optional. |
| `CLKOUT` | — | A divided copy of the 25 MHz oscillator. Leave it. |
| `WOL` | — | Wake-on-LAN output. Leave it. |

**Driver:** `Enc28j60`  ·  **Catalog keys:** `enc28j60-mini`, `enc28j60-hr911105a`

**This chip has no TCP/IP.** It moves raw Ethernet frames and nothing more. The
NiusBus driver gives you exactly that: send a frame, receive a frame, hardware
address filtering. It is the right chip for a private protocol between boards,
for watching traffic, and for feeding an external stack such as uIP — and the
wrong chip if you want sockets without writing one. Use a W5500 for that.

10BASE-T only, half duplex, no auto-negotiation. It will link to any modern
switch, at 10 Mbps.

---

## Serial-to-Ethernet bridges

These pipe a UART to a TCP or UDP socket. In normal operation you write bytes
and they come out of the network; NiusBus is for configuring them from the MCU
instead of from a Windows utility.

See `examples/13_SerialBridgeConfig`.

### USR-TCP232-T2 — `USR-TCP232-T2`

```text
VCC  GND  TXD  RXD  RST  CFG          |    RJ45
```

AT-style commands: `AT+NAME` reads, `AT+NAME=value` writes. Enter command mode
by sending `+++` and then the single letter `a`; the module answers `a+ok`.

**Driver:** `UsrTcp232`  ·  **Catalog key:** `usr-tcp232-t2`

### USR-TCP232-T24 — `USR-TCP232-T24`

Adds `RLD`; hold it low for five seconds to force a factory reset.

**Driver:** `UsrTcp232`  ·  **Catalog key:** `usr-tcp232-t24`

### USR-K7 — `USR-K7`

```text
3.3V  GND  TXD  RXD  RST  CFG  RLD    |    RJ45
```

The same AT command set as the TCP232 range, in a smaller module.

**Driver:** `UsrTcp232`  ·  **Catalog key:** `usr-k7`

---

### WIZ750SR — `WIZ750SR`

```text
3.3V  GND  TXD  RXD  RSTn  CFGn  HW_TRIG
```

Two-letter commands, one per line: the bare pair reads a setting, the pair
followed by a value writes it. `MC` reads the MAC, `LI 192.168.1.60` sets the
address, `SV` saves, `RT` reboots.

**Settings live in RAM until `SV`.** Reboot without saving and the whole session
is thrown away silently.

**Command mode** is `+++` with a quiet line either side — or, far more reliably,
pull `CFGn` low at power-up and the module never enters data mode at all.

**Driver:** `WizS2E`  ·  **Catalog key:** `wiz750sr`

### WIZ750SR-485 — `WIZ750SR-485`

RS-485 on the serial side instead of TTL; the module handles its own direction
control. `A` and `B` replace `TXD` and `RXD`.

**Driver:** `WizS2E`  ·  **Catalog key:** `wiz750sr-485`

### W5500S2E-S1 — `W5500S2E-S1` · WIZ550S2E-Z1 — `WIZ550S2E-Z1`

Same two-letter command set. The S1 is a boxed unit with its own RJ45; the Z1 is
a bare module meant to be soldered down.

**Driver:** `WizS2E`  ·  **Catalog keys:** `w5500s2e-s1`, `wiz550s2e-z1`
