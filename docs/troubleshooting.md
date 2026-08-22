# Troubleshooting

[← the book](README.md)

Symptom, cause, fix. Start with the section for your bus, and work down — the
entries are ordered by how often each turns out to be the answer.

**Before working through any of it, run
[`examples/15_HardwareProbe`](../examples/15_HardwareProbe).** It walks the
bring-up chain for your module and stops at the first thing that is wrong,
naming the register and the value it should have held. That usually turns a
search into a single answer.

- [Any SPI module](#any-spi-module)
- [CAN](#can)
- [RS-485](#rs-485)
- [Modbus](#modbus)
- [Ethernet](#ethernet)
- [Serial bridges](#serial-bridges)
- [Build and memory](#build-and-memory)

---

## Any SPI module

### `begin()` returns `NB_DEVICE_NOT_FOUND`

The chip did not answer its identity register. Nothing else will work until this
does.

1. **`SO` and `SI` are swapped.** `SO` is the *module's* output, so it goes to
   the MCU's **MISO**. `SI` is its input, so it goes to **MOSI**. Boards that
   print `MISO`/`MOSI` instead already mean the MCU's names. This is the single
   most common cause.
2. **`CS` is on a different pin than the code says.** Check the constructor
   argument against the wire.
3. **The board is not powered**, or is on 3.3 V when it needs 5 V. Measure it.
4. **Two SPI devices share a CS pin**, or a second device's CS is floating low
   and holding the bus.
5. **The SPI clock is too fast for the wiring.** Breadboards and long jumpers do
   not manage 14 MHz. Pass a slower `spi_hz` to the constructor.

```cpp
Mcp2515 can(10, 2, &SPI, 1000000);   // 1 MHz while debugging
```

### It works, then stops after a while

- Long unshielded jumper wires. Shorten them, or slow the SPI clock.
- An unstable supply — an ENC28J60 draws around 180 mA, which an Uno's regulator
  cannot provide.
- On an ENC28J60, a receive overflow that was never cleared. Poll
  `diagnostics()` and call `restartReceiver()` when `frames_dropped` climbs.

---

## CAN

**Run [`examples/03_CanDiagnostics`](../examples/03_CanDiagnostics) first.** It
starts in loopback, which exercises the controller and the SPI link with no bus
attached. If loopback works and the real bus does not, the fault is off the
board — which halves the search immediately.

### Nothing is received, and `sendAndWait` always times out

Read the error counters. `CAN_ERR_NO_ACK` with TEC stuck at 128 is the signature,
and it has four usual causes:

1. **The crystal is wrong.** Read the number on the metal can and pass exactly
   that. An 8 MHz board told it has 16 MHz runs every bit rate at half speed.
   This produces no error of its own — it looks exactly like bad wiring.
2. **You are the only node.** CAN requires a second node to acknowledge every
   frame. A single board can never transmit successfully, and that is correct
   behaviour, not a fault. Use `CAN_LOOPBACK` to test one board alone.
3. **Terminators.** 120 Ω at each physical end of the bus, and only at the ends.
   Most MCP2515 boards ship with one fitted on `J1` — so three boards straight
   out of the bag have three terminators and the bus does not work. Powered
   off, across the joined bus you want **60 Ω**. 40 Ω means a third terminator;
   120 Ω means only one.
4. **A jumper cap on `J3`.** `J3` is not a configuration header — it is CANH
   and CANL brought out as pins, marked `H` and `L`. A cap across it shorts the
   differential pair, and the symptom is a bus that is utterly silent rather
   than merely unreliable. `J1` is the bare unlabelled header next to it and is
   the only one that wants a cap. See [the module reference](modules.md).
5. **CANH and CANL are swapped.**

### Frames arrive corrupted, REC climbing

`CAN_ERR_STUFF` or `CAN_ERR_CRC`. The bit rate is close but not exact, or the
line is noisy. Print what the driver actually programmed:

```cpp
Serial.println(can.driver().timing().actual_bps);
Serial.println(can.driver().timing().sample_point_pct);
```

If `actual_bps` is not what you asked for, that is the answer. If it is, try a
sample point of 87 % — some CANopen and J1939 profiles expect it.

```cpp
Mcp2515Config config;
config.crystal_hz = 16000000;
config.bitrate_bps = 250000;
config.sample_point_pct = 87;
can.begin(config);
```

### Extended (29-bit) frames are not received

Filters. `acceptOnly(id, true)` configures the receive buffers for extended
identifiers only, and vice versa. `acceptAll()` takes everything.

### `frames_dropped` climbing, `CAN_ERR_RX_OVERFLOW`

The bus is fine and the sketch is too slow. Either filter in hardware so the
MCU never sees traffic it does not want, or drain the buffers more often:

```cpp
can.setFilter(0, 0x120, 0x7F0, false);   // only 0x120..0x12F reach the MCU
```

### The node went bus-off

256 transmit errors. Fix the wiring, then leave and re-enter normal mode:

```cpp
can.setMode(CAN_CONFIG);
can.setMode(CAN_NORMAL);
can.driver().clearDiagnostics();
```

If it goes bus-off again immediately, the wiring is not fixed.

### TEC is stuck at 128 and never reaches bus-off

This is correct, and it is worth understanding rather than chasing.

A node alone on the bus — or one whose only peer has gone away — gets no
acknowledgement, so `TEC` climbs by 8 per attempt and hits **128** almost
immediately. There it stops, and the node sits error-passive forever no matter
how long it keeps transmitting.

That is the standard working as intended. An error-passive transmitter that
sees an acknowledge error, and no dominant bit while sending its passive error
flag, does **not** increment `TEC`. If it did, the first node powered up in any
system would take itself off the bus before its neighbours finished booting.

**Bus-off requires real bus errors, not silence.** So:

| Signature | Means |
| --- | --- |
| `TEC` pinned at 128, `REC` low, error-passive | nobody is acknowledging — wrong bit rate, no second node, no terminator, or CANH/CANL swapped |
| `TEC` climbing past 128 to bus-off | genuine bus errors — noise, a shorted pair, a node at the wrong bit rate corrupting frames |

The driver reports the first case as `CAN_ERR_NO_ACK` from `diagnostics()`,
which it works out from that exact `TEC`/`REC` shape.

### A CAN FD board transmits nothing and reports success

`STBY`. It controls the transceiver, not the controller, and left floating the
transceiver sits in standby — the controller happily reports every transmission
as a success into a disconnected output. Pass the pin to the constructor:

```cpp
Mcp2518fd can(/*cs=*/9, /*int=*/3, /*stby=*/4);
```

The same applies to transceiver-only boards: `RS`, `S`, `STB` and `EN` all do
this, with inconsistent polarity. See
[`examples/14_CanTransceiverOnly`](../examples/14_CanTransceiverOnly).

### `beginCanFd` returns `NB_UNSUPPORTED`

Either the crystal is not one the part can use (only 40, 20 and 4 MHz are), or
that crystal cannot produce both requested rates **exactly**. CAN FD leaves no
tolerance for an approximate data phase. 500000/2000000 on a 40 MHz crystal
always works.

---

## RS-485

**Run [`examples/06_Rs485Loopback`](../examples/06_Rs485Loopback) before adding
a protocol.** It proves the transceiver, the direction control and the wiring
with nothing else in the way.

### Nothing is received

1. **`A` and `B` are swapped.** Some vendors print `D+`/`D-`, and some print
   them the other way round from the standard. It costs nothing to try.
2. **`RO` and `DI` are swapped.** `RO` is the module's output → the MCU's RX.
   `DI` is its input → the MCU's TX.
3. **The baud rate does not match.**
4. **Terminators.** 120 Ω at each end of the run, nowhere in between.
5. **No common ground** between nodes, on a non-isolated board.

### The last byte of every frame is corrupted

The driver is being switched off too early. On some cores `flush()` means "the
FIFO is empty" rather than "the shift register is empty". Lengthen the guard:

```cpp
Rs485Wiring wiring = rs485SeparateEnables(port, de, re);
wiring.turnaround_us = 2000;         // 0 = derive it from the baud rate
```

### The reply is missing its first bytes

The direction is switching back to receive too late, or the peer answers faster
than the turnaround. Shorten `turnaround_us`, or use an automatic-direction
board such as an XY-017, which has no turnaround to get wrong.

### It works at 9600 but not at 115200

On an Uno, `SoftwareSerial` is the limit — it cannot send and receive at once
and blocks interrupts while it works. It is reliable to about 38400. Use a board
with a real second UART, or slow the bus down.

### Frames run together, or split in the middle

The end-of-frame gap. Print what the driver computed:

```cpp
Serial.println(bus.driver().port().charTimeUs());
Serial.println(bus.driver().port().frameGapUs());
```

If these are wrong, the baud rate passed to the `Rs485` constructor does not
match the one passed to `Serial1.begin()`. They must be the same number.

---

## Modbus

### Every request times out

Work through it in this order — each step is cheaper than the last:

1. **Slave address.** Run the scan in
   [`examples/08_ModbusRtuAdvanced`](../examples/08_ModbusRtuAdvanced); press
   `?`. It finds any device that answers, on any address.
2. **Baud rate.** 9600 8N1 is the usual default; some devices ship at 4800.
3. **Wiring.** Everything in the [RS-485](#rs-485) section above.

### Everything returns "illegal data address"

Good news: the device is present and talking. The register number is wrong.

Vendors document either 0-based "protocol" addresses or 1-based "PLC" addresses,
where 40001 means holding register 0. **Try one lower.** Also check you are
using the right function — some values live in *input* registers (FC 04) rather
than holding registers (FC 03).

### A 32-bit value or float reads as nonsense

Word order. Modbus only moves 16-bit registers and vendors disagree about which
half comes first:

```cpp
float value;
modbus.readFloat32(1, 0x0010, &value);                          // try this
modbus.readFloat32(1, 0x0010, &value, MODBUS_LOW_WORD_FIRST);   // then this
```

If both halves look plausible on their own but the combination does not, this is
always the answer.

### Occasional CRC errors

Check `statistics()` to see how bad it really is:

```cpp
Serial.println(modbus.statistics().lossPermille());
```

A few per thousand: terminators, cable length, or a baud rate that is close but
not exact. Add a retry to ride it out while you fix the cause:

```cpp
modbus.options().retries = 2;
```

Hundreds per thousand: something is misconfigured, not marginal.

### `NB_BUFFER_TOO_SMALL` on a read

More registers than the buffer holds. Either read fewer at a time, or raise the
buffer:

```cpp
#define NIUSBUS_MODBUS_BUFFER 260     // the protocol maximum, 125 registers
#include <NiusBus.h>
```

`MODBUS_MAX_REGISTERS_PER_CALL` is the current limit — 29 by default.

### Modbus TCP connects but every request times out

The unit id. On a native TCP device it is usually ignored. Through an RTU
gateway it selects the serial slave behind the gateway, and the wrong value
reaches nothing. Try 1, then 255.

---

## Ethernet

### `begin()` returns `NB_DEVICE_NOT_FOUND`

See [any SPI module](#any-spi-module). On a W5500 this specifically means the
version register did not read `0x04`.

### The link never comes up

```cpp
if (eth.driver().waitForLink(10000) != NB_OK) {
  Serial.println(F("no carrier"));
}
```

- The cable, or the switch port.
- A fresh board takes a second or two to negotiate — call `waitForLink()` before
  anything else rather than assuming.
- Check the LEDs on the RJ45 jack. No lights at all usually means power.

### DHCP times out

1. **No carrier.** `waitForLink()` first; the exchange cannot work without it.
2. **A duplicate MAC address** on the segment. Change the digits you pass to
   `localMac()` — every board needs different ones.
3. Some switches take several seconds to bring a port out of spanning-tree
   listening. Raise the timeout to 30000 and try again.

`ETH_ERR_DHCP_NO_OFFER` means no server answered. `ETH_ERR_DHCP_NAK` means one
did and refused — usually the address it offered is already in use.

### `connect()` times out

`ETH_ERR_CONNECT_TIMEOUT` with the link up means nothing answered. Wrong
address, the server is not running, or a firewall is dropping the port — a
blocked port 502 looks exactly like a dead server.

`ETH_ERR_CONNECT_REFUSED` means the host is there and nothing is listening,
which is a much narrower problem.

### A listening socket accepts one client and then stops

The socket has to be recycled. After the client disconnects it lands in
`SOCKET_CLOSE_WAIT` or `SOCKET_CLOSED`, and it will not listen again until it is
closed and reopened. See
[`examples/11_EthernetTcpServer`](../examples/11_EthernetTcpServer) for the
state machine.

### The ENC28J60 loses frames

`ETH_ERR_RX_OVERFLOW` and a climbing `frames_dropped`. The chip has a small
buffer and no flow control, so a sketch that stalls loses frames silently.

- Tighten the hardware filter — leave `multicast` and `promiscuous` off.
- Poll more often.
- Call `restartReceiver()` when it happens.

### The ENC28J60 works briefly and then stops

Almost always power. It draws around 180 mA at 3.3 V, which an Uno's on-board
regulator cannot supply. Give it its own supply.

---

## Serial bridges

### The module ignores `+++`

It has to be quiet either side of the escape sequence. If the module is busy
forwarding traffic, it treats `+++` as ordinary payload and pushes it out to the
network.

**Pull `CFGn` low at power-up instead** — the module then never enters data mode
at all, and this always works.

### Commands are accepted but nothing changes after a reboot

On WIZnet modules, settings live in RAM until `save()`. Every call returns
`NB_OK` and the whole session is discarded on reboot.

```cpp
wiz.setLocalIp("192.168.1.60");
wiz.save();          // without this, nothing above survives
wiz.reboot();
```

`applyStaticConfiguration()` does the save and reboot for you.

### Nothing responds at all

The baud rate. A bridge left at 115200 will not hear you at 9600, and there is
no way to detect that from the MCU side — it just looks dead. Try the common
rates in turn, or hold the factory-reset pin.

---

## Build and memory

### "Low memory available, stability problems may occur"

Real, and worth fixing. Three knobs:

```cpp
#define NIUSBUS_MODBUS_BUFFER      32   // fewer registers per transaction
#define NIUSBUS_CANFD_MAX_PAYLOAD  16   // shorter CAN FD frames
#define NIUSBUS_ENC28J60_MAX_FRAME 256  // shorter Ethernet frames
#include <NiusBus.h>
```

Also: the catalog is a separate include for exactly this reason, and a
`CanFdFrame` is 64 bytes of payload each — do not keep several of them around.

### The sketch does not fit in flash

Include only what you use. `<NiusBus.h>` pulls in every driver, and the linker
discards what is unreferenced — but the catalog's strings are data and are only
discarded if you never include `<NiusBusCatalog.h>`.

### It compiles for an Uno but not for an ESP32, or the reverse

Please report it. Every example is compiled for AVR, megaAVR, SAMD, ESP32 and
Renesas RA4 before each release, so a gap is a bug rather than a limitation —
include the board you selected and the first error the compiler printed.

---

## Still stuck?

Two things narrow almost any problem down:

1. **Run the diagnostic example for your bus.** 03 for CAN, 06 for RS-485, 08
   for Modbus, 09 for Ethernet. Each is built to isolate the layer below the one
   you are trying to use.
2. **Print the diagnostics rather than guessing.** `toString()` exists for every
   status and every error code precisely so that a bug report — or a note to
   yourself — can say what the hardware actually reported.
