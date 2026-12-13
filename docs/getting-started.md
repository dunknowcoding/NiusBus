# Getting started

[← the book](README.md)

Four buses, four wiring diagrams, four first sketches. Pick the one you have.

- [Install](#install)
- [The shape of every NiusBus sketch](#the-shape-of-every-niusbus-sketch)
- [CAN with an MCP2515](#can-with-an-mcp2515)
- [CAN FD with an MCP2518FD](#can-fd-with-an-mcp2518fd)
- [RS-485 and Modbus RTU](#rs-485-and-modbus-rtu)
- [Ethernet with a W5500](#ethernet-with-a-w5500)
- [Raw Ethernet with an ENC28J60](#raw-ethernet-with-an-enc28j60)
- [Which serial port?](#which-serial-port)
- [Fitting in less RAM](#fitting-in-less-ram)

---

## Install

Copy the library folder into your Arduino `libraries` directory and restart the
IDE, or:

```text
arduino-cli lib install --git-url <this repository>
```

Then one include gets you everything:

```cpp
#include <NiusBus.h>
using namespace niusbus;
```

The `using namespace` is optional but makes the examples readable. Without it,
everything is `niusbus::Mcp2515`, `niusbus::NB_OK` and so on.

---

## The shape of every NiusBus sketch

Four things are the same across all the drivers.

### One object per module, constructed with its pin numbers

```cpp
Mcp2515 can(/*cs_pin=*/10, /*int_pin=*/2);
W5500   eth(/*cs_pin=*/10, /*reset_pin=*/9);
```

Writing the parameter name in a comment at the call site costs nothing and saves
the next reader — including you — from counting arguments.

### Numbers are numbers

Frequencies in hertz, bit rates in bits per second, written out in full:

```cpp
can.begin(8000000, 500000);      // 8 MHz crystal, 500 kbps
```

No enum to look up, and an unusual rate needs no new library entry:

```cpp
can.begin(16000000, 33333);      // 33.3 kbps, as J1939 uses
```

### Every fallible call returns a `Status`

Compared directly. No helper, no wrapper.

```cpp
Status status = can.begin(8000000, 500000);
if (status != NB_OK) {
  Serial.println(toString(status));   // "device not found", "timeout", ...
}
```

The ones you will meet most:

| Status | Meaning |
| --- | --- |
| `NB_OK` | It worked. |
| `NB_DEVICE_NOT_FOUND` | The chip did not answer. Wiring, or the CS pin. |
| `NB_NO_DATA` | Nothing queued right now. **Not an error** — poll again. |
| `NB_TIMEOUT` | The peer or the chip did not answer in time. |
| `NB_NOT_READY` | Busy, unconfigured, or in the wrong mode. |
| `NB_UNSUPPORTED` | The chip cannot do that. |

The full list is in [core types](api/core.md#status), and the whole error model
in [error handling](error-handling.md).

### The full driver is always one call away

Every convenience object exposes `.driver()`:

```cpp
can.driver().setClockOut(CAN_CLKOUT_DIV2);
can.driver().diagnostics(&health);
eth.driver().listen(0, 8080);
```

---

## CAN with an MCP2515

### Wiring

| Module (`HW-184`) | Arduino Uno |
| --- | --- |
| `VCC` | 5V |
| `GND` | GND |
| `CS` | D10 |
| `SO` | D12 (MISO) |
| `SI` | D11 (MOSI) |
| `SCK` | D13 |
| `INT` | D2 (optional) |
| `H` / `L` | CANH / CANL |

`SO` is the module's output, so it goes to MISO. `SI` is its input, so it goes
to MOSI. Reversing them is silent — you get `NB_DEVICE_NOT_FOUND` and nothing
else to go on.

**Before you power it on, read the number on the metal can.** 8 MHz and 16 MHz
boards are visually identical and the driver cannot tell them apart. Getting it
wrong halves or doubles every bit rate, and the symptom is a bus that receives
nothing at all.

### Sketch

```cpp
#include <NiusBus.h>
using namespace niusbus;

Mcp2515 can(/*cs_pin=*/10, /*int_pin=*/2);

void setup() {
  Serial.begin(115200);

  // begin(crystal_hz, bitrate_bps)
  Status status = can.begin(8000000, 500000);
  if (status != NB_OK) {
    Serial.println(toString(status));
    while (true) {}
  }
}

void loop() {
  uint8_t payload[3] = {0x11, 0x22, 0x33};
  can.sendAndWait(canFrame(/*id=*/0x123, payload, 3));

  while (can.available()) {
    CanFrame frame;
    if (can.receive(&frame) != NB_OK) break;
    Serial.println(frame.id, HEX);
  }
  delay(1000);
}
```

`canFrame(id, payload, size)` builds an 11-bit frame; `canFrameExt` builds a
29-bit one.

### Nothing works?

Start with `examples/03_CanDiagnostics`. It puts the controller in loopback
first, which proves the chip and the SPI link without any bus at all. If
loopback works and the real bus does not, the problem is outside the module.

`sendAndWait()` returning `NB_TIMEOUT` on a bus with only one node is correct
behaviour, not a bug: CAN requires another node to acknowledge every frame.

More in [troubleshooting](troubleshooting.md#can).

---

## CAN FD with an MCP2518FD

### Wiring

| Module | Arduino |
| --- | --- |
| `VCC` | 3.3 V or 5 V (check the board) |
| `GND` | GND |
| `CS` | D9 |
| `SO` / `SI` / `SCK` | MISO / MOSI / SCK |
| `INT` | D3 (optional) |
| `STBY` | D4 — **must be LOW to transmit** |
| `H` / `L` | the bus |

### Sketch

```cpp
#include <NiusBus.h>
using namespace niusbus;

Mcp2518fd can(/*cs_pin=*/9, /*int_pin=*/3, /*stby_pin=*/4);

void setup() {
  Serial.begin(115200);

  // beginCanFd(crystal_hz, nominal_bps, data_bps)
  //   nominal = the rate every node arbitrates at
  //   data    = the faster rate for the payload
  Status status = can.beginCanFd(40000000, 500000, 2000000);
  if (status != NB_OK) Serial.println(toString(status));
}

void loop() {
  uint8_t payload[32];
  memset(payload, 0xA5, sizeof(payload));
  can.send(canFdFrame(/*id=*/0x321, payload, 32));

  CanFdFrame frame;
  if (can.receive(&frame) == NB_OK) {
    Serial.print(frame.length);
    Serial.println(F(" bytes"));
  }
  delay(1000);
}
```

Pass `stby_pin` to the constructor and the library holds the transceiver awake.
Leave it out and, unless the board ties it low itself, everything appears to
succeed while nothing reaches the wire.

To use the board as a straight MCP2515 replacement, call
`begin(40000000, 500000)` instead — classic CAN 2.0, no FD frames either way.

---

## RS-485 and Modbus RTU

### Wiring

| Module (`RO RE DE DI`) | Arduino Mega / Leonardo |
| --- | --- |
| `VCC` | 5V (MAX485) or 3.3V (MAX3485, SP3485) |
| `GND` | GND |
| `RO` | RX1 |
| `DI` | TX1 |
| `DE` | D3 |
| `RE` | D2 |
| `A` / `B` | the bus |

120 Ω across `A` and `B` at each end of the run, and nowhere in between.

Short of pins? Solder `RE` to `DE` and drive both from one:

```cpp
Rs485 bus(Serial1, 9600, /*de_re_pin=*/3);
```

An XY-017 or other automatic board has no pin at all:

```cpp
Rs485 bus(Serial1, 9600);
```

### Sketch

```cpp
#include <NiusBus.h>
using namespace niusbus;

Rs485 bus(Serial1, 9600, /*de_pin=*/3, /*re_pin=*/2);
ModbusRtuMaster modbus(bus.driver());

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);      // you open the port; NiusBus does not
  bus.begin();
}

void loop() {
  uint16_t values[4];
  ModbusError error = modbus.readHoldingRegisters(/*unit=*/1, /*address=*/0x0000,
                                                  /*quantity=*/4, values);
  if (error.ok()) {
    for (uint8_t i = 0; i < 4; ++i) Serial.println(values[i]);
  } else {
    Serial.println(error.describe());
  }
  delay(1000);
}
```

**Pass the same baud rate twice** — once to `Serial1.begin()` and once to the
`Rs485` constructor. NiusBus does not open the port (you might be using
`SoftwareSerial`), but it needs the number to work out the line turnaround and
the end-of-frame gap.

### `ModbusError`, not `Status`

Modbus has two quite different kinds of failure and the API keeps them apart:

```cpp
if (error.ok()) {
  // the data is in your buffer
} else if (error.refused()) {
  // the slave answered, and said no
  Serial.println(toString(error.exception));   // "illegal data address"
} else {
  // nothing usable came back
  Serial.println(toString(error.status));      // "timeout", "CRC mismatch"
}
```

`error.describe()` prints whichever applies.

**A refusal is good news.** It means the wiring, the address and the baud rate
are all right and only the register number is wrong — a much smaller problem
than a timeout.

### Finding an undocumented device

`examples/08_ModbusRtuAdvanced` scans addresses 1 to 247 and lists everything
that answers. A slave that replies with an exception still counts as found,
because only the device that owns an address replies at all.

### Watching for lost packets

```cpp
Serial.println(modbus.statistics().lossPermille());
```

A few per thousand means the line is marginal and will fail properly later. See
[error handling](error-handling.md#counting-what-gets-lost).

---

## Ethernet with a W5500

### Wiring

| Module | Arduino Uno |
| --- | --- |
| `3.3V` | External regulated 3.3 V with sufficient current — **never 5 V** |
| `GND` | GND |
| `SCS` | D10 |
| `SCLK` | D13 |
| `MOSI` | D11 |
| `MISO` | D12 |
| `RST` | D9 (optional, but worth it) |
| `INT` | D2 (optional) |

Share ground with the external supply. The [UNO R3 3.3 V pin is rated for 50 mA](https://docs.arduino.cc/resources/pinouts/A000066-full-pinout.pdf),
while [WIZ850io draws 141 mA typical in normal operation](https://docs.wiznet.io/Product/ioModule/WIZ850io#electrical-characteristics).
Use the module's documented supply input; do not assume generic breakout boards
share WIZ850io's signal pinout, logic levels, or power requirements.

### DHCP

```cpp
#include <NiusBus.h>
using namespace niusbus;

W5500 eth(/*cs_pin=*/10, /*reset_pin=*/9);

void setup() {
  Serial.begin(115200);

  DhcpLease lease;
  Status status = eth.beginDhcp(localMac(0xA1, 0xB2, 0xC3, 0x01), &lease);
  if (status != NB_OK) {
    Serial.println(toString(status));
    return;
  }

  Serial.print(F("address "));
  for (uint8_t i = 0; i < 4; ++i) {
    Serial.print(lease.ip.octets[i]);
    if (i < 3) Serial.print('.');
  }
  Serial.println();
}
```

### Static

```cpp
// begin(mac, ip, gateway, subnet)
eth.begin(localMac(0xA1, 0xB2, 0xC3, 0x01),
          Ipv4(192, 168, 1, 50),
          Ipv4(192, 168, 1, 1),
          Ipv4(255, 255, 255, 0));
```

**Every board on the segment needs a different MAC.** `localMac()` sets the
locally-administered bit, which makes the address yours to invent — but change
the digits on each unit you build.

### Talking to something

```cpp
W5500Socket socket;
socket.attach(eth.driver(), /*index=*/0);      // one of the chip's eight

socket.connect(Ipv4(192, 168, 1, 100), 502);
socket.write(ConstBuffer(payload, length));
```

A `W5500Socket` is a `FullDuplexTransport`, so `ModbusTcpClient` takes one
directly — see `examples/10_ModbusTcpClient`. For a listening socket, see
`examples/11_EthernetTcpServer`.

---

## Raw Ethernet with an ENC28J60

The ENC28J60 has no TCP/IP inside it. NiusBus gives you frames:

```cpp
Enc28j60 enc(/*cs_pin=*/10, /*reset_pin=*/9);
MacAddress our_mac(0x02, 0x4E, 0x42, 0x00, 0x00, 0x01);

enc.begin(our_mac);

// sendFrame(destination, source, ether_type, payload)
enc.driver().sendFrame(broadcastMac(), our_mac, /*ether_type=*/0x88B5,
                       ConstBuffer(payload, length));

uint8_t frame[128];
size_t length = 0;
if (enc.receiveFrame(frame, sizeof(frame), &length) == NB_OK) {
  // frame[0..5]   destination MAC
  // frame[6..11]  source MAC
  // frame[12..13] EtherType
  // frame[14..]   payload
}
```

Two boards running `examples/12_Enc28j60RawFrames` will find each other over an
ordinary Ethernet cable — a complete private link between two MCUs with no
addressing to configure.

EtherTypes 0x88B5 and 0x88B6 are reserved by the IEEE for private experimental
use, which is exactly this.

The chip is 3.3 V and draws around 180 mA. An Uno's on-board regulator cannot
feed it; give it its own supply.

---

## Which serial port?

RS-485 and the serial bridges need a UART that is not the one carrying your
debug output.

| Board | Use |
| --- | --- |
| Mega, Leonardo, Micro, Zero, MKR, ESP32, Pico, Teensy | `Serial1` |
| Uno R4 | `Serial1` on D0/D1 |
| Uno, Nano (classic) | `SoftwareSerial` — reliable to about 38400 baud |

The examples pick automatically:

```cpp
#if defined(ARDUINO_ARCH_AVR) && !defined(HAVE_HWSERIAL1)
#include <SoftwareSerial.h>
SoftwareSerial rs485Serial(8, 9);
#define RS485_STREAM rs485Serial
#else
#define RS485_STREAM Serial1
#endif
```

`SoftwareSerial` cannot send and receive at once and blocks interrupts while it
works. It is fine for a 9600-baud Modbus sensor and a poor idea above 38400. If
you are fighting it, an XY-017 automatic board removes the direction-timing
problem entirely.

---

## Fitting in less RAM

Three knobs, all `#define`d before the include:

```cpp
#define NIUSBUS_MODBUS_BUFFER      64    // default 64; 260 allows 125 registers
#define NIUSBUS_CANFD_MAX_PAYLOAD  64    // default 64; 16 if frames are short
#define NIUSBUS_ENC28J60_MAX_FRAME 1518  // default 1518
#include <NiusBus.h>
```

`NIUSBUS_MODBUS_BUFFER` sets the largest message a Modbus master can build or
receive, and costs that many bytes per master object. At the default 64 you can
read 29 registers in one transaction — `MODBUS_MAX_REGISTERS_PER_CALL` has the
exact figure. Ask for more and you get `NB_BUFFER_TOO_SMALL` up front, never a
truncated read.

`NIUSBUS_CANFD_MAX_PAYLOAD` sets the size of `CanFdFrame::data`. Drop it to 16
or 8 if you only carry short frames; it must be at least as large as the
`payload_bytes` you configure the controller with.

For reference, on an Uno: `07_ModbusRtuSensor` uses 44 % of RAM including
`SoftwareSerial`, and `01_ModuleCatalog` — the whole 48-module table — uses
21 %, because the catalog lives in flash.
