# Adapters

[← API index](README.md) · [← the book](../README.md)

`niusbus/Adapters.h`, `niusbus/Platform.h`

The hardware seam. Every driver talks to the world through the four small
function-pointer structs on this page, which is what lets the same driver code
run on an Uno, in an ESP-IDF project, or in a host-side test with no hardware at
all.

**You do not need this page to use the library.** The classes in
[`Boards.h`](README.md) build all of it for you. Read it if you are porting
NiusBus, testing without hardware, or driving two modules off one SPI bus with
unusual settings.

- [Clock](#clock) · [Deadline](#deadline)
- [Digital pins](#digital-pins)
- [SpiBus](#spibus) · [SpiSelection](#spiselection)
- [ByteStream](#bytestream) · [SerialPort](#serialport)
- [Transports](#transports)
- [The Arduino implementations](#the-arduino-implementations)

---

## Clock

```cpp
struct Clock {
  uint32_t (*millis)(void* ctx);
  uint32_t (*micros)(void* ctx);
  void     (*delayMicros)(uint32_t us, void* ctx);
  void*    context;

  uint32_t nowMs() const;
  uint32_t nowUs() const;
  void     waitUs(uint32_t us) const;
  void     waitMs(uint32_t ms) const;
  bool     valid() const;
};
```

Every timeout in the library is measured against this, never by counting
`delay()` calls — so a timeout stays correct whatever else the sketch is doing,
and a test can drive time forward instantly instead of waiting.

`waitMs` splits long waits so a 32-bit microsecond counter cannot overflow
mid-wait.

---

## Deadline

```cpp
Deadline(const Clock& clock, uint32_t timeout_ms);

bool     expired() const;
uint32_t remainingMs() const;
void     restart();
```

A timeout you can carry into a helper without recomputing the base time. Wrap-
safe.

```cpp
Deadline deadline(clock, 500);
while (!deadline.expired()) {
  if (somethingHappened()) return NB_OK;
  clock.waitUs(200);
}
return NB_TIMEOUT;
```

---

## Digital pins

```cpp
struct DigitalOut {
  void (*write)(bool level, void* ctx);
  void* context;

  void set(bool level) const;
  void high() const;
  void low() const;
  bool valid() const;      // false when the pin is not wired
};

struct DigitalIn {
  bool (*read)(void* ctx);
  void* context;

  bool get() const;
  bool valid() const;
};
```

A default-constructed `DigitalOut` is the "not wired" case: `valid()` is false
and `set()` does nothing. That is how optional pins — `RST`, `INT`, `STBY` —
are handled without a separate flag.

---

## SpiBus

```cpp
struct SpiBus {
  void (*beginTransaction)(void* ctx);
  void (*endTransaction)(void* ctx);
  bool (*transfer)(const uint8_t* tx, uint8_t* rx, size_t length, void* ctx);
  void* context;

  bool valid() const;
};
```

| Member | Meaning |
| --- | --- |
| `beginTransaction` / `endTransaction` | Bracket a whole chip conversation, so a multi-part transfer stays atomic against other users of the bus. May be null. |
| `transfer` | A null `tx` clocks out `0x00`; a null `rx` discards the reply. Returns `false` on failure, which becomes `NB_IO_ERROR`. |

---

## SpiSelection

```cpp
SpiSelection selection(const SpiBus& bus, const DigitalOut& chip_select);
Status transfer(const uint8_t* tx, uint8_t* rx, size_t length) const;
```

Asserts CS on construction and releases it on destruction, so **no early return
can leave the bus held**. Every SPI driver in the library uses it.

```cpp
Status readRegister(uint8_t address, uint8_t* value) const {
  const uint8_t tx[3] = {kCmdRead, address, 0x00};
  uint8_t rx[3] = {0, 0, 0};
  SpiSelection selection(bus_.spi, bus_.chip_select);
  const Status status = selection.transfer(tx, rx, 3);
  if (status == NB_OK) *value = rx[2];
  return status;            // CS released here, whichever path we took
}
```

Non-copyable, deliberately.

---

## ByteStream

```cpp
struct ByteStream {
  size_t (*write)(const uint8_t* data, size_t length, void* ctx);
  size_t (*read)(uint8_t* data, size_t capacity, void* ctx);
  size_t (*available)(void* ctx);
  void   (*flush)(void* ctx);
  void*  context;

  bool valid() const;
};
```

**Block oriented on purpose.** Reading one byte at a time through a function
pointer is what makes naive RS-485 code drop characters above 19200 baud.
`read` is non-blocking and returns however many bytes were already buffered;
`flush` blocks until the last bit has left the shift register.

---

## SerialPort

```cpp
struct SerialPort {
  ByteStream stream;
  Clock      clock;
  uint32_t   baud_rate;    // 0 = unknown

  bool     valid() const;
  uint32_t charTimeUs() const;
  uint32_t frameGapUs() const;
};
```

Bundles a stream with a clock and the baud rate. The rate is not used to open
the port — you do that — but to derive the RS-485 turnaround and the Modbus
end-of-frame gap. See [RS-485 timing](rs485.md#timing).

---

## Transports

Protocol code is written against these two interfaces, so the same Modbus master
drives real RS-485 hardware, a TCP socket, or a scripted test double.

### HalfDuplexTransport

```cpp
class HalfDuplexTransport {
  virtual Status transmit(ConstBuffer payload) = 0;
  virtual Status receive(MutableBuffer payload, size_t* bytes_read,
                         uint32_t timeout_ms) = 0;
  virtual void   drain() = 0;
};
```

Implemented by [`Rs485Driver`](rs485.md#rs485driver). Taken by
[`ModbusRtuMaster`](modbus.md#modbusrtumaster).

### FullDuplexTransport

```cpp
class FullDuplexTransport {
  virtual Status write(ConstBuffer payload) = 0;
  virtual Status readExactly(MutableBuffer payload, uint32_t timeout_ms) = 0;
  virtual Status readSome(MutableBuffer payload, size_t* bytes_read) = 0;
  virtual bool   connected() const = 0;
};
```

Implemented by [`W5500Socket`](ethernet.md#w5500socket). Taken by
[`ModbusTcpClient`](modbus.md#modbustcpclient).

---

## The Arduino implementations

`niusbus/Platform.h`, in `namespace niusbus::platform`. **The only file in the
library that includes `<Arduino.h>`.** Porting NiusBus means writing a
replacement for this one file — see [porting](../porting.md).

| Function | Returns | Description |
| --- | --- | --- |
| `arduinoClock()` | `Clock` | Backed by `millis()`, `micros()` and a `delay` that stays accurate for long waits. |
| `outputPin(uint8_t pin, bool initial_level = true)` | `DigitalOut` | Sets the pin to output **and drives it to `initial_level`** before returning. Doing both here is what stops the classic "CS floated low during boot and the chip missed its reset". |
| `inputPin(uint8_t pin, bool pullup = true)` | `DigitalIn` | |
| `unusedPin()` | `DigitalOut` | The do-nothing pin, for lines a board leaves unwired. |
| `spiBus(SpiPort& port)` | `SpiBus` | |
| `byteStream(Stream& stream)` | `ByteStream` | |
| `serialPort(Stream& stream, uint32_t baud)` | `SerialPort` | Stream plus clock plus rate. |

```cpp
struct SpiPort {
  SPIClass*   spi;
  SPISettings settings;

  SpiPort();                              // &SPI at 4 MHz, MSB first, mode 0
  SpiPort(SPIClass* bus, uint32_t hz);
};
```

Putting it together by hand, which is what the board wrappers do internally:

```cpp
using namespace niusbus;

platform::SpiPort spi_port(&SPI, 8000000);

Mcp2515Bus bus;
bus.spi           = platform::spiBus(spi_port);
bus.chip_select   = platform::outputPin(10, /*initial_level=*/true);
bus.interrupt_pin = platform::inputPin(2);
bus.clock         = platform::arduinoClock();

Mcp2515Driver can(bus);

void setup() {
  SPI.begin();                        // yours to call at this layer
  can.begin(8000000, 500000);
}
```

The only reasons to do this rather than use `Mcp2515` are a non-standard SPI
configuration, a pin that is not a plain GPIO, or running the driver somewhere
that is not Arduino at all.
