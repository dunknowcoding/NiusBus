# Porting

[← the book](README.md)

Running NiusBus outside Arduino, and testing it without hardware.

Only one file in the library includes `<Arduino.h>`: `niusbus/Platform.h`.
Porting means writing a replacement for that file and nothing else. The drivers,
the protocols and the codecs need no changes.

- [What you have to provide](#what-you-have-to-provide)
- [A worked example](#a-worked-example-esp-idf)
- [Testing without hardware](#testing-without-hardware)
- [Using the driver layer on Arduino](#using-the-driver-layer-on-arduino)

---

## What you have to provide

Four function-pointer structs, described in full in
[the adapter reference](api/adapters.md).

```cpp
struct Clock      { millis, micros, delayMicros, context };
struct DigitalOut { write, context };
struct DigitalIn  { read, context };
struct SpiBus     { beginTransaction, endTransaction, transfer, context };
struct ByteStream { write, read, available, flush, context };
```

`SpiBus` for the SPI drivers, `ByteStream` for RS-485 and the serial bridges.
You need whichever your hardware uses, plus `Clock`, which everything needs.

The `void* context` on each is yours — a pin number, a peripheral handle, a
pointer to your own struct. The library only passes it back to you.

---

## A worked example: ESP-IDF

### Clock

```cpp
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

using namespace niusbus;

static uint32_t idfMillis(void*) {
  return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}
static uint32_t idfMicros(void*) {
  return static_cast<uint32_t>(esp_timer_get_time());
}
static void idfDelayMicros(uint32_t us, void*) {
  if (us >= 1000) {
    vTaskDelay(pdMS_TO_TICKS(us / 1000));   // yield for long waits
    us %= 1000;
  }
  if (us) esp_rom_delay_us(us);
}

Clock idfClock() {
  Clock clock;
  clock.millis = idfMillis;
  clock.micros = idfMicros;
  clock.delayMicros = idfDelayMicros;
  clock.context = nullptr;
  return clock;
}
```

Yielding on long waits rather than spinning is the one thing worth getting right
here — on an RTOS a busy-wait inside a driver starves everything else.

### Pins

```cpp
#include "driver/gpio.h"

static void idfPinWrite(bool level, void* ctx) {
  gpio_set_level(static_cast<gpio_num_t>(reinterpret_cast<intptr_t>(ctx)), level);
}

DigitalOut idfOutputPin(gpio_num_t pin, bool initial_level) {
  gpio_set_direction(pin, GPIO_MODE_OUTPUT);
  gpio_set_level(pin, initial_level);            // before anything else runs
  DigitalOut out;
  out.write = idfPinWrite;
  out.context = reinterpret_cast<void*>(static_cast<intptr_t>(pin));
  return out;
}
```

Drive the pin to its idle level *inside* the factory, as the Arduino version
does. A chip select that floats low during boot makes the chip miss its reset,
and the symptom is a driver that works after a power cycle but not after a
reflash.

### SPI

```cpp
#include "driver/spi_master.h"

static bool idfSpiTransfer(const uint8_t* tx, uint8_t* rx, size_t length,
                           void* ctx) {
  spi_device_handle_t device = static_cast<spi_device_handle_t>(ctx);
  spi_transaction_t transaction = {};
  transaction.length = length * 8;
  transaction.tx_buffer = tx;
  transaction.rx_buffer = rx;
  return spi_device_polling_transmit(device, &transaction) == ESP_OK;
}

SpiBus idfSpiBus(spi_device_handle_t device) {
  SpiBus bus;
  bus.beginTransaction = nullptr;    // optional; null is fine
  bus.endTransaction = nullptr;
  bus.transfer = idfSpiTransfer;
  bus.context = device;
  return bus;
}
```

A null `tx` must clock out `0x00`, and a null `rx` must discard the reply — the
drivers rely on both. The snippet above gets this free from the IDF's own
handling of null buffers; on other platforms you may need to handle it.

Do **not** let your `transfer` assert chip select. The drivers manage CS
themselves through `SpiSelection`, because a single logical operation is often
several transfers.

### Putting it together

```cpp
Mcp2515Bus bus;
bus.spi         = idfSpiBus(device);
bus.chip_select = idfOutputPin(GPIO_NUM_5, true);
bus.clock       = idfClock();

Mcp2515Driver can(bus);

void app_main() {
  Status status = can.begin(8000000, 500000);
  if (status != NB_OK) ESP_LOGE(TAG, "%s", toString(status));
}
```

From here the API is identical to the Arduino one. Only the convenience classes
in `Boards.h` are unavailable, because they are the Arduino layer.

### A UART

```cpp
static size_t idfWrite(const uint8_t* data, size_t length, void* ctx) {
  return uart_write_bytes(portOf(ctx), reinterpret_cast<const char*>(data),
                          length);
}
static size_t idfRead(uint8_t* data, size_t capacity, void* ctx) {
  const int n = uart_read_bytes(portOf(ctx), data, capacity, 0);   // no wait
  return (n > 0) ? static_cast<size_t>(n) : 0;
}
static size_t idfAvailable(void* ctx) {
  size_t n = 0;
  uart_get_buffered_data_len(portOf(ctx), &n);
  return n;
}
static void idfFlush(void* ctx) {
  uart_wait_tx_done(portOf(ctx), portMAX_DELAY);
}
```

`read` must be **non-blocking** — return what is buffered and no more. The
drivers do their own waiting, against the clock you supplied, and a blocking
read here breaks every timeout in the library.

`flush` must wait for the last bit to leave the shift register, not just for the
FIFO to drain. On RS-485 the difference is a corrupted final byte on every
frame.

---

## Testing without hardware

The same seam makes the drivers testable. A fake clock and a fake UART are
enough to exercise every timeout, retry and framing path in the library without
a single wire.

### A fake clock

Time only moves when the code under test asks for a delay, so a 500 ms timeout
resolves instantly.

```cpp
struct FakeClock {
  uint32_t micros_now = 0;

  static uint32_t millisFn(void* ctx) {
    return static_cast<FakeClock*>(ctx)->micros_now / 1000;
  }
  static uint32_t microsFn(void* ctx) {
    return static_cast<FakeClock*>(ctx)->micros_now;
  }
  static void delayFn(uint32_t us, void* ctx) {
    static_cast<FakeClock*>(ctx)->micros_now += us;
  }

  Clock adapter() {
    Clock clock;
    clock.millis = millisFn;
    clock.micros = microsFn;
    clock.delayMicros = delayFn;
    clock.context = this;
    return clock;
  }
};
```

### A scripted slave

The reply appears only *after* the master transmits, which is what a real slave
does — and what the RS-485 driver's stale-byte drain depends on.

```cpp
struct FakeUart {
  std::vector<uint8_t> tx, rx;
  std::vector<std::vector<uint8_t> > scripted;
  size_t rx_read = 0;

  static size_t writeFn(const uint8_t* data, size_t length, void* ctx) {
    FakeUart* self = static_cast<FakeUart*>(ctx);
    self->tx.insert(self->tx.end(), data, data + length);
    if (!self->scripted.empty()) {
      const std::vector<uint8_t> reply = self->scripted.front();
      self->scripted.erase(self->scripted.begin());
      self->rx.insert(self->rx.end(), reply.begin(), reply.end());
    }
    return length;
  }
  // read / available / flush as you would expect
};
```

With those two, a whole Modbus master can be exercised on a PC:

```cpp
Rs485Driver rs485(rs485AutoDirection(port));
ModbusRtuMaster master(rs485);

uart.reply(withCrc({0x01, 0x03, 0x02, 0x12, 0x34}));

uint16_t value = 0;
ModbusError error = master.readHoldingRegisters(1, 0, 1, &value);
assert(error.ok() && value == 0x1234);
```

Corrupt the CRC, change the unit id, script silence, or script a refusal, and
you have covered the failure paths that are hardest to reproduce on a bench.

### Building the tests

```bash
g++ -std=c++11 -Wall -Wextra -O1 -o test test_niusbus.cpp && ./test
```

No build system and no test framework — the drivers are header-only and have no
dependencies, so the whole suite is one translation unit.

---

## Using the driver layer on Arduino

You do not have to port anything to use the driver layer directly. Reasons to:

- a chip select behind an I²C port expander rather than a GPIO;
- two modules on one SPI bus needing different clock speeds;
- injecting a fake clock to test your own code's timeout handling.

```cpp
using namespace niusbus;

platform::SpiPort fast_port(&SPI, 14000000);
platform::SpiPort slow_port(&SPI, 1000000);

W5500Bus eth_bus;
eth_bus.spi         = platform::spiBus(fast_port);
eth_bus.chip_select = platform::outputPin(10);
eth_bus.reset_pin   = platform::outputPin(9);
eth_bus.clock       = platform::arduinoClock();

Mcp2515Bus can_bus;
can_bus.spi         = platform::spiBus(slow_port);
can_bus.chip_select = platform::outputPin(8);
can_bus.clock       = platform::arduinoClock();

W5500Driver    eth(eth_bus);
Mcp2515Driver  can(can_bus);

void setup() {
  SPI.begin();          // yours to call at this layer
  eth.begin(staticNetwork(localMac(1,2,3,4), Ipv4(192,168,1,50),
                          Ipv4(192,168,1,1)));
  can.begin(8000000, 500000);
}
```

Each driver brackets its own transfers, so they share the bus safely at
different clock speeds.
