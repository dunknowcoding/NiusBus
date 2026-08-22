// niusbus/Platform.h — Arduino implementations of the adapters in Adapters.h.
//
// This is the only file in the library that includes <Arduino.h>. Porting
// NiusBus to another environment means writing a replacement for this file and
// nothing else.

#ifndef NIUSBUS_PLATFORM_H
#define NIUSBUS_PLATFORM_H

#if defined(ARDUINO)

#include <Arduino.h>
#include <SPI.h>

#include "Adapters.h"

namespace niusbus {
namespace platform {

// ─── Clock ───────────────────────────────────────────────────────────────────

inline uint32_t clockMillis(void*) { return ::millis(); }
inline uint32_t clockMicros(void*) { return ::micros(); }

inline void clockDelayMicros(uint32_t us, void*) {
  // delayMicroseconds() is only accurate for small values on most cores.
  while (us >= 16000u) { ::delay(16); us -= 16000u; }
  if (us >= 1000u) { ::delay(static_cast<unsigned long>(us / 1000u)); us %= 1000u; }
  if (us != 0u) ::delayMicroseconds(static_cast<unsigned int>(us));
}

inline Clock arduinoClock() {
  Clock clock;
  clock.millis = clockMillis;
  clock.micros = clockMicros;
  clock.delayMicros = clockDelayMicros;
  clock.context = 0;
  return clock;
}

// ─── Digital pins ────────────────────────────────────────────────────────────
// The pin number travels inside the void* context, so no extra storage and no
// template instantiation per pin.

inline void* pinAsContext(uint8_t pin) {
  return reinterpret_cast<void*>(static_cast<uintptr_t>(pin));
}

inline uint8_t contextAsPin(void* ctx) {
  return static_cast<uint8_t>(reinterpret_cast<uintptr_t>(ctx));
}

inline void pinWrite(bool level, void* ctx) {
  ::digitalWrite(contextAsPin(ctx), level ? HIGH : LOW);
}

inline bool pinRead(void* ctx) {
  return ::digitalRead(contextAsPin(ctx)) == HIGH;
}

// Configures the pin as an output and drives it to `initial_level`, then hands
// back the adapter. Doing both here is what stops the classic "CS floated low
// during boot and the chip missed its reset" bug.
inline DigitalOut outputPin(uint8_t pin, bool initial_level = true) {
  ::pinMode(pin, OUTPUT);
  ::digitalWrite(pin, initial_level ? HIGH : LOW);
  DigitalOut out;
  out.write = pinWrite;
  out.context = pinAsContext(pin);
  return out;
}

inline DigitalIn inputPin(uint8_t pin, bool pullup = true) {
  ::pinMode(pin, pullup ? INPUT_PULLUP : INPUT);
  DigitalIn in;
  in.read = pinRead;
  in.context = pinAsContext(pin);
  return in;
}

// A DigitalOut that does nothing — for optional lines (RST, INT, STBY) that a
// particular board leaves unwired.
inline DigitalOut unusedPin() { return DigitalOut(); }

// ─── SPI ─────────────────────────────────────────────────────────────────────

struct SpiPort {
  SPIClass* spi;
  SPISettings settings;

  SpiPort() : spi(&SPI), settings(4000000, MSBFIRST, SPI_MODE0) {}
  SpiPort(SPIClass* bus, uint32_t hz)
      : spi(bus), settings(hz, MSBFIRST, SPI_MODE0) {}
};

inline void spiBegin(void* ctx) {
  SpiPort* port = static_cast<SpiPort*>(ctx);
  if (port && port->spi) port->spi->beginTransaction(port->settings);
}

inline void spiEnd(void* ctx) {
  SpiPort* port = static_cast<SpiPort*>(ctx);
  if (port && port->spi) port->spi->endTransaction();
}

inline bool spiTransfer(const uint8_t* tx, uint8_t* rx, size_t length, void* ctx) {
  SpiPort* port = static_cast<SpiPort*>(ctx);
  if (port == 0 || port->spi == 0) return false;
  for (size_t i = 0; i < length; ++i) {
    const uint8_t out = (tx != 0) ? tx[i] : 0x00;
    const uint8_t in = port->spi->transfer(out);
    if (rx != 0) rx[i] = in;
  }
  return true;
}

inline SpiBus spiBus(SpiPort& port) {
  SpiBus bus;
  bus.beginTransaction = spiBegin;
  bus.endTransaction = spiEnd;
  bus.transfer = spiTransfer;
  bus.context = &port;
  return bus;
}

// ─── Stream / UART ───────────────────────────────────────────────────────────

inline size_t streamWrite(const uint8_t* data, size_t length, void* ctx) {
  Stream* stream = static_cast<Stream*>(ctx);
  return stream ? stream->write(data, length) : 0u;
}

inline size_t streamRead(uint8_t* data, size_t capacity, void* ctx) {
  Stream* stream = static_cast<Stream*>(ctx);
  if (stream == 0) return 0u;
  size_t count = 0;
  while (count < capacity && stream->available() > 0) {
    const int value = stream->read();
    if (value < 0) break;
    data[count++] = static_cast<uint8_t>(value);
  }
  return count;
}

inline size_t streamAvailable(void* ctx) {
  Stream* stream = static_cast<Stream*>(ctx);
  const int count = stream ? stream->available() : 0;
  return (count > 0) ? static_cast<size_t>(count) : 0u;
}

inline void streamFlush(void* ctx) {
  Stream* stream = static_cast<Stream*>(ctx);
  if (stream) stream->flush();
}

inline ByteStream byteStream(Stream& stream) {
  ByteStream bs;
  bs.write = streamWrite;
  bs.read = streamRead;
  bs.available = streamAvailable;
  bs.flush = streamFlush;
  bs.context = &stream;
  return bs;
}

// Bundles a Stream with the Arduino clock. `baud` is not used to configure the
// port (you still call Serial.begin yourself) — it lets the RS-485 and Modbus
// layers compute correct character and turnaround times.
inline SerialPort serialPort(Stream& stream, uint32_t baud) {
  SerialPort port;
  port.stream = byteStream(stream);
  port.clock = arduinoClock();
  port.baud_rate = baud;
  return port;
}

}  // namespace platform
}  // namespace niusbus

#endif  // ARDUINO
#endif  // NIUSBUS_PLATFORM_H
