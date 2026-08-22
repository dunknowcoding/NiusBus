/*
  07 - Reading a Modbus RTU sensor over RS-485

  Polls a slave once a second and prints its registers. Written against the
  cheap soil and air sensors that ship with a Modbus interface, but the shape is
  the same for any device.

  Hardware: an RS-485 board wired exactly as in example 06, with the sensor's A
  and B wires on the same pair.

  Getting a new device to answer
    1. Baud rate. 9600 8N1 is the usual default; some devices ship at 4800.
    2. Slave address. The default is nearly always 1. If you do not know it,
       run example 08 and let it scan.
    3. Register addresses. Vendors publish these as either 0-based "protocol"
       addresses or 1-based "PLC" addresses (40001 means holding register 0).
       If everything reads as an illegal-data-address exception, try
       subtracting one.
    4. A and B may be labelled D+ and D-, or be swapped outright. Swapping them
       costs nothing to try.

  What the return value tells you
    ( == NB_OK)            the slave answered and the data is in your buffer
    refused()       the slave answered but said no - the exception says why
    kTimeout        nothing came back: address, baud rate or wiring
    kCrcMismatch    something came back but was corrupted: noise, no
                    terminators, or the baud rate is slightly off
*/

#include <NiusBus.h>

using namespace niusbus;

static const uint32_t kBaud = 9600;
static const uint8_t kSlaveAddress = 1;

#if defined(ARDUINO_ARCH_AVR) && !defined(HAVE_HWSERIAL1)
#include <SoftwareSerial.h>
SoftwareSerial rs485Serial(8, 9);
#define RS485_STREAM rs485Serial
#define RS485_BEGIN() rs485Serial.begin(kBaud)
#else
#define RS485_STREAM Serial1
#define RS485_BEGIN() Serial1.begin(kBaud)
#endif

// Rs485(stream, baud, de_pin, re_pin)
//   stream   the UART, which you open yourself
//   baud     the same rate again, for the turnaround and end-of-frame timings
//   de_pin   the pin wired to DE, driver enable, active HIGH
//   re_pin   the pin wired to RE, receiver enable, active LOW
Rs485 bus(RS485_STREAM, kBaud, /*de_pin=*/3, /*re_pin=*/2);

// The master drives any half-duplex transport; here it is the RS-485 line.
ModbusRtuMaster modbus(bus.driver());

static uint32_t last_poll_ms = 0;

static void describe(const __FlashStringHelper* what, const ModbusError& error) {
  Serial.print(what);
  Serial.print(F(": "));
  Serial.println(error.describe());
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  RS485_BEGIN();
  bus.begin();

  // Give a slow device more time, and one retry to ride out a noisy line.
  modbus.options().response_timeout_ms = 500;
  modbus.options().retries = 1;

  Serial.println(F("Modbus RTU sensor poll"));
  Serial.print(F("At most "));
  Serial.print(MODBUS_MAX_REGISTERS_PER_CALL);
  Serial.println(F(" registers per call with the default buffer."));

  Serial.println(F("Watch statistics().lossPermille() over time - a few per "
                   "thousand means the line is marginal."));
}

// Every few polls, report how the line is holding up. A single timeout means
// nothing; a steady loss rate means the installation will fail properly later.
static void reportLineHealth() {
  const ModbusStatistics& stats = modbus.statistics();
  if (stats.requests < 10) return;          // too early to judge

  Serial.print(F("  line: "));
  Serial.print(stats.responses);
  Serial.print('/');
  Serial.print(stats.requests);
  Serial.print(F(" answered, loss "));
  Serial.print(stats.lossPermille());
  Serial.println(F("/1000"));

  if (stats.crc_errors > stats.timeouts) {
    Serial.println(F("  mostly corruption - check terminators and the exact "
                     "baud rate"));
  } else if (stats.timeouts > 0) {
    Serial.println(F("  mostly silence - the slave drops off, or is being "
                     "polled faster than it can answer"));
  }
}

void loop() {
  if (millis() - last_poll_ms < 1000) return;
  last_poll_ms = millis();

  Serial.println();

  // --- four holding registers in one transaction ---
  uint16_t registers[4] = {0, 0, 0, 0};
  // readHoldingRegisters(unit, address, quantity, values)
  ModbusError error = modbus.readHoldingRegisters(
      /*unit=*/kSlaveAddress, /*address=*/0x0000, /*quantity=*/4, registers);
  if (error.ok()) {
    Serial.print(F("holding 0..3 :"));
    for (uint8_t i = 0; i < 4; ++i) {
      Serial.print(F("  "));
      Serial.print(registers[i]);
    }
    Serial.println();

    // Most of these sensors report in tenths, so 235 means 23.5.
    Serial.print(F("  as tenths  : "));
    Serial.println(registers[0] / 10.0f, 1);
  } else {
    describe(F("read holding registers"), error);
  }

  // --- an input register, which many sensors use for live measurements ---
  uint16_t input = 0;
  error = modbus.readInputRegisters(/*unit=*/kSlaveAddress, /*address=*/0x0000,
                                    /*quantity=*/1, &input);
  if (error.ok()) {
    Serial.print(F("input 0      : "));
    Serial.println(input);
  } else {
    describe(F("read input register"), error);
  }

  // --- a 32-bit float spread over two registers ---
  //
  // Energy meters and flow meters do this constantly. If the number comes back
  // as nonsense but its two halves look plausible on their own, the vendor put
  // the low word first - pass MODBUS_LOW_WORD_FIRST.
  float measurement = 0.0f;
  // readFloat32(unit, address, value, word_order)
  error = modbus.readFloat32(/*unit=*/kSlaveAddress, /*address=*/0x0010,
                             &measurement, MODBUS_HIGH_WORD_FIRST);
  if (error.ok()) {
    Serial.print(F("float at 16  : "));
    Serial.println(measurement, 3);
  } else {
    describe(F("read float"), error);
  }

  reportLineHealth();
}
