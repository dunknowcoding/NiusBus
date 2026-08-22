/*
  08 - Modbus RTU: writes, coils, address scanning and lost-packet detection

  The other half of Modbus, and the sketch to reach for when you have an
  unknown device, no documentation, or a link that works most of the time.

  Three kinds of failure, and how to tell them apart
    Modbus has no sequence numbers and no acknowledgements, so a lost request
    and a lost response look identical from the master's side - both are a
    timeout. What you can separate is the category, and each points somewhere
    different:

      error.refused()              the slave answered and said no.
                                   Wiring, address and baud rate are all fine;
                                   only the register number is wrong.
      NB_TIMEOUT                   nothing came back. Wrong address, wrong
                                   baud rate, or the line is broken.
      NB_CRC_MISMATCH              something came back, corrupted. Noise, a
                                   missing terminator, or a baud rate that is
                                   close but not exact.
      NB_PROTOCOL_ERROR            a reply arrived from the wrong slave, or
                                   with the wrong function code, or the echo of
                                   a write did not match what was asked.

    A single timeout means nothing. A steady few per thousand means the line is
    marginal and will fail properly later. statistics() is how you see that
    before it happens.

  Hardware: an RS-485 board wired as in example 06.

  Serial commands
    ?   scan addresses 1..247 and list every slave that answers
    r   read holding registers 0..3
    w   write 1234 to holding register 0
    m   write three registers at once
    c   read coils 0..15
    t   toggle coil 0
    f   write 3.14 as a float into registers 16 and 17
    x   send a raw PDU (device identification, function 0x2B)
    e   print the error statistics
    z   reset the statistics
*/

#include <NiusBus.h>

using namespace niusbus;

static const uint32_t kBaud = 9600;

#if defined(ARDUINO_ARCH_AVR) && !defined(HAVE_HWSERIAL1)
#include <SoftwareSerial.h>
SoftwareSerial rs485Serial(/*rx=*/8, /*tx=*/9);
#define RS485_STREAM rs485Serial
#define RS485_BEGIN() rs485Serial.begin(kBaud)
#else
#define RS485_STREAM Serial1
#define RS485_BEGIN() Serial1.begin(kBaud)
#endif

// Rs485(stream, baud, de_pin, re_pin)
//   stream   the UART, which you open yourself
//   baud     the same rate again, so the driver can compute the turnaround
//   de_pin   the pin wired to DE, driver enable, active HIGH
//   re_pin   the pin wired to RE, receiver enable, active LOW
Rs485 bus(RS485_STREAM, kBaud, /*de_pin=*/3, /*re_pin=*/2);

ModbusRtuMaster modbus(bus.driver());

static uint8_t slave = 1;

static void say(const __FlashStringHelper* what, const ModbusError& error) {
  Serial.print(what);
  Serial.print(F(": "));
  Serial.println(error.describe());
}

// Turns a failure into advice. This is the pattern worth copying into your own
// sketches: branch on refused() first, then on the transport status.
static void explain(const ModbusError& error) {
  if (error.ok()) return;

  if (error.refused()) {
    Serial.print(F("  the slave refused: "));
    Serial.println(toString(error.exception));
    if (error.exception == MODBUS_ILLEGAL_DATA_ADDRESS) {
      Serial.println(F("  That register does not exist on this device. Many "
                       "vendors document 1-based addresses, so try one lower."));
    } else if (error.exception == MODBUS_DEVICE_BUSY) {
      Serial.println(F("  The device is busy. Slow the polling down."));
    }
    return;
  }

  switch (error.status) {
    case NB_TIMEOUT:
      Serial.println(F("  Nothing came back. Check the slave address first, "
                       "then the baud rate, then A and B - they are often "
                       "labelled the other way round."));
      break;
    case NB_CRC_MISMATCH:
      Serial.println(F("  A reply arrived corrupted. Check the terminators "
                       "and that both ends really agree on the baud rate."));
      break;
    case NB_PROTOCOL_ERROR:
      Serial.println(F("  A reply arrived, but not the one we asked for. Two "
                       "devices may share an address, or a late reply from an "
                       "earlier timeout is still on the line."));
      break;
    case NB_BUFFER_TOO_SMALL:
      Serial.println(F("  More registers than the buffer holds. Raise "
                       "NIUSBUS_MODBUS_BUFFER, or read fewer at a time."));
      break;
    default:
      break;
  }
}

static void scanBus() {
  Serial.println(F("Scanning 1..247, this takes a moment..."));

  // A scan wants a short timeout and no retries, or 247 silent addresses take
  // several minutes instead of a few seconds.
  const uint32_t saved_timeout = modbus.options().response_timeout_ms;
  const uint8_t saved_retries = modbus.options().retries;
  modbus.options().response_timeout_ms = 60;
  modbus.options().retries = 0;

  uint8_t found = 0;
  for (uint8_t address = 1; address <= 247; ++address) {
    uint16_t value = 0;
    const ModbusError error = modbus.readHoldingRegisters(address, 0, 1, &value);

    // Any answer at all means something owns that address - a refusal counts,
    // because only the device that owns an address replies to it.
    if (error.ok() || error.refused()) {
      Serial.print(F("  found slave "));
      Serial.print(address);
      if (error.refused()) {
        Serial.print(F(" (answered with: "));
        Serial.print(error.describe());
        Serial.print(')');
      }
      Serial.println();
      ++found;
      slave = address;
    }
  }

  modbus.options().response_timeout_ms = saved_timeout;
  modbus.options().retries = saved_retries;

  Serial.print(F("Scan done, "));
  Serial.print(found);
  Serial.println(F(" slave(s). Later commands use the last one found."));
}

static void readRegisters() {
  uint16_t values[4] = {0, 0, 0, 0};
  // readHoldingRegisters(unit, address, quantity, values)
  const ModbusError error = modbus.readHoldingRegisters(
      /*unit=*/slave, /*address=*/0, /*quantity=*/4, values);
  if (!error.ok()) { say(F("read"), error); explain(error); return; }
  for (uint8_t i = 0; i < 4; ++i) {
    Serial.print(F("  reg "));
    Serial.print(i);
    Serial.print(F(" = "));
    Serial.println(values[i]);
  }
}

static void writeOne() {
  // writeRegister(unit, address, value)
  const ModbusError error = modbus.writeRegister(slave, /*address=*/0,
                                                 /*value=*/1234);
  say(F("write register 0 = 1234"), error);
  explain(error);
}

static void writeMany() {
  const uint16_t values[3] = {11, 22, 33};
  // writeRegisters(unit, address, values, count)
  const ModbusError error = modbus.writeRegisters(slave, /*address=*/0, values,
                                                  /*count=*/3);
  say(F("write registers 0..2"), error);
  explain(error);
}

static void readCoils() {
  uint8_t packed[2] = {0, 0};   // 16 coils, eight to a byte
  const ModbusError error = modbus.readCoils(slave, /*address=*/0,
                                             /*quantity=*/16, packed);
  if (!error.ok()) { say(F("read coils"), error); explain(error); return; }
  Serial.print(F("  coils 0..15: "));
  for (uint8_t i = 0; i < 16; ++i) Serial.print(modbusCoilBit(packed, i) ? '1' : '0');
  Serial.println();
}

static void toggleCoil() {
  static bool state = false;
  state = !state;
  const ModbusError error = modbus.writeCoil(slave, /*address=*/0, /*on=*/state);
  say(state ? F("coil 0 on") : F("coil 0 off"), error);
  explain(error);
}

static void writeFloat() {
  // writeFloat32(unit, address, value, word_order)
  // Swap to MODBUS_LOW_WORD_FIRST if the device reads it back as nonsense.
  const ModbusError error = modbus.writeFloat32(slave, /*address=*/16,
                                                /*value=*/3.14f,
                                                MODBUS_HIGH_WORD_FIRST);
  say(F("write 3.14 to registers 16-17"), error);
  explain(error);
}

static void rawPdu() {
  // Function 0x2B / MEI type 0x0E is "read device identification". It is not
  // one of the eight common function codes, so it goes out as a raw PDU. The
  // unit id and the CRC are still handled for you.
  const uint8_t request[] = {0x2B, 0x0E, 0x01, 0x00};
  uint8_t response[32];
  size_t length = 0;

  const ModbusError error = modbus.transactRaw(slave, request, sizeof(request),
                                               response, sizeof(response), &length);
  if (!error.ok()) { say(F("device identification"), error); explain(error); return; }

  Serial.print(F("  raw response ("));
  Serial.print(length);
  Serial.print(F(" bytes):"));
  for (size_t i = 0; i < length; ++i) {
    Serial.print(' ');
    if (response[i] < 0x10) Serial.print('0');
    Serial.print(response[i], HEX);
  }
  Serial.println();
}

// The running totals. On a healthy line every number except requests and
// responses stays at zero.
static void printStatistics() {
  const ModbusStatistics& s = modbus.statistics();

  Serial.println(F("--- statistics ---"));
  Serial.print(F("  requests   : "));
  Serial.println(s.requests);
  Serial.print(F("  responses  : "));
  Serial.println(s.responses);
  Serial.print(F("  retries    : "));
  Serial.println(s.retries);
  Serial.print(F("  timeouts   : "));
  Serial.println(s.timeouts);
  Serial.print(F("  CRC errors : "));
  Serial.println(s.crc_errors);
  Serial.print(F("  frame errs : "));
  Serial.println(s.frame_errors);
  Serial.print(F("  protocol   : "));
  Serial.println(s.protocol_errors);
  Serial.print(F("  exceptions : "));
  Serial.println(s.exceptions);

  Serial.print(F("  lost       : "));
  Serial.print(s.lost());
  Serial.print(F("  ("));
  Serial.print(s.lossPermille());
  Serial.println(F(" per 1000)"));

  if (s.healthy()) {
    Serial.println(F("  The line is clean."));
  } else if (s.crc_errors > s.timeouts) {
    Serial.println(F("  Mostly corruption: terminators, cable, or a baud rate "
                     "that is close but not exact."));
  } else if (s.timeouts > 0) {
    Serial.println(F("  Mostly silence: a slave that drops off, or polling "
                     "faster than it can answer."));
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  RS485_BEGIN();
  bus.begin();

  // One retry rides out the occasional corrupted reply. Each retry is counted
  // separately, so statistics() still shows how bad the line really is.
  modbus.options().retries = 1;
  modbus.options().response_timeout_ms = 500;

  Serial.println(F("Modbus RTU advanced. Commands: ? r w m c t f x e z"));
}

void loop() {
  while (Serial.available() > 0) {
    switch (Serial.read()) {
      case '?': scanBus(); break;
      case 'r': readRegisters(); break;
      case 'w': writeOne(); break;
      case 'm': writeMany(); break;
      case 'c': readCoils(); break;
      case 't': toggleCoil(); break;
      case 'f': writeFloat(); break;
      case 'x': rawPdu(); break;
      case 'e': printStatistics(); break;
      case 'z':
        modbus.resetStatistics();
        Serial.println(F("statistics reset"));
        break;
      default: break;
    }
  }
}
