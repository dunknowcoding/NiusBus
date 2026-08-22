# Modbus

[← API index](README.md) · [← the book](../README.md)

`niusbus/Modbus.h`, `niusbus/ModbusMaster.h`

RTU over RS-485 and TCP over a socket. The register model is identical, so the
calls are identical; only the framing differs.

- [ModbusError](#modbuserror)
- [ModbusRtuMaster](#modbusrtumaster)
- [ModbusTcpClient](#modbustcpclient)
- [Statistics](#statistics)
- [Register arithmetic](#register-arithmetic)
- [Function and exception codes](#function-and-exception-codes)
- [The codec](#the-codec)

---

## ModbusError

Modbus has two quite different kinds of failure and the API keeps them apart,
because they point in opposite directions.

```cpp
struct ModbusError {
  Status          status;
  ModbusException exception;

  bool ok() const;         // the data is in your buffer
  bool refused() const;    // the slave answered, and said no
  const char* describe() const;
};
```

```cpp
ModbusError error = modbus.readHoldingRegisters(1, 0x0000, 4, values);

if (error.ok()) {
  // values[] is filled in
} else if (error.refused()) {
  // the slave is there, reachable, and declined
  Serial.println(toString(error.exception));   // "illegal data address"
} else {
  // nothing usable came back
  Serial.println(toString(error.status));      // "timeout", "CRC mismatch"
}
```

`describe()` prints whichever applies, so one line covers both:

```cpp
if (!error.ok()) Serial.println(error.describe());
```

**A refusal is good news.** It means the wiring, the address and the baud rate
are all correct and only the register number is wrong. A timeout means none of
that is established yet.

`ok()` and `refused()` are predicates over the pair, not shorthand for a
comparison — which is why they exist here while plain `Status` values are
compared against `NB_OK` directly.

---

## ModbusRtuMaster

```cpp
ModbusRtuMaster modbus(HalfDuplexTransport& transport);
ModbusRtuMaster modbus(HalfDuplexTransport& transport,
                       const ModbusRtuOptions& options);
```

Takes any [`HalfDuplexTransport`](adapters.md#halfduplextransport). There are
two, and which one you want depends on the hardware in front of you.

```cpp
// An RS-485 transceiver, with direction control:
Rs485 bus(Serial1, 9600, /*de_pin=*/3, /*re_pin=*/2);
ModbusRtuMaster modbus(bus.driver());

// A plain UART or an RS-232 link, with no transceiver at all:
SerialLink rtu_link(Serial1, 9600);
ModbusRtuMaster modbus(rtu_link.transport());
```

See [plain serial and RS-232](rs485.md#plain-serial-and-rs-232) for what the
second one keeps from the RS-485 line discipline and what it drops.

### Options

```cpp
struct ModbusRtuOptions {
  uint32_t response_timeout_ms;  // default 500
  uint8_t  retries;              // default 1
};
```

| Field | Type | Meaning |
| --- | --- | --- |
| `response_timeout_ms` | `uint32_t` | How long a slave may take to *start* replying. Raise it for slow devices; lower it to 60 for an address scan. |
| `retries` | `uint8_t` | Extra attempts after a timeout or a corrupted reply. One is a good default on a real 485 line. A refusal is never retried — the slave has already answered. |

Mutable at runtime:

```cpp
modbus.options().response_timeout_ms = 200;
modbus.options().retries = 0;
```

### Reads

Every read writes into a buffer you own; nothing is stored in the master.

#### `ModbusError readHoldingRegisters(uint8_t unit, uint16_t address, uint16_t quantity, uint16_t* values)`

| Parameter | Type | Meaning |
| --- | --- | --- |
| `unit` | `uint8_t` | Slave address, 1–247. **0 is a broadcast** and is never answered. |
| `address` | `uint16_t` | First register. 0-based on the wire. |
| `quantity` | `uint16_t` | How many to read. At most `MODBUS_MAX_REGISTERS_PER_CALL`. |
| `values` | `uint16_t*` | An array of at least `quantity` entries. |

**Returns** — `ok()`; `refused()` with the exception; or a transport failure.
Asking for more than the buffer allows fails with `NB_BUFFER_TOO_SMALL` **before
anything is sent**, so you never get a truncated read.

```cpp
uint16_t values[4];
ModbusError error = modbus.readHoldingRegisters(1, 0x0000, 4, values);
if (!error.ok()) Serial.println(error.describe());
```

Register addressing catches everyone once. Vendors document either 0-based
"protocol" addresses or 1-based "PLC" addresses, where 40001 means holding
register 0. If everything comes back as `MODBUS_ILLEGAL_DATA_ADDRESS`, try one
lower.

#### `ModbusError readInputRegisters(uint8_t unit, uint16_t address, uint16_t quantity, uint16_t* values)`

Read-only registers — live measurements, on most sensors.

#### `ModbusError readCoils(uint8_t unit, uint16_t address, uint16_t quantity, uint8_t* packed_bits)`
#### `ModbusError readDiscreteInputs(uint8_t unit, uint16_t address, uint16_t quantity, uint8_t* packed_bits)`

Single-bit values, packed eight to a byte, lowest coil first. `packed_bits` must
hold at least `modbusCoilBytes(quantity)` bytes.

```cpp
uint8_t packed[2] = {0, 0};                       // 16 coils
modbus.readCoils(1, 0, 16, packed);
for (uint8_t i = 0; i < 16; ++i) {
  Serial.print(modbusCoilBit(packed, i) ? '1' : '0');
}
```

#### `ModbusError readUint32(uint8_t unit, uint16_t address, uint32_t* value, ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST)`
#### `ModbusError readFloat32(uint8_t unit, uint16_t address, float* value, ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST)`

Reads two consecutive registers and assembles them. See [register
arithmetic](#register-arithmetic) for the word-order question, which you will
hit sooner or later.

### Writes

| Signature | Description |
| --- | --- |
| `ModbusError writeRegister(uint8_t unit, uint16_t address, uint16_t value)` | FC 06. |
| `ModbusError writeCoil(uint8_t unit, uint16_t address, bool on)` | FC 05. |
| `ModbusError writeRegisters(uint8_t unit, uint16_t address, const uint16_t* values, uint8_t count)` | FC 16. `count` at most 123. |
| `ModbusError writeCoils(uint8_t unit, uint16_t address, const uint8_t* packed_bits, uint16_t coil_count)` | FC 15. |
| `ModbusError writeUint32(uint8_t unit, uint16_t address, uint32_t value, ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST)` | Two registers. |
| `ModbusError writeFloat32(uint8_t unit, uint16_t address, float value, ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST)` | Two registers. |

Every write **checks the echo**: the slave must repeat the address and the value
it accepted, and a mismatch is `NB_PROTOCOL_ERROR`. That catches a device which
silently clamped a value to its own limits — an error that otherwise shows up
weeks later as a machine behaving oddly.

### Escape hatch

#### `ModbusError transactRaw(uint8_t unit, const uint8_t* request_pdu, size_t request_length, uint8_t* response_pdu, size_t response_capacity, size_t* response_length)`

Sends a PDU you built yourself and hands back the response PDU. The unit id and
the CRC are added and checked for you. This is how you reach vendor-specific
function codes and FC 0x2B device identification.

```cpp
const uint8_t request[] = {0x2B, 0x0E, 0x01, 0x00};   // read device id
uint8_t response[32];
size_t length = 0;
modbus.transactRaw(1, request, sizeof(request), response, sizeof(response),
                   &length);
```

### What the master checks for you

On every transaction:

- the unit id in the reply matches the one asked — a reply from another slave is
  `NB_PROTOCOL_ERROR`, not silently decoded;
- the function code matches, or is the matching exception code;
- the CRC is correct;
- the byte count is consistent and the frame is the expected length;
- for writes, the echoed address and value match the request.

Getting any of these wrong is how a Modbus implementation ends up returning
plausible nonsense.

### Buffer limits

```cpp
static const uint16_t MODBUS_MAX_REGISTERS_PER_CALL;   // (BUFFER - 5) / 2
```

29 with the default 64-byte buffer. Raise `NIUSBUS_MODBUS_BUFFER` to 260 for the
protocol maximum of 125 registers, at the cost of 260 bytes of RAM per master.

---

## ModbusTcpClient

```cpp
ModbusTcpClient modbus(FullDuplexTransport& transport);
ModbusTcpClient modbus(FullDuplexTransport& transport,
                       const ModbusTcpOptions& options);
```

```cpp
W5500Socket socket;
socket.attach(eth.driver(), 0);
socket.connect(Ipv4(192, 168, 1, 100), 502);

ModbusTcpClient modbus(socket);
```

Same call names as RTU: `readHoldingRegisters`, `readInputRegisters`,
`readCoils`, `writeRegister`, `writeCoil`, `writeRegisters`, `readFloat32`.

```cpp
struct ModbusTcpOptions {
  uint32_t response_timeout_ms;   // default 1000
  uint8_t  retries;               // default 0
};
```

### How TCP framing differs

The client reads the six-byte MBAP header first and then exactly the number of
bytes it announces, so TCP splitting a message across segments cannot break
framing. There is no timing involved and no CRC — the header carries an explicit
length.

It also checks the transaction id, which is how a TCP client can tell a late
reply from the one it is waiting for. RTU has no equivalent and cannot.

**The unit id still matters.** On a native TCP device it is usually ignored and
1 or 255 both work. Through an RTU gateway it selects the serial slave behind
the gateway, and getting it wrong means talking to the wrong machine.

---

## Statistics

Both masters keep running totals. Poll them to notice a line that works but is
losing traffic — the failure that otherwise stays invisible until it becomes
total.

```cpp
struct ModbusStatistics {
  uint32_t requests;         // transactions attempted, retries included
  uint32_t responses;        // well-formed replies that matched
  uint32_t timeouts;         // nothing came back at all
  uint32_t crc_errors;       // a reply arrived corrupted
  uint32_t frame_errors;     // malformed, or the wrong length
  uint32_t protocol_errors;  // wrong slave, wrong function, bad echo
  uint32_t exceptions;       // the slave answered, and refused
  uint32_t retries;          // requests that had to be sent again

  uint32_t lost() const;           // timeouts + crc + frame + protocol
  uint16_t lossPermille() const;   // lost() as parts per thousand of requests
  bool     healthy() const;        // lost() == 0
};
```

| Signature | Description |
| --- | --- |
| `const ModbusStatistics& statistics() const` | The totals. |
| `void resetStatistics()` | Zero them. |
| `Status lastTransportError() const` | The transport status of the last transaction. |

```cpp
const ModbusStatistics& s = modbus.statistics();
Serial.print(s.lossPermille());
Serial.println(F(" lost per 1000"));
```

### Reading the numbers

Modbus has no sequence numbers and no acknowledgements, so **a lost request and
a lost response look identical** — both are a timeout. What you *can* separate
is the category, and each points somewhere different:

| Dominant counter | What it means |
| --- | --- |
| `timeouts` | Silence. A slave that drops off, an address that is wrong, or polling faster than the device can answer. |
| `crc_errors` | Corruption. Missing terminators, a long unshielded run, or a baud rate that is close but not exact. |
| `protocol_errors` | Confusion. Two devices sharing an address, or late replies from earlier timeouts still arriving. |
| `exceptions` | The link is fine. You are asking for registers that do not exist. |

A single timeout means nothing. A steady few per thousand means the line is
marginal and will fail properly later.

`retries` is counted separately from `requests`, so one transaction that needed
two attempts shows as one request and one retry. The loss figure stays honest.

---

## Register arithmetic

Modbus only ever moves 16-bit registers. Anything wider is two or four of them
glued together, and **vendors disagree about the order**.

```cpp
enum ModbusWordOrder : uint8_t {
  MODBUS_HIGH_WORD_FIRST,  // big-endian, the specification's own order
  MODBUS_LOW_WORD_FIRST    // "word-swapped", common on meters and PLCs
};
```

If a 32-bit value reads as nonsense but its two halves look plausible on their
own, swap the order. That is the whole diagnosis.

| Function | Returns | Description |
| --- | --- | --- |
| `modbusToUint32(const uint16_t* registers, ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST)` | `uint32_t` | |
| `modbusToInt32(const uint16_t* registers, ModbusWordOrder order = ...)` | `int32_t` | Signed, two's complement. |
| `modbusToFloat32(const uint16_t* registers, ModbusWordOrder order = ...)` | `float` | IEEE 754. |
| `modbusFromUint32(uint32_t value, uint16_t* registers, ModbusWordOrder order = ...)` | `void` | Writes two registers. |
| `modbusFromFloat32(float value, uint16_t* registers, ModbusWordOrder order = ...)` | `void` | |

```cpp
uint16_t registers[2];
modbus.readHoldingRegisters(1, 0x0010, 2, registers);
float power = modbusToFloat32(registers);
// nonsense? try:
float power2 = modbusToFloat32(registers, MODBUS_LOW_WORD_FIRST);
```

### Coil bits

| Function | Returns | Description |
| --- | --- | --- |
| `modbusCoilBit(const uint8_t* packed, uint16_t index)` | `bool` | Reads one bit. Bit 0 of byte 0 is the first coil of the range you asked for. |
| `modbusSetCoilBit(uint8_t* packed, uint16_t index, bool value)` | `void` | |
| `modbusCoilBytes(uint16_t coil_count)` | `uint16_t` | Bytes needed for that many coils. |

---

## Function and exception codes

```cpp
enum ModbusFunction : uint8_t {
  MODBUS_READ_COILS             = 0x01,
  MODBUS_READ_DISCRETE_INPUTS   = 0x02,
  MODBUS_READ_HOLDING_REGISTERS = 0x03,
  MODBUS_READ_INPUT_REGISTERS   = 0x04,
  MODBUS_WRITE_COIL             = 0x05,
  MODBUS_WRITE_REGISTER         = 0x06,
  MODBUS_WRITE_COILS            = 0x0F,
  MODBUS_WRITE_REGISTERS        = 0x10,
  MODBUS_READ_WRITE_REGISTERS   = 0x17
};
```

```cpp
enum ModbusException : uint8_t {
  MODBUS_EXCEPTION_NONE            = 0x00,
  MODBUS_ILLEGAL_FUNCTION          = 0x01,
  MODBUS_ILLEGAL_DATA_ADDRESS      = 0x02,
  MODBUS_ILLEGAL_DATA_VALUE        = 0x03,
  MODBUS_DEVICE_FAILURE            = 0x04,
  MODBUS_ACKNOWLEDGE               = 0x05,
  MODBUS_DEVICE_BUSY               = 0x06,
  MODBUS_NEGATIVE_ACKNOWLEDGE      = 0x07,
  MODBUS_MEMORY_PARITY_ERROR       = 0x08,
  MODBUS_GATEWAY_PATH_UNAVAILABLE  = 0x0A,
  MODBUS_GATEWAY_NO_RESPONSE       = 0x0B
};
```

Both have a `toString()`.

| Exception | What to do |
| --- | --- |
| `MODBUS_ILLEGAL_DATA_ADDRESS` | That register does not exist. Try one lower — the vendor probably documents 1-based addresses. |
| `MODBUS_ILLEGAL_FUNCTION` | The device does not implement that function code. Many simple sensors only support FC 03 and FC 04. |
| `MODBUS_ILLEGAL_DATA_VALUE` | The value is out of range, or you asked for too many registers at once. |
| `MODBUS_DEVICE_BUSY` | Slow the polling down and retry. |
| `MODBUS_GATEWAY_NO_RESPONSE` | You are talking through a TCP-to-RTU gateway and the serial slave behind it did not answer. Check the unit id. |

---

## The codec

`ModbusPdu` builds and parses the function-code part of a message — everything
except the RTU address and CRC, or the TCP MBAP header. Use it directly only if
you are writing your own transport; the masters wrap it.

Every function is static, writes into a buffer you supply, and never allocates.

| Signature | Description |
| --- | --- |
| `Status encodeRead(ModbusFunction function, uint16_t address, uint16_t quantity, MutableBuffer pdu, size_t* length)` | FC 01–04. 5 bytes. |
| `Status encodeWriteRegister(uint16_t address, uint16_t value, MutableBuffer pdu, size_t* length)` | FC 06. |
| `Status encodeWriteCoil(uint16_t address, bool on, MutableBuffer pdu, size_t* length)` | FC 05. |
| `Status encodeWriteRegisters(uint16_t address, const uint16_t* values, uint8_t count, MutableBuffer pdu, size_t* length)` | FC 16. |
| `Status encodeWriteCoils(uint16_t address, const uint8_t* packed_bits, uint16_t coil_count, MutableBuffer pdu, size_t* length)` | FC 15. |
| `ModbusError checkResponse(const uint8_t* pdu, size_t length, ModbusFunction expected)` | Rejects a mismatched function code; reports a refusal. |
| `ModbusError parseRegisters(const uint8_t* pdu, size_t length, ModbusFunction expected, uint16_t* values, uint16_t capacity, uint16_t* count_out)` | |
| `ModbusError parseCoils(const uint8_t* pdu, size_t length, ModbusFunction expected, uint8_t* packed_bits, uint16_t capacity, uint16_t* byte_count_out)` | |
| `ModbusError parseEcho(const uint8_t* pdu, size_t length, ModbusFunction expected, uint16_t expected_address, uint16_t expected_value)` | |
| `size_t expectedResponseLength(ModbusFunction function, uint16_t quantity)` | How long the reply must be, so a master can read exactly that instead of waiting for silence. `0` when it is only known once the byte count arrives. |

### `uint16_t modbusCrc(const uint8_t* data, size_t length)`

CRC-16/MODBUS.

```cpp
const uint8_t request[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x02};
uint16_t crc = modbusCrc(request, sizeof(request));   // 0x0BC4
```

Note that Modbus is big-endian everywhere **except** its CRC, which goes on the
wire low byte first. Getting that backwards produces a master whose every
request is ignored, with no other symptom.
