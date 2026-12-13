// niusbus/Modbus.h - Modbus function codes, CRC, PDU codec and the register
// arithmetic every real device forces on you.
//
// The codec here knows nothing about wires. RTU framing (address + CRC) and TCP
// framing (the MBAP header) live in ModbusMaster.h on top of it, so the same
// encode/parse code serves both.

#ifndef NIUSBUS_MODBUS_H
#define NIUSBUS_MODBUS_H

#include <string.h>

#include "Core.h"

namespace niusbus {

// --- Function codes ---------------------------------------------------------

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

inline const char* toString(ModbusFunction function) {
  switch (function) {
    case MODBUS_READ_COILS:              return "read coils";
    case MODBUS_READ_DISCRETE_INPUTS:     return "read discrete inputs";
    case MODBUS_READ_HOLDING_REGISTERS:   return "read holding registers";
    case MODBUS_READ_INPUT_REGISTERS:     return "read input registers";
    case MODBUS_WRITE_COIL:        return "write single coil";
    case MODBUS_WRITE_REGISTER:    return "write single register";
    case MODBUS_WRITE_COILS:     return "write multiple coils";
    case MODBUS_WRITE_REGISTERS: return "write multiple registers";
    case MODBUS_READ_WRITE_REGISTERS: return "read/write registers";
  }
  return "unknown";
}

// --- Exceptions -------------------------------------------------------------
//
// A slave that understood the request but refuses it answers with the function
// code ORed with 0x80 and one of these. That is a successful transaction at the
// transport level, so the masters report it through ModbusError rather than
// through Status.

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

inline const char* toString(ModbusException exception) {
  switch (exception) {
    case MODBUS_EXCEPTION_NONE:                 return "none";
    case MODBUS_ILLEGAL_FUNCTION:      return "illegal function";
    case MODBUS_ILLEGAL_DATA_ADDRESS:   return "illegal data address";
    case MODBUS_ILLEGAL_DATA_VALUE:     return "illegal data value";
    case MODBUS_DEVICE_FAILURE:  return "server device failure";
    case MODBUS_ACKNOWLEDGE:          return "acknowledge (in progress)";
    case MODBUS_DEVICE_BUSY:     return "server device busy";
    case MODBUS_NEGATIVE_ACKNOWLEDGE:  return "negative acknowledge";
    case MODBUS_MEMORY_PARITY_ERROR:    return "memory parity error";
    case MODBUS_GATEWAY_PATH_UNAVAILABLE: return "gateway path unavailable";
    case MODBUS_GATEWAY_NO_RESPONSE:
      return "gateway target did not respond";
  }
  return "unknown exception";
}

// The outcome of one transaction: a transport-level Status plus, when the
// slave answered with a refusal, the exception code it sent.
struct ModbusError {
  Status status;
  ModbusException exception;

  ModbusError() : status(NB_OK), exception(MODBUS_EXCEPTION_NONE) {}
  ModbusError(Status s) : status(s), exception(MODBUS_EXCEPTION_NONE) {}
  ModbusError(ModbusException e)
      : status(NB_PROTOCOL_ERROR), exception(e) {}

  // Predicates over the pair, not shorthand for a comparison: a transaction can
  // succeed at the transport level and still be a refusal.
  bool ok() const { return status == NB_OK; }
  bool refused() const { return exception != MODBUS_EXCEPTION_NONE; }

  const char* describe() const {
    return refused() ? toString(exception) : toString(status);
  }
};

// --- CRC-16/MODBUS ----------------------------------------------------------

inline uint16_t modbusCrc(const uint8_t* data, size_t length) {
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < length; ++i) {
    crc = static_cast<uint16_t>(crc ^ data[i]);
    for (uint8_t bit = 0; bit < 8u; ++bit) {
      crc = (crc & 0x0001u) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001u)
                            : static_cast<uint16_t>(crc >> 1);
    }
  }
  return crc;
}

// --- Register arithmetic ----------------------------------------------------
//
// Modbus only ever moves 16-bit registers. Anything wider is two or four of
// them glued together, and vendors disagree about the order. If a 32-bit value
// reads as nonsense but its two halves look plausible, swap the word order.

enum ModbusWordOrder : uint8_t {
  MODBUS_HIGH_WORD_FIRST,  // big-endian, the Modbus specification's own order
  MODBUS_LOW_WORD_FIRST    // "word-swapped", common on meters and PLCs
};

inline uint32_t modbusToUint32(const uint16_t* registers,
                               ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST) {
  const uint16_t high = (order == MODBUS_HIGH_WORD_FIRST) ? registers[0]
                                                                   : registers[1];
  const uint16_t low = (order == MODBUS_HIGH_WORD_FIRST) ? registers[1]
                                                                  : registers[0];
  return (static_cast<uint32_t>(high) << 16) | low;
}

inline int32_t modbusToInt32(const uint16_t* registers,
                             ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST) {
  return static_cast<int32_t>(modbusToUint32(registers, order));
}

inline float modbusToFloat32(const uint16_t* registers,
                             ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST) {
  const uint32_t bits = modbusToUint32(registers, order);
  float value = 0.0f;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

inline void modbusFromUint32(uint32_t value, uint16_t* registers,
                             ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST) {
  const uint16_t high = static_cast<uint16_t>(value >> 16);
  const uint16_t low = static_cast<uint16_t>(value);
  registers[0] = (order == MODBUS_HIGH_WORD_FIRST) ? high : low;
  registers[1] = (order == MODBUS_HIGH_WORD_FIRST) ? low : high;
}

inline void modbusFromFloat32(float value, uint16_t* registers,
                              ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST) {
  uint32_t bits = 0;
  memcpy(&bits, &value, sizeof(bits));
  modbusFromUint32(bits, registers, order);
}

// Reads one bit out of a packed coil response, where bit 0 of byte 0 is the
// first coil of the range you asked for.
inline bool modbusCoilBit(const uint8_t* packed, uint16_t index) {
  return (packed[index / 8u] & (1u << (index % 8u))) != 0u;
}

inline void modbusSetCoilBit(uint8_t* packed, uint16_t index, bool value) {
  const uint8_t mask = static_cast<uint8_t>(1u << (index % 8u));
  if (value) {
    packed[index / 8u] = static_cast<uint8_t>(packed[index / 8u] | mask);
  } else {
    packed[index / 8u] = static_cast<uint8_t>(packed[index / 8u] & ~mask);
  }
}

inline uint16_t modbusCoilBytes(uint16_t coil_count) {
  return static_cast<uint16_t>(coil_count / 8u + (coil_count % 8u != 0u));
}

// --- PDU codec --------------------------------------------------------------
//
// A PDU is the function code plus its arguments - the part of a message that is
// identical on RTU and on TCP. All of these write into a caller-supplied buffer
// and never allocate.

class ModbusPdu {
 public:
  // FC 01-04: function code, start address, quantity. Always 5 bytes.
  static Status encodeRead(ModbusFunction function, uint16_t address,
                           uint16_t quantity, MutableBuffer pdu, size_t* length) {
    if (!pdu.valid() || length == 0) return NB_INVALID_ARGUMENT;
    if (pdu.size < 5u) return NB_BUFFER_TOO_SMALL;
    if (quantity == 0) return NB_INVALID_ARGUMENT;

    pdu.data[0] = static_cast<uint8_t>(function);
    be::put16(pdu.data + 1, address);
    be::put16(pdu.data + 3, quantity);
    *length = 5;
    return NB_OK;
  }

  // FC 06: write one holding register.
  static Status encodeWriteRegister(uint16_t address, uint16_t value,
                                    MutableBuffer pdu, size_t* length) {
    if (!pdu.valid() || length == 0) return NB_INVALID_ARGUMENT;
    if (pdu.size < 5u) return NB_BUFFER_TOO_SMALL;

    pdu.data[0] = static_cast<uint8_t>(MODBUS_WRITE_REGISTER);
    be::put16(pdu.data + 1, address);
    be::put16(pdu.data + 3, value);
    *length = 5;
    return NB_OK;
  }

  // FC 05: write one coil. The wire encoding is 0xFF00 for on, 0x0000 for off -
  // any other value is an illegal-data-value exception.
  static Status encodeWriteCoil(uint16_t address, bool on, MutableBuffer pdu,
                                size_t* length) {
    if (!pdu.valid() || length == 0) return NB_INVALID_ARGUMENT;
    if (pdu.size < 5u) return NB_BUFFER_TOO_SMALL;

    pdu.data[0] = static_cast<uint8_t>(MODBUS_WRITE_COIL);
    be::put16(pdu.data + 1, address);
    be::put16(pdu.data + 3, on ? 0xFF00u : 0x0000u);
    *length = 5;
    return NB_OK;
  }

  // FC 10: write up to 123 consecutive holding registers.
  static Status encodeWriteRegisters(uint16_t address, const uint16_t* values,
                                     uint8_t count, MutableBuffer pdu,
                                     size_t* length) {
    if (!pdu.valid() || length == 0 || values == 0) return NB_INVALID_ARGUMENT;
    if (count == 0 || count > 123u) return NB_INVALID_ARGUMENT;

    const size_t total = 6u + (static_cast<size_t>(count) * 2u);
    if (pdu.size < total) return NB_BUFFER_TOO_SMALL;

    pdu.data[0] = static_cast<uint8_t>(MODBUS_WRITE_REGISTERS);
    be::put16(pdu.data + 1, address);
    be::put16(pdu.data + 3, count);
    pdu.data[5] = static_cast<uint8_t>(count * 2u);
    for (uint8_t i = 0; i < count; ++i) {
      be::put16(pdu.data + 6 + (i * 2), values[i]);
    }
    *length = total;
    return NB_OK;
  }

  // FC 0F: write up to 1968 consecutive coils, packed eight per byte.
  static Status encodeWriteCoils(uint16_t address, const uint8_t* packed_bits,
                                 uint16_t coil_count, MutableBuffer pdu,
                                 size_t* length) {
    if (!pdu.valid() || length == 0 || packed_bits == 0) {
      return NB_INVALID_ARGUMENT;
    }
    if (coil_count == 0 || coil_count > 1968u) return NB_INVALID_ARGUMENT;

    const uint16_t byte_count = modbusCoilBytes(coil_count);
    const size_t total = 6u + byte_count;
    if (pdu.size < total) return NB_BUFFER_TOO_SMALL;

    pdu.data[0] = static_cast<uint8_t>(MODBUS_WRITE_COILS);
    be::put16(pdu.data + 1, address);
    be::put16(pdu.data + 3, coil_count);
    pdu.data[5] = static_cast<uint8_t>(byte_count);
    copyBytes(pdu.data + 6, packed_bits, byte_count);
    *length = total;
    return NB_OK;
  }

  // Rejects a response whose function code does not match the request, and
  // reports the exception when the slave refused. `length` is the PDU length.
  static ModbusError checkResponse(const uint8_t* pdu, size_t length,
                                   ModbusFunction expected) {
    if (pdu == 0 || length < 2u) return ModbusError(NB_FRAME_ERROR);

    if (pdu[0] == (static_cast<uint8_t>(expected) | 0x80u)) {
      return ModbusError(static_cast<ModbusException>(pdu[1]));
    }
    if (pdu[0] != static_cast<uint8_t>(expected)) {
      // A different function code means the reply belongs to another request -
      // usually a late answer that arrived after a timeout.
      return ModbusError(NB_PROTOCOL_ERROR);
    }
    return ModbusError();
  }

  // Unpacks the register payload of an FC 03 / 04 response.
  static ModbusError parseRegisters(const uint8_t* pdu, size_t length,
                                    ModbusFunction expected, uint16_t* values,
                                    uint16_t capacity, uint16_t* count_out) {
    const ModbusError error = checkResponse(pdu, length, expected);
    if (!error.ok()) return error;
    if (length < 2u) return ModbusError(NB_FRAME_ERROR);

    const uint8_t byte_count = pdu[1];
    if ((byte_count % 2u) != 0u) return ModbusError(NB_FRAME_ERROR);
    if (length != static_cast<size_t>(byte_count) + 2u) {
      return ModbusError(NB_FRAME_ERROR);
    }

    const uint16_t registers = static_cast<uint16_t>(byte_count / 2u);
    if (registers > capacity) return ModbusError(NB_BUFFER_TOO_SMALL);

    for (uint16_t i = 0; i < registers; ++i) {
      values[i] = be::get16(pdu + 2 + (i * 2));
    }
    if (count_out) *count_out = registers;
    return ModbusError();
  }

  // Unpacks the packed-bit payload of an FC 01 / 02 response.
  static ModbusError parseCoils(const uint8_t* pdu, size_t length,
                                ModbusFunction expected, uint8_t* packed_bits,
                                uint16_t capacity, uint16_t* byte_count_out) {
    const ModbusError error = checkResponse(pdu, length, expected);
    if (!error.ok()) return error;
    if (length < 2u) return ModbusError(NB_FRAME_ERROR);

    const uint8_t byte_count = pdu[1];
    if (length != static_cast<size_t>(byte_count) + 2u) {
      return ModbusError(NB_FRAME_ERROR);
    }
    if (byte_count > capacity) return ModbusError(NB_BUFFER_TOO_SMALL);

    copyBytes(packed_bits, pdu + 2, byte_count);
    if (byte_count_out) *byte_count_out = byte_count;
    return ModbusError();
  }

  // FC 05, 06, 0F and 10 all echo the address and either the value or the
  // quantity. Checking the echo catches a slave that quietly clamped a value.
  static ModbusError parseEcho(const uint8_t* pdu, size_t length,
                               ModbusFunction expected, uint16_t expected_address,
                               uint16_t expected_value) {
    const ModbusError error = checkResponse(pdu, length, expected);
    if (!error.ok()) return error;
    if (length < 5u) return ModbusError(NB_FRAME_ERROR);

    if (be::get16(pdu + 1) != expected_address) {
      return ModbusError(NB_PROTOCOL_ERROR);
    }
    if (be::get16(pdu + 3) != expected_value) {
      return ModbusError(NB_PROTOCOL_ERROR);
    }
    return ModbusError();
  }

  // How long the response PDU to this request must be, so a master can read
  // exactly that many bytes instead of waiting for the line to fall silent.
  // Returns 0 when the length is only known once the byte count has arrived.
  static size_t expectedResponseLength(ModbusFunction function, uint16_t quantity) {
    switch (function) {
      case MODBUS_READ_COILS:
      case MODBUS_READ_DISCRETE_INPUTS:
        return 2u + modbusCoilBytes(quantity);
      case MODBUS_READ_HOLDING_REGISTERS:
      case MODBUS_READ_INPUT_REGISTERS:
        return 2u + (static_cast<size_t>(quantity) * 2u);
      case MODBUS_WRITE_COIL:
      case MODBUS_WRITE_REGISTER:
      case MODBUS_WRITE_COILS:
      case MODBUS_WRITE_REGISTERS:
        return 5u;
      default:
        return 0u;
    }
  }
};

}  // namespace niusbus

#endif  // NIUSBUS_MODBUS_H
