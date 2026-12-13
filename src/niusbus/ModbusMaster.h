// niusbus/ModbusMaster.h - Modbus RTU master and Modbus TCP client.
//
// Both classes take a transport (Rs485Driver for RTU, a W5500 socket or any
// FullDuplexTransport for TCP) and turn the codec in Modbus.h into one call per
// operation. Register data is written into a buffer you own, so nothing here
// holds a 250-byte response struct.
//
//   uint16_t values[4];
//   ModbusError error = master.readHoldingRegisters(1, 0x0000, 4, values);
//   if (!error.ok()) Serial.println(error.describe());

#ifndef NIUSBUS_MODBUS_MASTER_H
#define NIUSBUS_MODBUS_MASTER_H

#include "Adapters.h"
#include "Modbus.h"

// Largest single message the masters can build or receive, in bytes. 64 leaves
// room for 29 registers per transaction and costs 64 bytes of RAM per master
// object, which suits an Uno. Raise it to 260 for the protocol maximum of 125
// registers:  #define NIUSBUS_MODBUS_BUFFER 260
#ifndef NIUSBUS_MODBUS_BUFFER
#define NIUSBUS_MODBUS_BUFFER 64
#endif

namespace niusbus {

// Registers that fit in one transaction with the configured buffer.
// RTU spends 1 byte on the address, 1 on the function code, 1 on the byte count
// and 2 on the CRC.
static const uint16_t MODBUS_MAX_REGISTERS_PER_CALL =
    (NIUSBUS_MODBUS_BUFFER - 5) / 2;

// --- RTU master -------------------------------------------------------------

// Running totals for one master. Modbus has no sequence numbers and no
// acknowledgements, so a lost request and a lost response look identical from
// here - both show up as a timeout. What the ratio tells you is whether the
// line is healthy: a few timeouts an hour is a marginal cable, a steady rate is
// a wrong baud rate or a missing terminator.
struct ModbusStatistics {
  uint32_t requests;         // transactions attempted, retries included
  uint32_t responses;        // well-formed replies that matched the request
  uint32_t timeouts;         // nothing came back at all
  uint32_t crc_errors;       // a reply arrived corrupted
  uint32_t frame_errors;     // a reply arrived malformed or the wrong length
  uint32_t protocol_errors;  // wrong slave, wrong function, or a bad echo
  uint32_t exceptions;       // the slave answered, and refused
  uint32_t retries;          // requests that had to be sent again

  ModbusStatistics()
      : requests(0), responses(0), timeouts(0), crc_errors(0), frame_errors(0),
        protocol_errors(0), exceptions(0), retries(0) {}

  // Every transaction that produced nothing usable.
  uint32_t lost() const {
    return timeouts + crc_errors + frame_errors + protocol_errors;
  }

  // Share of transactions that were lost, in parts per thousand. 0 is a clean
  // line; anything above about 10 wants investigating before it gets worse.
  uint16_t lossPermille() const {
    if (requests == 0) return 0;
    return static_cast<uint16_t>((lost() * 1000ul) / requests);
  }

  bool healthy() const { return lost() == 0; }
};

struct ModbusRtuOptions {
  uint32_t response_timeout_ms;  // how long a slave may take to start replying
  uint8_t retries;               // extra attempts after a timeout or CRC error

  ModbusRtuOptions() : response_timeout_ms(500), retries(1) {}
};

class ModbusRtuMaster {
 public:
  explicit ModbusRtuMaster(HalfDuplexTransport& transport)
      : transport_(transport), last_transport_error_(NB_OK) {}

  ModbusRtuMaster(HalfDuplexTransport& transport, const ModbusRtuOptions& options)
      : transport_(transport), options_(options), last_transport_error_(NB_OK) {}

  // Mutable, so a sketch can retune the timeout between calls:
  //   modbus.options().response_timeout_ms = 200;
  ModbusRtuOptions& options() { return options_; }

  // Running totals since the last reset. Poll this to notice a line that works
  // but is losing traffic.
  const ModbusStatistics& statistics() const { return statistics_; }
  void resetStatistics() { statistics_ = ModbusStatistics(); }

  // The kind of failure the last transaction hit, or NB_OK. Handy right after
  // a call that returned a refusal, when error.status alone is not the whole
  // story.
  Status lastTransportError() const { return last_transport_error_; }

  // -- Reads -----------------------------------------------------------------

  ModbusError readHoldingRegisters(uint8_t unit, uint16_t address,
                                   uint16_t quantity, uint16_t* values) {
    return readRegisters(MODBUS_READ_HOLDING_REGISTERS, unit, address,
                         quantity, values);
  }

  ModbusError readInputRegisters(uint8_t unit, uint16_t address, uint16_t quantity,
                                 uint16_t* values) {
    return readRegisters(MODBUS_READ_INPUT_REGISTERS, unit, address,
                         quantity, values);
  }

  // `packed_bits` receives one bit per coil, eight per byte, lowest coil first.
  // Use modbusCoilBit() to unpack.
  ModbusError readCoils(uint8_t unit, uint16_t address, uint16_t quantity,
                        uint8_t* packed_bits) {
    return readBits(MODBUS_READ_COILS, unit, address, quantity,
                    packed_bits);
  }

  ModbusError readDiscreteInputs(uint8_t unit, uint16_t address, uint16_t quantity,
                                 uint8_t* packed_bits) {
    return readBits(MODBUS_READ_DISCRETE_INPUTS, unit, address, quantity,
                    packed_bits);
  }

  // Convenience for the common "one 32-bit value in two registers" layout.
  ModbusError readUint32(uint8_t unit, uint16_t address, uint32_t* value,
                         ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST) {
    uint16_t registers[2] = {0, 0};
    const ModbusError error = readHoldingRegisters(unit, address, 2, registers);
    if (error.ok() && value) *value = modbusToUint32(registers, order);
    return error;
  }

  ModbusError readFloat32(uint8_t unit, uint16_t address, float* value,
                          ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST) {
    uint16_t registers[2] = {0, 0};
    const ModbusError error = readHoldingRegisters(unit, address, 2, registers);
    if (error.ok() && value) *value = modbusToFloat32(registers, order);
    return error;
  }

  // -- Writes ----------------------------------------------------------------

  ModbusError writeRegister(uint8_t unit, uint16_t address, uint16_t value) {
    size_t pdu_length = 0;
    Status status = ModbusPdu::encodeWriteRegister(
        address, value, MutableBuffer(buffer_ + 1, sizeof(buffer_) - 3), &pdu_length);
    if (status != NB_OK) return ModbusError(status);
    return transactEcho(unit, pdu_length, MODBUS_WRITE_REGISTER,
                        address, value);
  }

  ModbusError writeCoil(uint8_t unit, uint16_t address, bool on) {
    size_t pdu_length = 0;
    Status status = ModbusPdu::encodeWriteCoil(
        address, on, MutableBuffer(buffer_ + 1, sizeof(buffer_) - 3), &pdu_length);
    if (status != NB_OK) return ModbusError(status);
    return transactEcho(unit, pdu_length, MODBUS_WRITE_COIL, address,
                        on ? 0xFF00u : 0x0000u);
  }

  ModbusError writeRegisters(uint8_t unit, uint16_t address,
                             const uint16_t* values, uint8_t count) {
    size_t pdu_length = 0;
    Status status = ModbusPdu::encodeWriteRegisters(
        address, values, count, MutableBuffer(buffer_ + 1, sizeof(buffer_) - 3),
        &pdu_length);
    if (status != NB_OK) return ModbusError(status);
    return transactEcho(unit, pdu_length, MODBUS_WRITE_REGISTERS,
                        address, count);
  }

  ModbusError writeCoils(uint8_t unit, uint16_t address, const uint8_t* packed_bits,
                         uint16_t coil_count) {
    size_t pdu_length = 0;
    Status status = ModbusPdu::encodeWriteCoils(
        address, packed_bits, coil_count,
        MutableBuffer(buffer_ + 1, sizeof(buffer_) - 3), &pdu_length);
    if (status != NB_OK) return ModbusError(status);
    return transactEcho(unit, pdu_length, MODBUS_WRITE_COILS,
                        address, coil_count);
  }

  ModbusError writeUint32(uint8_t unit, uint16_t address, uint32_t value,
                          ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST) {
    uint16_t registers[2];
    modbusFromUint32(value, registers, order);
    return writeRegisters(unit, address, registers, 2);
  }

  ModbusError writeFloat32(uint8_t unit, uint16_t address, float value,
                           ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST) {
    uint16_t registers[2];
    modbusFromFloat32(value, registers, order);
    return writeRegisters(unit, address, registers, 2);
  }

  // -- Escape hatch ----------------------------------------------------------

  // Sends a PDU you built yourself and hands back the response PDU. Unit id and
  // CRC are added and checked for you. Vendor-specific function codes and
  // FC 0x17 go through here.
  ModbusError transactRaw(uint8_t unit, const uint8_t* request_pdu,
                          size_t request_length, uint8_t* response_pdu,
                          size_t response_capacity, size_t* response_length) {
    if (request_pdu == 0 || request_length == 0) {
      return ModbusError(NB_INVALID_ARGUMENT);
    }
    if (request_length + 3u > sizeof(buffer_)) {
      return ModbusError(NB_BUFFER_TOO_SMALL);
    }
    copyBytes(buffer_ + 1, request_pdu, request_length);

    size_t received = 0;
    const ModbusError error = exchange(unit, request_length, 0, &received);
    if (!error.ok()) return error;
    if (received > response_capacity) return ModbusError(NB_BUFFER_TOO_SMALL);
    if (response_pdu) copyBytes(response_pdu, buffer_ + 1, received);
    if (response_length) *response_length = received;
    return ModbusError();
  }

 private:
  ModbusError readRegisters(ModbusFunction function, uint8_t unit,
                            uint16_t address, uint16_t quantity,
                            uint16_t* values) {
    if (values == 0) return ModbusError(NB_INVALID_ARGUMENT);
    if (quantity == 0 || quantity > MODBUS_MAX_REGISTERS_PER_CALL) {
      return ModbusError(NB_BUFFER_TOO_SMALL);
    }

    size_t pdu_length = 0;
    Status status = ModbusPdu::encodeRead(
        function, address, quantity, MutableBuffer(buffer_ + 1, sizeof(buffer_) - 3),
        &pdu_length);
    if (status != NB_OK) return ModbusError(status);

    size_t received = 0;
    const ModbusError error = exchange(
        unit, pdu_length, ModbusPdu::expectedResponseLength(function, quantity),
        &received);
    if (!error.ok()) return error;

    uint16_t count = 0;
    const ModbusError parsed = ModbusPdu::parseRegisters(
        buffer_ + 1, received, function, values, quantity, &count);
    if (!parsed.ok()) return parsed;
    if (count != quantity) return ModbusError(NB_FRAME_ERROR);
    return ModbusError();
  }

  ModbusError readBits(ModbusFunction function, uint8_t unit, uint16_t address,
                       uint16_t quantity, uint8_t* packed_bits) {
    if (packed_bits == 0) return ModbusError(NB_INVALID_ARGUMENT);
    const uint16_t needed = modbusCoilBytes(quantity);
    if (quantity == 0 || needed + 5u > sizeof(buffer_)) {
      return ModbusError(NB_BUFFER_TOO_SMALL);
    }

    size_t pdu_length = 0;
    Status status = ModbusPdu::encodeRead(
        function, address, quantity, MutableBuffer(buffer_ + 1, sizeof(buffer_) - 3),
        &pdu_length);
    if (status != NB_OK) return ModbusError(status);

    size_t received = 0;
    const ModbusError error = exchange(
        unit, pdu_length, ModbusPdu::expectedResponseLength(function, quantity),
        &received);
    if (!error.ok()) return error;

    uint16_t byte_count = 0;
    return ModbusPdu::parseCoils(buffer_ + 1, received, function, packed_bits,
                                 needed, &byte_count);
  }

  ModbusError transactEcho(uint8_t unit, size_t pdu_length, ModbusFunction function,
                           uint16_t address, uint16_t value) {
    size_t received = 0;
    const ModbusError error = exchange(unit, pdu_length, 5u, &received);
    if (!error.ok()) return error;
    // Unit 0 is a broadcast: every slave acts on it and none of them answers,
    // so there is nothing to check the echo against.
    if (unit == 0u) return error;
    return ModbusPdu::parseEcho(buffer_ + 1, received, function, address, value);
  }

  // Frames the PDU already sitting at buffer_[1], sends it, and reads the
  // response back into the same place. Retries on timeout and CRC failure,
  // which is what makes a noisy 485 line usable.
  ModbusError exchange(uint8_t unit, size_t pdu_length, size_t expected_pdu_length,
                       size_t* response_pdu_length) {
    buffer_[0] = unit;
    const size_t adu_length = pdu_length + 3u;
    if (adu_length > sizeof(buffer_)) return ModbusError(NB_BUFFER_TOO_SMALL);
    const uint16_t crc = modbusCrc(buffer_, pdu_length + 1u);
    // Modbus is big-endian everywhere except its CRC, which goes out low byte
    // first. Getting this backwards is the classic "every request is ignored".
    buffer_[pdu_length + 1u] = static_cast<uint8_t>(crc);
    buffer_[pdu_length + 2u] = static_cast<uint8_t>(crc >> 8);

    // Broadcasts (unit 0) are never answered.
    const bool broadcast = (unit == 0u);

    uint8_t request[NIUSBUS_MODBUS_BUFFER];
    copyBytes(request, buffer_, adu_length);

    ModbusError last(NB_TIMEOUT);
    const uint16_t attempts = options_.retries + 1u;
    ++statistics_.requests;

    for (uint16_t attempt = 0; attempt < attempts; ++attempt) {
      if (attempt != 0) ++statistics_.retries;
      copyBytes(buffer_, request, adu_length);

      Status status = transport_.transmit(ConstBuffer(buffer_, adu_length));
      if (status != NB_OK) { last = ModbusError(status); continue; }
      if (broadcast) {
        ++statistics_.responses;   // nothing to wait for, so count it as done
        last_transport_error_ = NB_OK;
        return ModbusError();
      }

      last = readResponse(unit, expected_pdu_length, response_pdu_length);
      if (last.ok() || last.refused()) break;
    }

    recordOutcome(last);
    // A refusal is a complete, well-formed reply, so readResponse() calls it a
    // success; the exception code itself sits in the PDU that the caller is
    // about to parse. Count it here, while the frame is still in hand.
    if (last.ok() && (buffer_[1] & 0x80u) != 0u) ++statistics_.exceptions;
    return last;
  }

  // Files the outcome under the right counter, so statistics() can tell a
  // corrupted line apart from a silent one apart from a fussy slave.
  void recordOutcome(const ModbusError& error) {
    last_transport_error_ = error.status;
    if (error.refused()) {
      ++statistics_.exceptions;
      ++statistics_.responses;
      return;
    }
    switch (error.status) {
      case NB_OK:              ++statistics_.responses; break;
      case NB_TIMEOUT:         ++statistics_.timeouts; break;
      case NB_CRC_MISMATCH:    ++statistics_.crc_errors; break;
      case NB_FRAME_ERROR:     ++statistics_.frame_errors; break;
      case NB_PROTOCOL_ERROR:  ++statistics_.protocol_errors; break;
      default:                 ++statistics_.frame_errors; break;
    }
  }

  ModbusError readResponse(uint8_t unit, size_t expected_pdu_length,
                           size_t* response_pdu_length) {
    size_t received = 0;
    Status status = transport_.receive(MutableBuffer(buffer_, sizeof(buffer_)),
                                       &received, options_.response_timeout_ms);
    if (status != NB_OK) return ModbusError(status);
    if (received < 5u) return ModbusError(NB_FRAME_ERROR);

    // The reply must carry the address we asked; anything else is another
    // slave's late answer still sitting on the line.
    if (buffer_[0] != unit) return ModbusError(NB_PROTOCOL_ERROR);

    const uint16_t computed = modbusCrc(buffer_, received - 2u);
    const uint16_t actual = static_cast<uint16_t>(
        buffer_[received - 2u] | (static_cast<uint16_t>(buffer_[received - 1u]) << 8));
    if (computed != actual) return ModbusError(NB_CRC_MISMATCH);

    const size_t pdu_length = received - 3u;
    // An exception reply is short by design, so only enforce the expected size
    // for a normal one.
    const bool is_exception = (buffer_[1] & 0x80u) != 0u;
    if (!is_exception && expected_pdu_length != 0u &&
        pdu_length != expected_pdu_length) {
      return ModbusError(NB_FRAME_ERROR);
    }
    if (response_pdu_length) *response_pdu_length = pdu_length;
    return ModbusError();
  }

  HalfDuplexTransport& transport_;
  ModbusRtuOptions options_;
  ModbusStatistics statistics_;
  Status last_transport_error_;
  uint8_t buffer_[NIUSBUS_MODBUS_BUFFER];
};

// --- TCP client -------------------------------------------------------------

struct ModbusTcpOptions {
  uint32_t response_timeout_ms;
  uint8_t retries;

  ModbusTcpOptions() : response_timeout_ms(1000), retries(0) {}
};

class ModbusTcpClient {
 public:
  explicit ModbusTcpClient(FullDuplexTransport& transport)
      : transport_(transport), last_transport_error_(NB_OK),
        next_transaction_(1) {}

  ModbusTcpClient(FullDuplexTransport& transport, const ModbusTcpOptions& options)
      : transport_(transport), options_(options), last_transport_error_(NB_OK),
        next_transaction_(1) {}

  ModbusTcpOptions& options() { return options_; }

  const ModbusStatistics& statistics() const { return statistics_; }
  void resetStatistics() { statistics_ = ModbusStatistics(); }
  Status lastTransportError() const { return last_transport_error_; }

  ModbusError readHoldingRegisters(uint8_t unit, uint16_t address,
                                   uint16_t quantity, uint16_t* values) {
    return readRegisters(MODBUS_READ_HOLDING_REGISTERS, unit, address,
                         quantity, values);
  }

  ModbusError readInputRegisters(uint8_t unit, uint16_t address, uint16_t quantity,
                                 uint16_t* values) {
    return readRegisters(MODBUS_READ_INPUT_REGISTERS, unit, address,
                         quantity, values);
  }

  ModbusError readCoils(uint8_t unit, uint16_t address, uint16_t quantity,
                        uint8_t* packed_bits) {
    const uint16_t needed = modbusCoilBytes(quantity);
    if (packed_bits == 0) return ModbusError(NB_INVALID_ARGUMENT);
    if (needed + 9u > sizeof(buffer_)) return ModbusError(NB_BUFFER_TOO_SMALL);

    size_t pdu_length = 0;
    Status status = ModbusPdu::encodeRead(
        MODBUS_READ_COILS, address, quantity,
        MutableBuffer(buffer_ + 7, sizeof(buffer_) - 7), &pdu_length);
    if (status != NB_OK) return ModbusError(status);

    size_t received = 0;
    const ModbusError error = exchange(unit, pdu_length, &received);
    if (!error.ok()) return error;

    // A short reply must not leave stale bits in the caller's buffer.
    if (buffer_[7] == MODBUS_READ_COILS &&
        (received != needed + 2u || buffer_[8] != needed)) {
      return ModbusError(NB_FRAME_ERROR);
    }
    uint16_t byte_count = 0;
    return ModbusPdu::parseCoils(buffer_ + 7, received, MODBUS_READ_COILS,
                                 packed_bits, needed, &byte_count);
  }

  ModbusError writeRegister(uint8_t unit, uint16_t address, uint16_t value) {
    size_t pdu_length = 0;
    Status status = ModbusPdu::encodeWriteRegister(
        address, value, MutableBuffer(buffer_ + 7, sizeof(buffer_) - 7),
        &pdu_length);
    if (status != NB_OK) return ModbusError(status);

    size_t received = 0;
    const ModbusError error = exchange(unit, pdu_length, &received);
    if (!error.ok()) return error;
    return ModbusPdu::parseEcho(buffer_ + 7, received,
                                MODBUS_WRITE_REGISTER, address, value);
  }

  ModbusError writeCoil(uint8_t unit, uint16_t address, bool on) {
    size_t pdu_length = 0;
    Status status = ModbusPdu::encodeWriteCoil(
        address, on, MutableBuffer(buffer_ + 7, sizeof(buffer_) - 7), &pdu_length);
    if (status != NB_OK) return ModbusError(status);

    size_t received = 0;
    const ModbusError error = exchange(unit, pdu_length, &received);
    if (!error.ok()) return error;
    return ModbusPdu::parseEcho(buffer_ + 7, received,
                                MODBUS_WRITE_COIL, address,
                                on ? 0xFF00u : 0x0000u);
  }

  ModbusError writeRegisters(uint8_t unit, uint16_t address, const uint16_t* values,
                             uint8_t count) {
    size_t pdu_length = 0;
    Status status = ModbusPdu::encodeWriteRegisters(
        address, values, count, MutableBuffer(buffer_ + 7, sizeof(buffer_) - 7),
        &pdu_length);
    if (status != NB_OK) return ModbusError(status);

    size_t received = 0;
    const ModbusError error = exchange(unit, pdu_length, &received);
    if (!error.ok()) return error;
    return ModbusPdu::parseEcho(buffer_ + 7, received,
                                MODBUS_WRITE_REGISTERS, address,
                                count);
  }

  ModbusError readFloat32(uint8_t unit, uint16_t address, float* value,
                          ModbusWordOrder order = MODBUS_HIGH_WORD_FIRST) {
    uint16_t registers[2] = {0, 0};
    const ModbusError error = readHoldingRegisters(unit, address, 2, registers);
    if (error.ok() && value) *value = modbusToFloat32(registers, order);
    return error;
  }

 private:
  ModbusError readRegisters(ModbusFunction function, uint8_t unit, uint16_t address,
                            uint16_t quantity, uint16_t* values) {
    if (values == 0) return ModbusError(NB_INVALID_ARGUMENT);
    // MBAP header is 6 bytes, then unit + function + byte count.
    if (quantity == 0 || quantity > (sizeof(buffer_) - 9u) / 2u) {
      return ModbusError(NB_BUFFER_TOO_SMALL);
    }

    size_t pdu_length = 0;
    Status status = ModbusPdu::encodeRead(
        function, address, quantity, MutableBuffer(buffer_ + 7, sizeof(buffer_) - 7),
        &pdu_length);
    if (status != NB_OK) return ModbusError(status);

    size_t received = 0;
    const ModbusError error = exchange(unit, pdu_length, &received);
    if (!error.ok()) return error;

    uint16_t count = 0;
    const ModbusError parsed = ModbusPdu::parseRegisters(buffer_ + 7, received,
                                                         function, values, quantity,
                                                         &count);
    if (!parsed.ok()) return parsed;
    if (count != quantity) return ModbusError(NB_FRAME_ERROR);
    return ModbusError();
  }

  // Wraps the PDU at buffer_[7] in an MBAP header and exchanges it.
  //
  // MBAP: transaction id (2), protocol id (2, always 0), length (2), unit (1).
  // The length field counts the unit byte plus the PDU, which is why a TCP
  // reader can always find the end of a message - unlike RTU, there is no
  // timing involved.
  ModbusError exchange(uint8_t unit, size_t pdu_length, size_t* response_length) {
    if (!transport_.connected()) return ModbusError(NB_NOT_READY);
    if (pdu_length + 7u > sizeof(buffer_)) return ModbusError(NB_BUFFER_TOO_SMALL);

    // readResponse can overwrite the PDU even when the transaction ID is stale.
    uint8_t request[NIUSBUS_MODBUS_BUFFER - 7];
    if (options_.retries) copyBytes(request, buffer_ + 7, pdu_length);

    ModbusError last(NB_TIMEOUT);
    const uint16_t attempts = options_.retries + 1u;
    ++statistics_.requests;

    for (uint16_t attempt = 0; attempt < attempts; ++attempt) {
      if (attempt != 0) {
        ++statistics_.retries;
        copyBytes(buffer_ + 7, request, pdu_length);
      }
      const uint16_t transaction = next_transaction_++;
      if (next_transaction_ == 0) next_transaction_ = 1;

      be::put16(buffer_, transaction);
      be::put16(buffer_ + 2, 0);                                   // protocol id
      be::put16(buffer_ + 4, static_cast<uint16_t>(pdu_length + 1u));
      buffer_[6] = unit;

      Status status = transport_.write(ConstBuffer(buffer_, pdu_length + 7u));
      if (status != NB_OK) { last = ModbusError(status); continue; }

      last = readResponse(transaction, unit, response_length);
      if (last.ok() || last.refused()) break;
    }

    last_transport_error_ = last.status;
    if (last.ok() && (buffer_[7] & 0x80u) != 0u) {
      // The MBAP header parsed cleanly; the refusal is in the PDU behind it.
      ++statistics_.exceptions;
      ++statistics_.responses;
    } else if (last.refused()) {
      ++statistics_.exceptions;
      ++statistics_.responses;
    } else if (last.status == NB_OK) {
      ++statistics_.responses;
    } else if (last.status == NB_TIMEOUT) {
      ++statistics_.timeouts;
    } else if (last.status == NB_PROTOCOL_ERROR) {
      ++statistics_.protocol_errors;
    } else {
      ++statistics_.frame_errors;
    }
    return last;
  }

  ModbusError readResponse(uint16_t transaction, uint8_t unit,
                           size_t* response_length) {
    // Read the fixed 6-byte header first: TCP can split a message anywhere, so
    // the length field is the only safe way to know where it ends.
    Status status = transport_.readExactly(MutableBuffer(buffer_, 6),
                                           options_.response_timeout_ms);
    if (status != NB_OK) return ModbusError(status);

    if (be::get16(buffer_ + 2) != 0u) return ModbusError(NB_PROTOCOL_ERROR);
    const uint16_t length = be::get16(buffer_ + 4);
    if (length < 2u) return ModbusError(NB_FRAME_ERROR);
    if (length > sizeof(buffer_) - 6u) {
      return ModbusError(NB_BUFFER_TOO_SMALL);
    }

    status = transport_.readExactly(MutableBuffer(buffer_ + 6, length),
                                    options_.response_timeout_ms);
    if (status != NB_OK) return ModbusError(status);

    if (be::get16(buffer_) != transaction) return ModbusError(NB_PROTOCOL_ERROR);
    if (buffer_[6] != unit) return ModbusError(NB_PROTOCOL_ERROR);

    if (response_length) *response_length = static_cast<size_t>(length) - 1u;
    return ModbusError();
  }

  FullDuplexTransport& transport_;
  ModbusTcpOptions options_;
  ModbusStatistics statistics_;
  Status last_transport_error_;
  uint16_t next_transaction_;
  uint8_t buffer_[NIUSBUS_MODBUS_BUFFER];
};

}  // namespace niusbus

#endif  // NIUSBUS_MODBUS_MASTER_H
