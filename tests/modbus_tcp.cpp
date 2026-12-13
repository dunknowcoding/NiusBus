// c++ -std=c++11 -Wall -Wextra -Werror tests/modbus_tcp.cpp -o /tmp/nb && /tmp/nb
#include "../src/niusbus/ModbusMaster.h"
#include <cassert>
#include <vector>
using namespace niusbus;
using Bytes = std::vector<uint8_t>;

struct Link : FullDuplexTransport {
  Bytes response;
  std::vector<Bytes> writes;
  bool staleFirst = false, header = true;
  bool connected() const override { return true; }
  Status write(ConstBuffer b) override {
    writes.emplace_back(b.data, b.data + b.size);
    return NB_OK;
  }
  Status readSome(MutableBuffer, size_t*) override { return NB_NO_DATA; }
  Status readExactly(MutableBuffer b, uint32_t) override {
    const bool stale = staleFirst && writes.size() == 1;
    if (header) {
      assert(b.size == 6);
      be::put16(b.data, stale ? 0 : be::get16(writes.back().data()));
      be::put16(b.data + 2, 0);
      be::put16(b.data + 4, 1 + response.size());
      header = false;
    } else {
      assert(b.size == 1 + response.size());
      header = true;
      b.data[0] = 1;
      for (size_t i = 0; i < response.size(); ++i)
        b.data[1 + i] = stale ? 0x55 : response[i];
    }
    return NB_OK;
  }
};

int main() {
  Link link;
  ModbusTcpClient client(link);
  client.options().retries = 1;
  link.staleFirst = true;
  link.response = {6, 0, 42, 0x12, 0x34};
  assert(client.writeRegister(1, 42, 0x1234).ok());
  assert(link.writes.size() == 2);
  auto first = link.writes[0];
  assert(be::get16(first.data()) != be::get16(link.writes[1].data()));
  be::put16(first.data(), be::get16(link.writes[1].data()));
  assert(first == link.writes[1]);

  uint8_t bits[] = {0xaa, 0xbb};
  link.response = {1, 1, 0x12};
  assert(client.readCoils(1, 0, 9, bits).status == NB_FRAME_ERROR);
  assert(bits[0] == 0xaa && bits[1] == 0xbb);
  link.response = {1, 1, 0x12, 1};
  assert(client.readCoils(1, 0, 9, bits).status == NB_FRAME_ERROR);
  assert(bits[0] == 0xaa && bits[1] == 0xbb);
  client.options().retries = 255;
  link.response = {1, 2, 0x12, 1};
  assert(client.readCoils(1, 0, 9, bits).ok());
  assert(bits[0] == 0x12 && bits[1] == 1);
  link.response = {0x81, 2};
  assert(client.readCoils(1, 0, 9, bits).exception == MODBUS_ILLEGAL_DATA_ADDRESS);
  const size_t sent = link.writes.size();
  link.response.resize(56);
  assert(client.readCoils(1, 0, 441, bits).status == NB_BUFFER_TOO_SMALL);
  assert(client.readCoils(1, 0, 65535, bits).status == NB_BUFFER_TOO_SMALL);
  uint16_t value = 0;
  assert(client.readHoldingRegisters(1, 0, 32769, &value).status == NB_BUFFER_TOO_SMALL);
  assert(link.writes.size() == sent);
  link.response = {3, 2, 0, 1, 0};
  assert(client.readHoldingRegisters(1, 0, 1, &value).status == NB_FRAME_ERROR);
  assert(value == 0);
}
