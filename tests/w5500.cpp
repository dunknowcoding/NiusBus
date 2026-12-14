// WIZ850io reset sequence and W5500 variable-length SPI frames.
#include "../src/niusbus/W5500.h"
#include <cassert>
#include <cstdio>
#include <cstring>
using namespace niusbus;

struct Chip {
  uint8_t reg[64] = {};
  uint32_t us = 0, low = 0, high = 0;
  bool selected = false, header = true, write = false, failHeader = false;
  uint8_t address = 0;
  unsigned reads = 0, writes = 0, failRead = 0, failWrite = 0, ignoreWrite = 0;
  unsigned frames = 0, payloads = 0;
  int badRegister = -1;

  Chip() {
    reg[0x39] = 4; reg[0x2E] = 1; reg[9] = 2;
    reg[0x19] = 7; reg[0x1A] = 0xD0;
  }
  W5500Bus bus() {
    W5500Bus b;
    b.spi.context = b.chip_select.context = b.clock.context = b.reset_pin.context = this;
    b.clock.millis = [](void* p) { return static_cast<Chip*>(p)->us / 1000u; };
    b.clock.micros = [](void* p) { return static_cast<Chip*>(p)->us; };
    b.clock.delayMicros = [](uint32_t d, void* p) { static_cast<Chip*>(p)->us += d; };
    b.reset_pin.write = [](bool level, void* p) {
      Chip& c = *static_cast<Chip*>(p);
      if (level) { c.high = c.us; assert(c.high - c.low >= 500); }
      else c.low = c.us;
    };
    b.chip_select.write = [](bool level, void* p) {
      Chip& c = *static_cast<Chip*>(p);
      assert(c.selected == level);
      c.selected = !level;
      c.header = true;
    };
    b.spi.transfer = [](const uint8_t* tx, uint8_t* rx, size_t n, void* p) {
      Chip& c = *static_cast<Chip*>(p);
      assert(c.selected);
      if (c.high) assert(c.us - c.high >= 50000);
      if (c.header) {
        ++c.frames;
        assert(tx && !rx && n == 3 && tx[0] == 0 && (tx[2] == 0 || tx[2] == 4));
        c.header = false;
        c.address = tx[1];
        c.write = tx[2] == 4;
        return !c.failHeader;
      }
      ++c.payloads;
      assert(c.address + n <= sizeof(c.reg));
      if (c.address == c.badRegister) return false;
      if (c.write) {
        assert(tx && !rx);
        if (c.address == 0x19) {
          assert(n == 2);
          if (++c.writes == c.failWrite) return false;
          if (c.writes == c.ignoreWrite) return true;
        }
        std::memcpy(c.reg + c.address, tx, n);
        if (c.address == 0 && tx[0] == 0x80) c.reg[0] = 0;
      } else {
        assert(!tx && rx);
        if (c.address == 0x19 && ++c.reads == c.failRead) return false;
        std::memcpy(rx, c.reg + c.address, n);
      }
      return true;
    };
    return b;
  }
};

static void test(Chip& c, Status expected, ProbeStage stage) {
  W5500Driver dev(c.bus());
  SelfTestResult result;
  assert(dev.selfTest(&result) == NB_OK);
  assert(result.status == expected && result.stage == stage);
  assert(!c.selected && c.frames == c.payloads);
  if (c.failWrite != 2 && c.ignoreWrite != 2)
    assert(c.reg[0x19] == 7 && c.reg[0x1A] == 0xD0);
}

int main() {
  Chip c;
  W5500Driver dev(c.bus());
  assert(dev.beginRaw(localMac(1,2,3,4)) == NB_OK);
  assert(c.high >= 500 && c.frames > 0 && !c.selected);
  test(c, NB_OK, PROBE_STAGE_COMPLETE);
  for (unsigned i = 1; i <= 3; ++i) {
    Chip d;
    d.failRead = i;
    test(d, NB_IO_ERROR, PROBE_STAGE_CONFIG);
    if (i == 1) assert(d.writes == 0);
  }
  for (unsigned i = 1; i <= 2; ++i) {
    Chip d, e;
    d.failWrite = i; e.ignoreWrite = i;
    test(d, NB_IO_ERROR, PROBE_STAGE_CONFIG);
    test(e, NB_IO_ERROR, PROBE_STAGE_CONFIG);
  }
  Chip mac, phy, down, wrong, idle;
  mac.badRegister = 9; phy.badRegister = 0x2E;
  down.reg[0x2E] = 0; wrong.reg[0x39] = 0xFF; idle.reg[9] = 0;
  test(mac, NB_IO_ERROR, PROBE_STAGE_CONFIG);
  test(phy, NB_IO_ERROR, PROBE_STAGE_LINK);
  test(down, NB_BUS_ERROR, PROBE_STAGE_LINK);
  test(wrong, NB_DEVICE_NOT_FOUND, PROBE_STAGE_SPI_LINK);
  test(idle, NB_NOT_READY, PROBE_STAGE_CONFIG);
  Chip broken;
  broken.failHeader = true;
  W5500Driver missing(broken.bus());
  uint8_t v = 0;
  assert(missing.readCommon(0x39, &v, 1) == NB_IO_ERROR);
  assert(missing.writeCommon(0x19, &v, 1) == NB_IO_ERROR);
  assert(broken.frames == 2 && !broken.selected && broken.payloads == 0);
  std::puts("W5500 reset, identity, restoration and fault checks passed");
  return 0;
}
