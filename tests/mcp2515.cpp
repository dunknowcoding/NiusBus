// Decode the register bytes independently of the solver. DS20001801J §§5.3-5.7.
#include "../src/niusbus/Mcp2515.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
using namespace niusbus;

static void check(uint32_t oscillator, uint32_t rate, uint8_t point) {
  Mcp2515Timing t;
  assert(solveMcp2515Timing(oscillator, rate, &t, point) == NB_OK);
  if (rate == 500000 && point == 75 && (oscillator == 8000000 || oscillator == 16000000)) {
    assert(t.actual_bps == rate && t.sample_point_pct == 75);
    assert(t.time_quanta == (oscillator == 8000000 ? 8 : 16));
  }
  const unsigned brp = (t.cnf1 & 63) + 1, sjw = (t.cnf1 >> 6) + 1;
  const unsigned prop = (t.cnf2 & 7) + 1, ps1 = ((t.cnf2 >> 3) & 7) + 1;
  const unsigned ps2 = (t.cnf3 & 7) + 1, tq = 1 + prop + ps1 + ps2;
  assert(t.cnf2 & 0x80);
  assert(ps2 >= 2 && ps2 > sjw && prop + ps1 >= ps2);
  assert(tq == t.time_quanta && (1 + prop + ps1) * 100 / tq == t.sample_point_pct);
  assert(oscillator / (2 * brp * tq) == t.actual_bps);
  const uint32_t target = 2 * brp * tq * rate;
  assert((oscillator > target ? oscillator - target : target - oscillator) <= target / 200);
}

// Command-level fake for reset, mode changes and timing register access.
struct Chip {
  uint8_t r[256] = {};
  unsigned count = 0, reads = 0, writes = 0, failRead = 0, failWrite = 0;
  bool failMode = false;
  Mcp2515Bus bus() {
    Mcp2515Bus b;
    b.clock.millis = b.clock.micros = [](void*) { return uint32_t(0); };
    b.clock.delayMicros = [](uint32_t, void*) {};
    b.chip_select.write = [](bool, void*) {};
    b.spi.context = this;
    b.spi.transfer = [](const uint8_t* tx, uint8_t* rx, size_t n, void* ctx) {
      Chip& c = *static_cast<Chip*>(ctx);
      ++c.count;
      if (n == 1 && tx[0] == 0xC0) { c.r[14] = 0x80; return true; }
      if (n == 4 && tx[0] == 5 && tx[1] == 15) {
        if (c.failMode && tx[3] == 0) return false;
        c.r[14] = tx[3] & 0xE0;
        return true;
      }
      assert(n == 3);
      if (tx[0] == 3) {
        if (tx[1] == 0x28 && ++c.reads == c.failRead) return false;
        rx[2] = c.r[tx[1]];
      } else {
        assert(tx[0] == 2);
        if (tx[1] == 0x28 && ++c.writes == c.failWrite) return false;
        c.r[tx[1]] = tx[2];
      }
      return true;
    };
    return b;
  }
};

static void probe(unsigned read, unsigned write, bool failMode) {
  Chip c;
  Mcp2515Driver dev(c.bus());
  assert(dev.begin(16000000, 500000) == NB_OK);
  assert(c.r[0x2A] == dev.timing().cnf1 && c.r[0x29] == dev.timing().cnf2);
  const uint8_t saved = c.r[0x28];
  assert(saved == dev.timing().cnf3 && saved == 3);
  c.reads = c.writes = 0;
  c.failRead = read;
  c.failWrite = write;
  c.failMode = failMode;
  SelfTestResult result;
  assert(dev.selfTest(&result) == NB_OK);
  if (read || write || failMode) assert(result.status == NB_IO_ERROR);
  else assert(result.passed());
  if (read == 1) assert(c.writes == 0);
  if (write != 2) assert(c.r[0x28] == saved);
  // Never resume normal operation with an unconfirmed timing register.
  assert(c.r[14] == ((write == 2 || read == 3 || failMode) ? 0x80 : 0));
}

int main() {
  for (uint32_t hz : {8000000u, 16000000u, 20000000u}) {
    for (uint32_t rate : {33333u, 125000u, 250000u, 500000u}) {
      for (uint8_t p = 50; p <= 90; ++p) check(hz, rate, p);
    }
  }
  check(16000000, 1000000, 75);
  check(20000000, 1000000, 75);
  check(40000000, 1000000, 75);  // conditional on the higher VDD range
  Mcp2515Timing t;
  assert(solveMcp2515Timing(8000000, 1000000, &t) == NB_UNSUPPORTED);
  assert(solveMcp2515Timing(16000000, 2000000, &t) == NB_UNSUPPORTED);
  assert(solveMcp2515Timing(16000000, 0, &t) == NB_INVALID_ARGUMENT);
  assert(solveMcp2515Timing(8000000, 500000, &t, 90) == NB_OK);
  assert(t.sample_point_pct == 75 && t.time_quanta == 8);
  Chip c;
  Mcp2515Driver dev(c.bus());
  assert(dev.begin(8000000, 1000000) == NB_UNSUPPORTED && c.count == 0);
  c.failWrite = 1;
  assert(dev.begin(16000000, 500000) == NB_IO_ERROR);
  assert(dev.timing().actual_bps == 0);
  assert(dev.begin(16000000, 500000) == NB_OK);
  assert(dev.reset() == NB_OK && dev.timing().actual_bps == 0);
  assert(dev.begin(8000000, 500000) == NB_OK);
  assert(c.r[0x2A] == 0 && c.r[0x29] == 0x8A && c.r[0x28] == 1);
  probe(0, 0, false);
  for (unsigned i = 1; i <= 3; ++i) probe(i, 0, false);
  for (unsigned i = 1; i <= 2; ++i) probe(0, i, false);
  probe(0, 0, true);
  std::puts("MCP2515 timing, mode and fault checks passed");
  return 0;
}
