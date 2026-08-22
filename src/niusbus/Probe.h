// niusbus/Probe.h - the debugging seam.
//
// When something does not work, a Status tells you a call failed and a bus
// error tells you roughly why. Neither tells you what the silicon actually
// contains, which is the thing you need when the fault is subtle, when the
// board is a clone that behaves differently, or when whoever is debugging is
// not in the room.
//
// Every driver here answers two questions in a machine-readable way:
//
//   probe(visitor, context)   what does every interesting register hold right
//                             now, by its datasheet name?
//   selfTest(&result)         walk the bring-up chain and stop at the first
//                             step that fails, naming the register, the value
//                             read, and the value expected.
//
// A self-test result is deliberately narrow: one stage, one register, one
// expected value, one plain-language cause. That is enough to act on without
// knowing the chip, and short enough to paste into a bug report.

#ifndef NIUSBUS_PROBE_H
#define NIUSBUS_PROBE_H

#include "Core.h"

#if defined(__AVR__)
#include <avr/pgmspace.h>
#endif

#if defined(ARDUINO)
#include <Arduino.h>
#endif

namespace niusbus {

// --- Probe text --------------------------------------------------------------
//
// Register names and explanations are constants that exist only to be read by
// a human, and there can be a hundred of them. On an AVR an ordinary string
// literal is copied into RAM at startup, which would make the debugging layer
// cost more memory than the driver it debugs - on the very board most likely
// to need it. NB_TEXT keeps them in flash.
//
// Every `const char*` in this file is therefore a probe string, and has to be
// read through probeCharAt(), probePrintText() or probeCopyText() rather than
// dereferenced. On every architecture except AVR they are ordinary pointers
// and the helpers compile away to nothing.

#if defined(__AVR__)
#define NB_TEXT(literal) (reinterpret_cast<const char*>(PSTR(literal)))
inline char probeCharAt(const char* text, size_t index) {
  return static_cast<char>(pgm_read_byte(text + index));
}
#else
#define NB_TEXT(literal) (literal)
inline char probeCharAt(const char* text, size_t index) { return text[index]; }
#endif

inline size_t probeTextLength(const char* text) {
  if (text == 0) return 0;
  size_t length = 0;
  while (probeCharAt(text, length) != '\0') ++length;
  return length;
}

// Copies a probe string into RAM, always NUL-terminating.
inline size_t probeCopyText(const char* text, char* buffer, size_t capacity) {
  if (buffer == 0 || capacity == 0) return 0;
  if (text == 0) { buffer[0] = '\0'; return 0; }
  size_t written = 0;
  while (written + 1u < capacity) {
    const char value = probeCharAt(text, written);
    if (value == '\0') break;
    buffer[written++] = value;
  }
  buffer[written] = '\0';
  return written;
}

// --- Register readings -------------------------------------------------------

// One register, as the datasheet names it.
struct RegisterProbe {
  const char* name;      // exactly as printed in the datasheet, e.g. "CANSTAT"
  uint16_t address;
  uint32_t value;
  uint8_t width_bytes;   // 1, 2 or 4
  const char* meaning;   // decoded, when the bits are worth spelling out

  RegisterProbe()
      : name(0), address(0), value(0), width_bytes(1), meaning(0) {}

  RegisterProbe(const char* register_name, uint16_t register_address,
                uint32_t register_value, uint8_t width,
                const char* decoded = 0)
      : name(register_name), address(register_address), value(register_value),
        width_bytes(width), meaning(decoded) {}
};

// Called once per register by probe(). Returning is the only contract; the
// visitor owns whatever it does with the reading - print it, hash it, compare
// it against a known-good capture.
typedef void (*ProbeVisitor)(const RegisterProbe& probe, void* context);

// --- Self-test ---------------------------------------------------------------

// How far the bring-up chain got, so a caller can branch on the stage rather
// than parse the text.
enum ProbeStage : uint8_t {
  PROBE_STAGE_NONE,
  PROBE_STAGE_WIRING,      // the adapter structs themselves are incomplete
  PROBE_STAGE_SPI_LINK,    // the chip does not answer its identity register
  PROBE_STAGE_RESET,       // it answers but will not reset
  PROBE_STAGE_OSCILLATOR,  // the clock is not running or the PLL will not lock
  PROBE_STAGE_CONFIG,      // a configuration register did not hold its value
  PROBE_STAGE_TIMING,      // the requested bit rate is not reachable
  PROBE_STAGE_LOOPBACK,    // the chip cannot talk to itself
  PROBE_STAGE_LINK,        // no carrier, no bus partner, no line activity
  PROBE_STAGE_COMPLETE     // everything passed
};

inline const char* toString(ProbeStage stage) {
  switch (stage) {
    case PROBE_STAGE_NONE:       return "not started";
    case PROBE_STAGE_WIRING:     return "wiring";
    case PROBE_STAGE_SPI_LINK:   return "SPI link";
    case PROBE_STAGE_RESET:      return "reset";
    case PROBE_STAGE_OSCILLATOR: return "oscillator";
    case PROBE_STAGE_CONFIG:     return "configuration";
    case PROBE_STAGE_TIMING:     return "bit timing";
    case PROBE_STAGE_LOOPBACK:   return "loopback";
    case PROBE_STAGE_LINK:       return "link";
    case PROBE_STAGE_COMPLETE:   return "complete";
  }
  return "unknown";
}

// The outcome of a self-test: where it stopped and what the evidence was.
//
// On failure every field is filled in, so the report reads as a single
// sentence: "stage SPI link: CANSTAT at 0x0E read 0x00, expected 0x80 - the
// chip is not answering; check CS and that SO goes to MISO."
struct SelfTestResult {
  ProbeStage stage;         // the last stage attempted
  Status status;            // NB_OK when every stage passed
  const char* detail;       // what went wrong, in plain language
  const char* register_name;// the register that shows it, or null
  uint16_t register_address;
  uint32_t observed;
  uint32_t expected;
  bool has_register;        // false when the failure is not register-based

  SelfTestResult()
      : stage(PROBE_STAGE_NONE), status(NB_OK), detail(0), register_name(0),
        register_address(0), observed(0), expected(0), has_register(false) {}

  bool passed() const { return status == NB_OK; }

  // Records a failure with register evidence.
  void fail(ProbeStage failed_stage, Status failure, const char* why,
            const char* name, uint16_t address, uint32_t seen,
            uint32_t wanted) {
    stage = failed_stage;
    status = failure;
    detail = why;
    register_name = name;
    register_address = address;
    observed = seen;
    expected = wanted;
    has_register = true;
  }

  // Records a failure that no single register explains.
  void fail(ProbeStage failed_stage, Status failure, const char* why) {
    stage = failed_stage;
    status = failure;
    detail = why;
    register_name = 0;
    register_address = 0;
    observed = 0;
    expected = 0;
    has_register = false;
  }

  void pass() {
    stage = PROBE_STAGE_COMPLETE;
    status = NB_OK;
    detail = NB_TEXT("all stages passed");
    has_register = false;
  }
};

#if defined(ARDUINO)

// --- Printing ----------------------------------------------------------------

// Prints a probe string without copying it into RAM first.
inline void probePrintText(Print& out, const char* text) {
  if (text == 0) return;
  for (size_t i = 0;; ++i) {
    const char value = probeCharAt(text, i);
    if (value == '\0') break;
    out.write(value);
  }
}

// A ready-made visitor that prints each reading as
//   NAME       @0x0E = 0x80  (configuration mode)
// Pass a Print* as the context:  driver.probe(printRegisterProbe, &Serial);
inline void printRegisterProbe(const RegisterProbe& probe, void* context) {
  Print* out = static_cast<Print*>(context);
  if (out == 0) return;

  // name and meaning live in flash on AVR, so they have to be read a byte
  // at a time. Handing them to Print as ordinary pointers makes it walk
  // SRAM from the same numeric address and emit a few hundred characters of
  // rubbish - which is exactly what it did until a real Uno printed it.
  out->print(F("  "));
  probePrintText(*out, probe.name);
  for (size_t pad = probeTextLength(probe.name); pad < 14u; ++pad) {
    out->print(' ');
  }

  out->print(F(" @0x"));
  if (probe.address < 0x1000u) out->print('0');
  if (probe.address < 0x0100u) out->print('0');
  if (probe.address < 0x0010u) out->print('0');
  out->print(probe.address, HEX);

  out->print(F(" = 0x"));
  for (uint8_t digit = probe.width_bytes * 2u; digit > 1u; --digit) {
    const uint32_t limit = 1ul << ((digit - 1u) * 4u);
    if (probe.value < limit) out->print('0');
  }
  out->print(probe.value, HEX);

  if (probe.meaning != 0 && probeCharAt(probe.meaning, 0) != '\0') {
    out->print(F("  ("));
    probePrintText(*out, probe.meaning);
    out->print(')');
  }
  out->println();
}

// Prints a self-test result as a short block.
inline void printSelfTest(Print& out, const SelfTestResult& result) {
  out.print(F("self-test: "));
  if (result.passed()) {
    out.println(F("PASS"));
    return;
  }

  out.print(F("FAIL at stage '"));
  out.print(toString(result.stage));
  out.print(F("' - "));
  out.println(toString(result.status));

  out.print(F("  cause: "));
  probePrintText(out, result.detail);
  out.println();

  if (result.has_register && result.register_name != 0) {
    out.print(F("  "));
    probePrintText(out, result.register_name);
    out.print(F(" @0x"));
    out.print(result.register_address, HEX);
    out.print(F(" read 0x"));
    out.print(result.observed, HEX);
    out.print(F(", expected 0x"));
    out.println(result.expected, HEX);
  }
}

#endif  // ARDUINO

}  // namespace niusbus

#endif  // NIUSBUS_PROBE_H
