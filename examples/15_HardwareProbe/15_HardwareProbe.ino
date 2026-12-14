/*
  15 - Hardware probe: finding faults at the register level

  The sketch to run when something does not work and you have run out of
  guesses. It does two things for whichever module you enable below:

    selfTest()  walks the bring-up chain and stops at the first step that
                fails, naming the register, the value it read, and the value
                it should have seen.

    probe()     dumps every register worth looking at, by its datasheet name,
                decoded where the bits mean something.

  Why both
    A self-test gives you a verdict: "stage SPI link, CANSTAT read 0x00,
    expected 0x80 - no answer from the chip". That is usually enough.

    A register dump gives you the evidence. When the verdict is "passed" and
    the module still misbehaves, the dump is what you compare against a
    known-good board, paste into a bug report, or hand to someone who has the
    datasheet open.

  Both are machine-readable on purpose. probe() takes a visitor rather than
  printing, so a sketch can capture the readings, hash them, or compare them
  against a stored snapshot instead of sending them to a serial port.

  Hardware
    Whichever module you are debugging, wired as in its own example. Set the
    PROBE_* define below to match, and the pin numbers under it.

  Serial commands
    t   run the self-test
    l   run the self-test including a loopback round trip (CAN only)
    d   dump every register
    r   repeat the dump every two seconds until you press another key
*/

#include <NiusBus.h>

using namespace niusbus;

// ---------------------------------------------------------------------------
// Pick the module you are debugging.
// ---------------------------------------------------------------------------
// Define one PROBE_* here or via compiler.cpp.extra_flags, e.g. -DPROBE_W5500.
// Run on an idle bench. Self-test temporarily writes CNF3 or RTR.
#if !defined(PROBE_MCP2515) && !defined(PROBE_MCP2518FD) && !defined(PROBE_W5500) && !defined(PROBE_ENC28J60) && !defined(PROBE_RS485)
#define PROBE_MCP2515
#endif
#if (defined(PROBE_MCP2515) + defined(PROBE_MCP2518FD) + defined(PROBE_W5500) + defined(PROBE_ENC28J60) + defined(PROBE_RS485)) != 1
#error "Select exactly one PROBE_* target"
#endif

#if defined(PROBE_MCP2515)
// Match the oscillator marking. The Waveshare Pico-CAN-B schematic shows
// Y1 = 16 MHz. This changes timing only. Verify the carrier pinout separately.
#ifndef NIUSBUS_EXAMPLE_CAN_CLOCK_HZ
#define NIUSBUS_EXAMPLE_CAN_CLOCK_HZ 8000000UL
#endif
static const uint32_t kCrystalHz = NIUSBUS_EXAMPLE_CAN_CLOCK_HZ;
Mcp2515 device(/*cs_pin=*/10, /*int_pin=*/2);
static const char kName[] = "MCP2515";

#elif defined(PROBE_MCP2518FD)
Mcp2518fd device(/*cs_pin=*/9, /*int_pin=*/3, /*stby_pin=*/4);
static const char kName[] = "MCP2518FD";

#elif defined(PROBE_W5500)
W5500 device(/*cs_pin=*/10, /*reset_pin=*/9);
static const char kName[] = "W5500";

#elif defined(PROBE_ENC28J60)
Enc28j60 device(/*cs_pin=*/10, /*reset_pin=*/9);
static const char kName[] = "ENC28J60";

#elif defined(PROBE_RS485)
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
Rs485 device(RS485_STREAM, kBaud, /*de_pin=*/3, /*re_pin=*/2);
static const char kName[] = "RS-485";
#endif

static bool repeating = false;
static uint32_t last_dump_ms = 0;

// ---------------------------------------------------------------------------
// The self-test: one verdict, with evidence.
// ---------------------------------------------------------------------------
static void runSelfTest(bool include_loopback) {
  SelfTestResult result;

#if defined(PROBE_MCP2515) || defined(PROBE_MCP2518FD)
  const Status status = device.selfTest(&result, include_loopback);
#else
  (void)include_loopback;
  const Status status = device.selfTest(&result);
#endif

  if (status != NB_OK) {
    // The self-test could not even run - almost always a null argument.
    Serial.print(F("selfTest() could not run: "));
    Serial.println(toString(status));
    return;
  }

  // printSelfTest renders the whole result, including the register evidence.
  printSelfTest(Serial, result);

  // Branching on the stage rather than the text is what lets a sketch react
  // instead of just reporting.
  if (!result.passed()) {
    switch (result.stage) {
      case PROBE_STAGE_WIRING:
        Serial.println(F("  -> a pin or adapter was never set up. This is a "
                         "bug in the sketch, not the hardware."));
        break;
      case PROBE_STAGE_SPI_LINK:
        Serial.println(F("  -> nothing is answering. Check CS first, then that "
                         "SO goes to MISO and SI to MOSI, then power."));
        break;
      case PROBE_STAGE_OSCILLATOR:
        Serial.println(F("  -> the chip answers but its clock is not running. "
                         "Check the crystal and its load capacitors."));
        break;
      case PROBE_STAGE_CONFIG:
        Serial.println(F("  -> check the register report and SPI wiring. "
                         "Reinitialize after a restoration failure."));
        break;
      case PROBE_STAGE_TIMING:
        Serial.println(F("  -> call begin() before probing, or the requested "
                         "bit rate is not reachable from this crystal."));
        break;
      case PROBE_STAGE_LOOPBACK:
        Serial.println(F("  -> the chip cannot talk to itself, so the fault is "
                         "on the board rather than out on the bus."));
        break;
      case PROBE_STAGE_LINK:
        Serial.println(F("  -> check SPI read status before diagnosing the cable."));
        break;
      default:
        break;
    }
  }
}

// ---------------------------------------------------------------------------
// The register dump.
//
// probe() hands each reading to a visitor. printRegisterProbe is the ready-made
// one; countRegisters below shows that a visitor can do anything at all.
// ---------------------------------------------------------------------------
struct ProbeSummary {
  uint8_t count;
  uint8_t suspicious;
};

static void summarise(const RegisterProbe& probe, void* context) {
  ProbeSummary* summary = static_cast<ProbeSummary*>(context);
  ++summary->count;

  // A decoded meaning in capitals is how the drivers flag something wrong.
  if (probe.meaning != 0 && probe.meaning[0] >= 'A' && probe.meaning[0] <= 'Z') {
    ++summary->suspicious;
  }
}

static void dumpRegisters() {
#if defined(PROBE_RS485)
  Serial.println(F("RS-485 has no registers to read; run the self-test instead."));
#else
  Serial.print(F("--- "));
  Serial.print(kName);
  Serial.println(F(" registers ---"));

  const Status status = device.probe(printRegisterProbe, &Serial);
  if (status != NB_OK) {
    Serial.print(F("the dump stopped early: "));
    Serial.println(toString(status));
    return;
  }

  // The same call again, with a visitor that counts rather than prints.
  ProbeSummary summary = {0, 0};
  device.probe(summarise, &summary);
  Serial.print(F("  "));
  Serial.print(summary.count);
  Serial.print(F(" registers read, "));
  Serial.print(summary.suspicious);
  Serial.println(F(" flagged as abnormal"));
#endif
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  Serial.print(F("NiusBus hardware probe - "));
  Serial.println(kName);
  Serial.println(F("Commands: t = self-test, l = self-test + loopback, "
                   "d = dump registers, r = repeat dump"));
  Serial.println();

#if defined(PROBE_MCP2515)
  // Probing works before begin(), and the self-test will say so - but the
  // timing stage cannot pass until the chip has been configured.
  const Status status = device.begin(/*crystal_hz=*/kCrystalHz,
                                     /*bitrate_bps=*/500000);
  Serial.print(F("begin() -> "));
  Serial.println(toString(status));

#elif defined(PROBE_MCP2518FD)
  const Status status = device.beginCanFd(/*crystal_hz=*/40000000,
                                          /*nominal_bps=*/500000,
                                          /*data_bps=*/2000000);
  Serial.print(F("begin() -> "));
  Serial.println(toString(status));

#elif defined(PROBE_W5500)
  const Status status = device.begin(localMac(0xA1, 0xB2, 0xC3, 0x01),
                                     Ipv4(192, 168, 1, 50),
                                     Ipv4(192, 168, 1, 1));
  Serial.print(F("begin() -> "));
  Serial.println(toString(status));

#elif defined(PROBE_ENC28J60)
  const Status status = device.begin(localMac(0xA1, 0xB2, 0xC3, 0x02));
  Serial.print(F("begin() -> "));
  Serial.println(toString(status));

#elif defined(PROBE_RS485)
  RS485_BEGIN();
  const Status status = device.begin();
  Serial.print(F("begin() -> "));
  Serial.println(toString(status));
#endif

  Serial.println();
  runSelfTest(false);
  Serial.println();
  dumpRegisters();
}

void loop() {
  while (Serial.available() > 0) {
    const char command = static_cast<char>(Serial.read());
    if (command == '\n' || command == '\r') continue;

    repeating = false;
    switch (command) {
      case 't': runSelfTest(false); break;
      case 'l': runSelfTest(true); break;
      case 'd': dumpRegisters(); break;
      case 'r':
        repeating = true;
        last_dump_ms = 0;
        Serial.println(F("repeating - press any other key to stop"));
        break;
      default: break;
    }
  }

  if (repeating && millis() - last_dump_ms >= 2000) {
    last_dump_ms = millis();
    Serial.println();
    dumpRegisters();
  }
}
