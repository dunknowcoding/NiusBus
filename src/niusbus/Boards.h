// niusbus/Boards.h - one-line Arduino objects for each supported module.
//
// The driver classes take adapter structs so they can run anywhere. That is the
// right shape for a library and the wrong shape for a first sketch, so each one
// gets a wrapper here that owns its SPI port, its pins and its clock:
//
//   niusbus::Mcp2515 can(/*CS=*/10, /*INT=*/2);
//   can.begin(/*crystal_hz=*/8000000, /*bitrate_bps=*/500000);
//
// Every wrapper exposes driver() for the full register-level API, so reaching
// for the advanced layer never means rebuilding the object.

#ifndef NIUSBUS_BOARDS_H
#define NIUSBUS_BOARDS_H

#if defined(ARDUINO)

#include "Platform.h"

#include "Enc28j60.h"
#include "Mcp2515.h"
#include "Mcp2518fd.h"
#include "Twai.h"
#include "Modbus.h"
#include "ModbusMaster.h"
#include "Rs485.h"
#include "SerialTransport.h"
#include "W5500.h"
#include "SerialBridge.h"

namespace niusbus {

// Pin number meaning "this board does not have that pin wired".
static const uint8_t NB_NO_PIN = 0xFF;

#if defined(ARDUINO_ARCH_ESP32)

// --- ESP32 on-chip TWAI -----------------------------------------------------
//
// An ESP32 already contains the CAN controller. It still needs a physical
// transceiver between the TX/RX pins and CANH/CANL.
class Esp32Twai {
 public:
  Esp32Twai(int tx_pin, int rx_pin, uint8_t tx_queue_length = 5,
            uint8_t rx_queue_length = 5)
      : driver_(tx_pin, rx_pin, tx_queue_length, rx_queue_length) {}

  Status begin(uint32_t bitrate_bps, CanMode mode = CAN_NORMAL) {
    return driver_.begin(bitrate_bps, mode);
  }
  Status end() { return driver_.end(); }
  Status setMode(CanMode mode) { return driver_.setMode(mode); }
  Status send(const CanFrame& frame) { return driver_.send(frame); }
  Status sendAndWait(const CanFrame& frame, uint32_t timeout_ms = 50) {
    return driver_.sendAndWait(frame, timeout_ms);
  }
  Status receive(CanFrame* frame) { return driver_.receive(frame); }
  bool available() { return driver_.available(); }
  Status setFilter(uint8_t index, uint32_t id, uint32_t mask, bool extended) {
    return driver_.setFilter(index, id, mask, extended);
  }
  Status acceptOnly(uint32_t id, bool extended = false) {
    return driver_.acceptOnly(id, extended);
  }
  Status acceptAll() { return driver_.acceptAll(); }
  Status errorCounters(CanErrorCounters* out) {
    return driver_.errorCounters(out);
  }
  Status diagnostics(CanDiagnostics* out) { return driver_.diagnostics(out); }
  Status clearDiagnostics() { return driver_.clearDiagnostics(); }
  Status abortPendingTransmissions() {
    return driver_.abortPendingTransmissions();
  }
  Status recoverBusOff(uint32_t timeout_ms = 1000) {
    return driver_.recoverBusOff(timeout_ms);
  }
  Esp32TwaiDriver& driver() { return driver_; }

 private:
  Esp32TwaiDriver driver_;
};

#endif  // ARDUINO_ARCH_ESP32

// --- MCP2515 CAN ------------------------------------------------------------
//
// HW-184 and every other MCP2515 breakout.
//   VCC  -> 5 V   (3.3 V boards exist; check the regulator)
//   GND  -> GND
//   CS   -> the cs_pin you pass here
//   SO   -> MISO
//   SI   -> MOSI
//   SCK  -> SCK
//   INT  -> the int_pin you pass here, or leave it unconnected

class Mcp2515 {
 public:
  //   cs_pin   the pin wired to the module's CS
  //   int_pin  the pin wired to INT, or NB_NO_PIN if you left it unconnected
  //   spi      which SPI bus, for boards that have more than one
  //   spi_hz   SPI clock; the MCP2515 is rated to 10 MHz
  Mcp2515(uint8_t cs_pin, uint8_t int_pin = NB_NO_PIN, SPIClass* spi = &SPI,
          uint32_t spi_hz = 8000000ul)
      : spi_port_(spi, spi_hz), driver_(makeBus(spi_port_, cs_pin, int_pin)) {}

  // Starts SPI and the controller.
  //   crystal_hz   the number printed on the metal can: 8000000 or 16000000
  //   bitrate_bps  500000, 250000, 125000, 1000000, ...
  //
  //   can.begin(8000000, 500000);
  Status begin(uint32_t crystal_hz, uint32_t bitrate_bps) {
    spi_port_.spi->begin();
    return driver_.begin(crystal_hz, bitrate_bps);
  }

  //   mode  CAN_NORMAL, CAN_LISTEN_ONLY or CAN_LOOPBACK
  Status begin(uint32_t crystal_hz, uint32_t bitrate_bps, CanMode mode) {
    spi_port_.spi->begin();
    return driver_.begin(crystal_hz, bitrate_bps, mode);
  }

  // The MCP2515 has no CAN FD, so this always returns NB_UNSUPPORTED. It is
  // here so the same sketch compiles against either controller.
  Status beginCanFd(uint32_t crystal_hz, uint32_t nominal_bps, uint32_t data_bps) {
    return driver_.beginCanFd(crystal_hz, nominal_bps, data_bps);
  }

  Status begin(const Mcp2515Config& config) {
    spi_port_.spi->begin();
    return driver_.begin(config);
  }

  Status send(const CanFrame& frame) { return driver_.send(frame); }
  Status sendAndWait(const CanFrame& frame, uint32_t timeout_ms = 50) {
    return driver_.sendAndWait(frame, timeout_ms);
  }
  Status receive(CanFrame* frame) { return driver_.receive(frame); }
  bool available() { return driver_.available(); }
  Status setMode(CanMode mode) { return driver_.setMode(mode); }
  Status setFilter(uint8_t index, uint32_t id, uint32_t mask, bool extended) {
    return driver_.setFilter(index, id, mask, extended);
  }
  Status acceptOnly(uint32_t id, bool extended) {
    return driver_.acceptOnly(id, extended);
  }
  Status acceptAll() { return driver_.acceptAll(); }
  Status errorCounters(CanErrorCounters* counters) {
    return driver_.errorCounters(counters);
  }
  // Running totals since begin() or the last clearDiagnostics(): frames sent
  // and received, receive overflows, abandoned transmissions, and the last
  // fault the bus reported.
  Status diagnostics(CanDiagnostics* out) { return driver_.diagnostics(out); }
  Status clearDiagnostics() { return driver_.clearDiagnostics(); }
  Status abortPendingTransmissions() {
    return driver_.abortPendingTransmissions();
  }

  // Dumps every register by its datasheet name.
  //   can.probe(printRegisterProbe, &Serial);
  Status probe(ProbeVisitor visit, void* context) const {
    return driver_.probe(visit, context);
  }

  // Walks the bring-up chain and stops at the first fault, naming the register
  // and the value it should have held. Pass true to include a loopback round
  // trip, which needs no bus but does change modes briefly.
  Status selfTest(SelfTestResult* out, bool include_loopback = false) {
    return driver_.selfTest(out, include_loopback);
  }

  Mcp2515Driver& driver() { return driver_; }

 private:
  static Mcp2515Bus makeBus(platform::SpiPort& port, uint8_t cs_pin,
                            uint8_t int_pin) {
    Mcp2515Bus bus;
    bus.spi = platform::spiBus(port);
    bus.chip_select = platform::outputPin(cs_pin, true);
    if (int_pin != NB_NO_PIN) bus.interrupt_pin = platform::inputPin(int_pin, true);
    bus.clock = platform::arduinoClock();
    return bus;
  }

  platform::SpiPort spi_port_;
  Mcp2515Driver driver_;
};

// --- MCP2518FD CAN FD -------------------------------------------------------
//
// MCP2518FD / MCP2517FD boards. STBY, when the board brings it out, must be LOW
// for the transceiver to drive the bus - pass stby_pin and this class holds it
// there for you.

class Mcp2518fd {
 public:
  //   cs_pin    the pin wired to the module's CS
  //   int_pin   the pin wired to INT, or NB_NO_PIN
  //   stby_pin  the pin wired to STBY. Held LOW for you, which the transceiver
  //             needs in order to drive the bus at all. NB_NO_PIN if the board
  //             ties it down itself.
  //   spi       which SPI bus
  //   spi_hz    SPI clock; the MCP2518FD is rated to 20 MHz
  Mcp2518fd(uint8_t cs_pin, uint8_t int_pin = NB_NO_PIN, uint8_t stby_pin = NB_NO_PIN,
            SPIClass* spi = &SPI, uint32_t spi_hz = 10000000ul)
      : spi_port_(spi, spi_hz), driver_(makeBus(spi_port_, cs_pin, int_pin)) {
    if (stby_pin != NB_NO_PIN) {
      transceiver_ = CanTransceiver(platform::outputPin(stby_pin, false),
                                    XCVR_STANDBY_HIGH);
    }
  }

  Status begin(const Mcp2518fdConfig& config) {
    spi_port_.spi->begin();
    transceiver_.normal();
    return driver_.begin(config);
  }

  // Classic CAN 2.0 - the drop-in MCP2515 replacement case.
  //   crystal_hz   the number printed on the can: 40000000, 20000000 or 4000000
  //   bitrate_bps  500000, 250000, 125000, 1000000, ...
  //
  //   can.begin(40000000, 500000);
  Status begin(uint32_t crystal_hz, uint32_t bitrate_bps) {
    spi_port_.spi->begin();
    transceiver_.normal();
    return driver_.begin(crystal_hz, bitrate_bps);
  }

  //   mode  CAN_NORMAL, CAN_LISTEN_ONLY or CAN_LOOPBACK
  Status begin(uint32_t crystal_hz, uint32_t bitrate_bps, CanMode mode) {
    spi_port_.spi->begin();
    transceiver_.normal();
    return driver_.begin(crystal_hz, bitrate_bps, mode);
  }

  // Real CAN FD.
  //   nominal_bps  the rate every node arbitrates at, typically 500000
  //   data_bps     the faster payload rate, typically 2000000
  //
  //   can.beginCanFd(40000000, 500000, 2000000);
  Status beginCanFd(uint32_t crystal_hz, uint32_t nominal_bps, uint32_t data_bps) {
    spi_port_.spi->begin();
    transceiver_.normal();
    return driver_.beginCanFd(crystal_hz, nominal_bps, data_bps);
  }

  Status send(const CanFdFrame& frame) { return driver_.send(frame); }
  Status send(const CanFrame& frame) { return driver_.send(frame); }
  Status sendAndWait(const CanFrame& frame, uint32_t timeout_ms = 50) {
    return driver_.sendAndWait(frame, timeout_ms);
  }
  Status sendAndWait(const CanFdFrame& frame, uint32_t timeout_ms = 50) {
    return driver_.sendAndWait(frame, timeout_ms);
  }
  Status receive(CanFdFrame* frame) { return driver_.receive(frame); }
  Status receive(CanFrame* frame) { return driver_.receive(frame); }
  bool available() { return driver_.available(); }
  Status setMode(CanMode mode) { return driver_.setMode(mode); }
  Status setFilter(uint8_t index, uint32_t id, uint32_t mask, bool extended) {
    return driver_.setFilter(index, id, mask, extended);
  }
  Status acceptOnly(uint32_t id, bool extended) {
    return driver_.acceptOnly(id, extended);
  }
  Status acceptAll() { return driver_.acceptAll(); }
  Status errorCounters(CanErrorCounters* counters) {
    return driver_.errorCounters(counters);
  }
  // Running totals since begin() or the last clearDiagnostics(): frames sent
  // and received, receive overflows, abandoned transmissions, and the last
  // fault the bus reported.
  Status diagnostics(CanDiagnostics* out) { return driver_.diagnostics(out); }
  Status clearDiagnostics() { return driver_.clearDiagnostics(); }
  Status abortPendingTransmissions() {
    return driver_.abortPendingTransmissions();
  }

  Status probe(ProbeVisitor visit, void* context) const {
    return driver_.probe(visit, context);
  }

  Status selfTest(SelfTestResult* out, bool include_loopback = false) {
    return driver_.selfTest(out, include_loopback);
  }

  Mcp2518fdDriver& driver() { return driver_; }
  CanTransceiver& transceiver() { return transceiver_; }

 private:
  static Mcp2518fdBus makeBus(platform::SpiPort& port, uint8_t cs_pin,
                              uint8_t int_pin) {
    Mcp2518fdBus bus;
    bus.spi = platform::spiBus(port);
    bus.chip_select = platform::outputPin(cs_pin, true);
    if (int_pin != NB_NO_PIN) bus.interrupt_pin = platform::inputPin(int_pin, true);
    bus.clock = platform::arduinoClock();
    return bus;
  }

  platform::SpiPort spi_port_;
  Mcp2518fdDriver driver_;
  CanTransceiver transceiver_;
};

// --- RS-485 -----------------------------------------------------------------
//
// Call Serial1.begin(baud) (or SoftwareSerial) yourself first, then hand the
// stream and the same baud rate to one of these. The baud rate is what lets the
// driver compute the turnaround and end-of-frame timings.

class Rs485 {
 public:
  // MAX485 breakout with DE and RE on two pins.
  //   stream   the UART, already opened with begin(baud)
  //   baud     the same baud rate again, so the driver can work out the line
  //            turnaround and the end-of-frame gap
  //   de_pin   the pin wired to DE (driver enable, active HIGH)
  //   re_pin   the pin wired to RE (receiver enable, active LOW)
  Rs485(Stream& stream, uint32_t baud, uint8_t de_pin, uint8_t re_pin)
      : driver_(rs485SeparateEnables(platform::serialPort(stream, baud),
                                             platform::outputPin(de_pin, false),
                                             platform::outputPin(re_pin, false))) {}

  // The same breakout with RE jumpered to DE, driven from one pin.
  //   de_re_pin  HIGH transmits, LOW listens
  Rs485(Stream& stream, uint32_t baud, uint8_t de_re_pin)
      : driver_(rs485SharedEnable(platform::serialPort(stream, baud),
                                          platform::outputPin(de_re_pin, false))) {}

  // XY-017 and other automatic-direction boards: no control pin at all.
  Rs485(Stream& stream, uint32_t baud)
      : driver_(rs485AutoDirection(platform::serialPort(stream, baud))) {}

  Status begin() { return driver_.begin(); }

  Status transmit(const uint8_t* data, size_t length) {
    return driver_.transmit(ConstBuffer(data, length));
  }

  Status receive(uint8_t* data, size_t capacity, size_t* bytes_read,
                 uint32_t timeout_ms = 500) {
    return driver_.receive(MutableBuffer(data, capacity), bytes_read, timeout_ms);
  }

  void drain() { driver_.drain(); }

  // Checks the wiring description and watches the line for a stuck driver.
  Status selfTest(SelfTestResult* out, uint32_t listen_ms = 100) {
    return driver_.selfTest(out, listen_ms);
  }

  Rs485Driver& driver() { return driver_; }

 private:
  Rs485Driver driver_;
};

// --- Plain serial / RS-232 --------------------------------------------------
//
// For Modbus RTU over a UART with no transceiver at all: an FT232R or CH340
// on the bench, a MAX3232 and a DB9, or two MCUs wired TX to RX. See
// SerialTransport.h for why RS-232 gets no driver of its own.

class SerialLink {
 public:
  //   stream  the UART, already opened with begin(baud)
  //   baud    the same baud rate again, so the inter-frame gap can be derived
  //   echoes  true only if the link feeds your own bytes back - a bench
  //           loopback with TX shorted to RX, for instance
  //
  //   Serial1.begin(9600);
  //   SerialLink rtu_link(Serial1, 9600);   // not "link": unistd.h owns that
  //                                         // name on the ESP32 cores
  SerialLink(Stream& stream, uint32_t baud, bool echoes = false)
      : transport_(platform::serialPort(stream, baud), echoes) {}

  Status begin() { return transport_.begin(); }

  Status transmit(const uint8_t* data, size_t length) {
    return transport_.transmit(ConstBuffer(data, length));
  }

  Status receive(uint8_t* data, size_t capacity, size_t* bytes_read,
                 uint32_t timeout_ms = 500) {
    return transport_.receive(MutableBuffer(data, capacity), bytes_read,
                              timeout_ms);
  }

  void drain() { transport_.drain(); }

  Status selfTest(SelfTestResult* out, uint32_t listen_ms = 100) {
    return transport_.selfTest(out, listen_ms);
  }

  // What ModbusRtuMaster takes.
  //
  //   ModbusRtuMaster modbus(rtu_link.transport());
  SerialTransport& transport() { return transport_; }

 private:
  SerialTransport transport_;
};

// --- W5500 Ethernet ---------------------------------------------------------

class W5500 {
 public:
  //   cs_pin     the pin wired to the module's SCS
  //   reset_pin  the pin wired to RST (active LOW), or NB_NO_PIN
  //   int_pin    the pin wired to INT (active LOW), or NB_NO_PIN
  //   spi        which SPI bus
  //   spi_hz     SPI clock; the W5500 is rated far higher, but 14 MHz is as
  //              fast as jumper wires reliably manage
  W5500(uint8_t cs_pin, uint8_t reset_pin = NB_NO_PIN, uint8_t int_pin = NB_NO_PIN,
        SPIClass* spi = &SPI, uint32_t spi_hz = 14000000ul)
      : spi_port_(spi, spi_hz),
        driver_(makeBus(spi_port_, cs_pin, reset_pin, int_pin)) {}

  Status begin(const NetworkConfig& config) {
    spi_port_.spi->begin();
    return driver_.begin(config);
  }

  Status begin(const MacAddress& mac, const Ipv4& ip, const Ipv4& gateway,
               const Ipv4& subnet = Ipv4(255, 255, 255, 0)) {
    return begin(staticNetwork(mac, ip, gateway, subnet));
  }

  // Full DHCP exchange. Takes a second or two on a normal home router.
  //   mac         a unique address; localMac() invents a safe one
  //   lease       filled in with the address, netmask, gateway and DNS
  //   timeout_ms  the whole exchange, not one message
  Status beginDhcp(const MacAddress& mac, DhcpLease* lease,
                   uint32_t timeout_ms = 15000) {
    spi_port_.spi->begin();
    return driver_.beginDhcp(mac, lease, timeout_ms);
  }

  bool linkUp() const { return driver_.linkUp(); }
  Status localIp(Ipv4* ip) const { return driver_.localIp(ip); }

  Status diagnostics(EthDiagnostics* out) { return driver_.diagnostics(out); }

  // Dumps the common registers and, for `socket`, that socket's block too.
  Status probe(ProbeVisitor visit, void* context, uint8_t socket = 0xFF) const {
    return driver_.probe(visit, context, socket);
  }

  Status selfTest(SelfTestResult* out) { return driver_.selfTest(out); }

  // Hands out one of the chip's eight sockets as a transport.
  W5500Socket socket(uint8_t index) { return W5500Socket(driver_, index); }

  W5500Driver& driver() { return driver_; }

 private:
  static W5500Bus makeBus(platform::SpiPort& port, uint8_t cs_pin,
                          uint8_t reset_pin, uint8_t int_pin) {
    W5500Bus bus;
    bus.spi = platform::spiBus(port);
    bus.chip_select = platform::outputPin(cs_pin, true);
    if (reset_pin != NB_NO_PIN) bus.reset_pin = platform::outputPin(reset_pin, true);
    if (int_pin != NB_NO_PIN) bus.interrupt_pin = platform::inputPin(int_pin, true);
    bus.clock = platform::arduinoClock();
    return bus;
  }

  platform::SpiPort spi_port_;
  W5500Driver driver_;
};

// --- ENC28J60 Ethernet ------------------------------------------------------

class Enc28j60 {
 public:
  //   cs_pin     the pin wired to the module's CS
  //   reset_pin  the pin wired to RST (active LOW), or NB_NO_PIN
  //   int_pin    the pin wired to INT (active LOW), or NB_NO_PIN
  //   spi        which SPI bus
  //   spi_hz     SPI clock; the ENC28J60 is rated to 20 MHz
  Enc28j60(uint8_t cs_pin, uint8_t reset_pin = NB_NO_PIN, uint8_t int_pin = NB_NO_PIN,
           SPIClass* spi = &SPI, uint32_t spi_hz = 8000000ul)
      : spi_port_(spi, spi_hz),
        driver_(makeBus(spi_port_, cs_pin, reset_pin, int_pin)) {}

  // begin(mac, filter, full_duplex)
  //   mac          this board's hardware address; localMac() invents one
  //   filter       what the hardware lets through before the MCU sees it
  //   full_duplex  the ENC28J60 cannot auto-negotiate, so this has to match
  //                whatever the switch decided. Switches default to half
  //                duplex against a 10BASE-T-only partner, so leave it false
  //                unless you have forced the port the other way.
  Status begin(const MacAddress& mac,
               const Enc28j60Filter& filter = Enc28j60Filter(),
               bool full_duplex = false) {
    spi_port_.spi->begin();
    return driver_.begin(mac, filter, full_duplex);
  }

  bool linkUp() const { return driver_.linkUp(); }
  bool available() const { return driver_.available(); }

  Status diagnostics(EthDiagnostics* out) { return driver_.diagnostics(out); }

  Status probe(ProbeVisitor visit, void* context) const {
    return driver_.probe(visit, context);
  }

  Status selfTest(SelfTestResult* out) { return driver_.selfTest(out); }

  Status sendFrame(const uint8_t* frame, size_t length) {
    return driver_.sendFrame(ConstBuffer(frame, length));
  }

  Status receiveFrame(uint8_t* buffer, size_t capacity, size_t* length) {
    return driver_.receiveFrame(MutableBuffer(buffer, capacity), length);
  }

  Enc28j60Driver& driver() { return driver_; }

 private:
  static Enc28j60Bus makeBus(platform::SpiPort& port, uint8_t cs_pin,
                             uint8_t reset_pin, uint8_t int_pin) {
    Enc28j60Bus bus;
    bus.spi = platform::spiBus(port);
    bus.chip_select = platform::outputPin(cs_pin, true);
    if (reset_pin != NB_NO_PIN) bus.reset_pin = platform::outputPin(reset_pin, true);
    if (int_pin != NB_NO_PIN) bus.interrupt_pin = platform::inputPin(int_pin, true);
    bus.clock = platform::arduinoClock();
    return bus;
  }

  platform::SpiPort spi_port_;
  Enc28j60Driver driver_;
};

// --- Serial bridges ---------------------------------------------------------

// Thin Arduino-facing aliases. Both take a Stream you have already begun.
class WizS2E : public WizS2EBridge {
 public:
  WizS2E(Stream& stream, uint32_t baud)
      : WizS2EBridge(platform::serialPort(stream, baud)) {}
};

class UsrTcp232 : public UsrTcp232Bridge {
 public:
  UsrTcp232(Stream& stream, uint32_t baud)
      : UsrTcp232Bridge(platform::serialPort(stream, baud)) {}
};

// --- CAN transceiver breakouts ----------------------------------------------
//
// Boards with no controller of their own: SN65HVD230, TJA1050, TJA1051,
// MCP2551, MCP2562, ATA6560. They pair with an MCU that has a CAN peripheral -
// ESP32, STM32, Teensy 4.x, Uno R4 - and the only thing to drive is the mode
// pin. Getting that pin wrong is why a brand-new board transmits nothing.

// SN65HVD230 "Waveshare CAN Board": silkscreen 3V3 GND CTX CRX, control pin RS.
// A resistor from RS to ground sets the slope; driving RS low forces the fast,
// full-output mode.
inline CanTransceiver sn65hvd230(uint8_t rs_pin) {
  return CanTransceiver(platform::outputPin(rs_pin, false),
                        XCVR_SLOPE_RS);
}

// TJA1050 / TJA1051 module: silkscreen VCC GND TXD RXD S (sometimes STB).
// S low = normal, S high = silent.
inline CanTransceiver tja1050(uint8_t s_pin) {
  return CanTransceiver(platform::outputPin(s_pin, false),
                        XCVR_STANDBY_HIGH);
}

// ATA6560 / TJA1042 / MCP2562 module: silkscreen STB, active HIGH.
inline CanTransceiver ata6560(uint8_t stb_pin) {
  return CanTransceiver(platform::outputPin(stb_pin, false),
                        XCVR_STANDBY_HIGH);
}

// MCP2551: silkscreen RS. Tie it to ground for high speed, or drive it here.
inline CanTransceiver mcp2551(uint8_t rs_pin) {
  return CanTransceiver(platform::outputPin(rs_pin, false),
                        XCVR_SLOPE_RS);
}

}  // namespace niusbus

#endif  // ARDUINO
#endif  // NIUSBUS_BOARDS_H
