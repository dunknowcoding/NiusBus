// niusbus/SerialTransport.h - Modbus RTU over a plain UART, or over RS-232.
//
// RS-232 does not get a driver in this library, and that is deliberate. Once a
// MAX3232 has converted the levels, RS-232 is a UART: point to point, full
// duplex, no direction control, no arbitration, no addressing. There is
// nothing left for a driver to do, and a class that wrapped Stream without
// doing anything would only imply otherwise.
//
// What is missing without this file is one layer down. Rs485Driver used to be
// the only HalfDuplexTransport in the library, so driving ModbusRtuMaster over
// an ordinary serial port meant declaring rs485AutoDirection() and pretending
// the hardware was something it is not. Modbus RTU over RS-232 is explicitly
// allowed by the specification, so the honest version belongs here.
//
//   Serial1.begin(9600);
//   SerialLink rtu_link(Serial1, 9600);      // Boards.h, for Arduino sketches
//   rtu_link.begin();
//   ModbusRtuMaster modbus(rtu_link.transport());
//
// What carries over from RS-485 and what does not:
//
//   carries over   the 3.5-character inter-frame silence that delimits an RTU
//                  frame, and the end-of-frame detection built on it
//   does not       DE/RE direction control, the turnaround guard time, and
//                  echo suppression - a full-duplex line never hears itself
//
// Because the line discipline that remains is exactly the automatic-direction
// RS-485 discipline with the echo handling switched off, this delegates to
// Rs485Driver rather than duplicating it. The two then cannot drift apart, and
// the library's existing tests already cover the machinery underneath.

#ifndef NIUSBUS_SERIALTRANSPORT_H
#define NIUSBUS_SERIALTRANSPORT_H

#include "Rs485.h"

namespace niusbus {

class SerialTransport : public HalfDuplexTransport {
 public:
  // A normal full-duplex link: nothing you transmit comes back.
  //   port  a SerialPort bundling the stream, a clock and the baud rate
  explicit SerialTransport(const SerialPort& port)
      : driver_(makeWiring(port, false)) {}

  // `echoes` is for a link that does feed your own bytes back: a bench
  // loopback with TX shorted to RX, an optical link with a local monitor, or
  // a two-wire adapter that behaves like an automatic-direction RS-485 board.
  // Set it and the receive buffer is emptied the moment a transmission ends,
  // so the echo is never mistaken for the reply.
  SerialTransport(const SerialPort& port, bool echoes)
      : driver_(makeWiring(port, echoes)) {}

  // Nothing to switch, so this only validates the port. It exists so a sketch
  // can be written the same way for either transport.
  Status begin() { return driver_.begin(); }

  Status transmit(ConstBuffer payload) { return driver_.transmit(payload); }

  Status receive(MutableBuffer payload, size_t* bytes_read,
                 uint32_t timeout_ms) {
    return driver_.receive(payload, bytes_read, timeout_ms);
  }

  // Reads exactly payload.size bytes rather than waiting for silence - what a
  // protocol does once it knows how long the answer must be.
  Status receiveExactly(MutableBuffer payload, uint32_t timeout_ms) {
    return driver_.receiveExactly(payload, timeout_ms);
  }

  void drain() { driver_.drain(); }

  // Blocks until the line has been quiet for one inter-frame gap.
  void waitForIdleLine() { driver_.waitForIdleLine(); }

  // Checks that the port is set up and that nobody is sitting on the line
  // transmitting. See docs/api/probe.md.
  Status selfTest(SelfTestResult* out, uint32_t listen_ms = 100) {
    return driver_.selfTest(out, listen_ms);
  }

  const SerialPort& port() const { return driver_.port(); }

 private:
  static Rs485Wiring makeWiring(const SerialPort& port, bool echoes) {
    Rs485Wiring wiring = rs485AutoDirection(port);
    wiring.suppress_echo = echoes;
    return wiring;
  }

  Rs485Driver driver_;
};

}  // namespace niusbus

#endif  // NIUSBUS_SERIALTRANSPORT_H
