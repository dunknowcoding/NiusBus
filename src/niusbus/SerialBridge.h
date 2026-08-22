// niusbus/SerialBridge.h - configuration sessions for serial-to-Ethernet
// bridge modules.
//
// A serial bridge is a tiny computer that pipes a UART to a TCP or UDP socket.
// In normal operation you do not talk to it at all - you just write bytes and
// they come out of the network. What you do need is a way to configure it from
// the MCU instead of from a Windows utility, and that is what this file is.
//
// Boards this covers:
//
//   WIZnet WIZ750SR / WIZ750SR-100 / WIZ750SR-105 (RS-485 and RS-232 variants)
//   WIZnet W5500S2E-S1 / WIZ550S2E-S1 / WIZ550S2E-Z1
//       Silkscreen: 3.3V GND TXD RXD RSTn CFGn HW_TRIG (module dependent)
//       Two-letter commands, one per line, each answered by an echo line.
//       Enter configuration mode by sending "+++" with a guard time either
//       side, or by pulling the pin marked CFGn low at power-up.
//
//   USR-IOT USR-TCP232-T2 / T24 / E45 and the many clones
//       Silkscreen: VCC GND TXD RXD RST CFG | RJ45
//       AT-style commands. Enter AT mode with "+++" then the single letter "a";
//       the module answers "a+ok".
//
// Every call here returns what the module actually said, so a sketch can tell
// "configured" from "shouted into the void".

#ifndef NIUSBUS_SERIAL_BRIDGE_H
#define NIUSBUS_SERIAL_BRIDGE_H

#include "Adapters.h"

namespace niusbus {

// --- Text command session ---------------------------------------------------

// The shared machinery: write a line, read the answer, with real timeouts.
class TextCommandSession {
 public:
  explicit TextCommandSession(const SerialPort& port) : port_(port) {}

  // Sends `command` followed by CR LF.
  Status sendLine(const char* command) {
    if (command == 0) return NB_INVALID_ARGUMENT;
    Status status = writeText(command);
    return chain(status, writeText("\r\n"));
  }

  // Sends raw bytes with no line ending - for "+++" and other escape sequences.
  Status sendRaw(ConstBuffer payload) {
    if (!payload.valid()) return NB_INVALID_ARGUMENT;
    const ByteStream& stream = port_.stream;
    size_t sent = 0;
    Deadline deadline(port_.clock, 1000);
    while (sent < payload.size) {
      const size_t written =
          stream.write(payload.data + sent, payload.size - sent, stream.context);
      if (written == 0) {
        if (deadline.expired()) return NB_TIMEOUT;
        port_.clock.waitUs(500);
        continue;
      }
      sent += written;
    }
    stream.flush(stream.context);
    return NB_OK;
  }

  // Reads one CR- or LF-terminated line into `line`, always NUL-terminating it.
  // Blank lines are skipped, because most of these modules pad their answers.
  Status readLine(char* line, size_t capacity, uint32_t timeout_ms = 1000) {
    if (line == 0 || capacity < 2u) return NB_INVALID_ARGUMENT;
    const ByteStream& stream = port_.stream;
    size_t length = 0;
    Deadline deadline(port_.clock, timeout_ms);

    for (;;) {
      uint8_t byte = 0;
      if (stream.read(&byte, 1, stream.context) == 0) {
        if (deadline.expired()) {
          line[length] = '\0';
          return (length == 0) ? NB_TIMEOUT : NB_OK;
        }
        port_.clock.waitUs(200);
        continue;
      }

      if (byte == '\n' || byte == '\r') {
        if (length == 0) continue;       // swallow the padding
        line[length] = '\0';
        return NB_OK;
      }
      if (length + 1u < capacity) line[length++] = static_cast<char>(byte);
    }
  }

  // Sends a command and hands back the first line of the reply.
  Status query(const char* command, char* reply, size_t capacity,
               uint32_t timeout_ms = 1000) {
    discardInput();
    const Status status = sendLine(command);
    if (status != NB_OK) return status;
    return readLine(reply, capacity, timeout_ms);
  }

  // Sends a command and checks the reply contains `expected`. Most of these
  // modules echo the command back on success, so `expected` is usually the
  // command's own two letters.
  Status expect(const char* command, const char* expected,
                uint32_t timeout_ms = 1000) {
    char reply[48];
    const Status status = query(command, reply, sizeof(reply), timeout_ms);
    if (status != NB_OK) return status;
    return contains(reply, expected) ? NB_OK : NB_PROTOCOL_ERROR;
  }

  void discardInput() {
    const ByteStream& stream = port_.stream;
    uint8_t scratch[16];
    while (stream.available(stream.context) != 0) {
      if (stream.read(scratch, sizeof(scratch), stream.context) == 0) break;
    }
  }

  const SerialPort& port() const { return port_; }

  static bool contains(const char* haystack, const char* needle) {
    if (haystack == 0 || needle == 0) return false;
    for (const char* start = haystack; *start != '\0'; ++start) {
      const char* a = start;
      const char* b = needle;
      while (*b != '\0' && *a == *b) { ++a; ++b; }
      if (*b == '\0') return true;
    }
    return false;
  }

 protected:
  Status writeText(const char* text) {
    size_t length = 0;
    while (text[length] != '\0') ++length;
    if (length == 0) return NB_OK;
    return sendRaw(ConstBuffer(reinterpret_cast<const uint8_t*>(text), length));
  }

  // Appends "<command><decimal value>" and sends it.
  Status sendWithNumber(const char* command, uint32_t value) {
    char line[24];
    size_t length = 0;
    while (*command != '\0' && length + 1u < sizeof(line)) line[length++] = *command++;
    length += formatUnsigned(value, line + length, sizeof(line) - length);
    line[length] = '\0';
    return sendLine(line);
  }

  // Appends "<command><text>" and sends it.
  Status sendWithText(const char* command, const char* value) {
    char line[64];
    size_t length = 0;
    while (*command != '\0' && length + 1u < sizeof(line)) line[length++] = *command++;
    while (value != 0 && *value != '\0' && length + 1u < sizeof(line)) {
      line[length++] = *value++;
    }
    line[length] = '\0';
    return sendLine(line);
  }

  static size_t formatUnsigned(uint32_t value, char* out, size_t capacity) {
    char digits[10];
    uint8_t count = 0;
    do {
      digits[count++] = static_cast<char>('0' + (value % 10u));
      value /= 10u;
    } while (value != 0u && count < sizeof(digits));

    size_t written = 0;
    while (count > 0u && written + 1u < capacity) {
      out[written++] = digits[--count];
    }
    return written;
  }

  SerialPort port_;
};

// --- WIZnet S2E family ------------------------------------------------------

enum WizNetworkMode : uint8_t {
  WIZ_TCP_CLIENT = 0,
  WIZ_TCP_SERVER = 1,
  WIZ_TCP_MIXED  = 2,
  WIZ_UDP        = 3
};

enum WizIpMode : uint8_t {
  WIZ_STATIC_IP = 0,
  WIZ_DHCP      = 1
};

inline const char* toString(WizNetworkMode mode) {
  switch (mode) {
    case WIZ_TCP_CLIENT: return "TCP client";
    case WIZ_TCP_SERVER: return "TCP server";
    case WIZ_TCP_MIXED:  return "TCP mixed";
    case WIZ_UDP:       return "UDP";
  }
  return "unknown";
}

inline const char* toString(WizIpMode mode) {
  return (mode == WIZ_DHCP) ? "DHCP" : "static";
}

// Baud-rate index for the BR command, or 0xFF if the module has no such rate.
inline uint8_t wizBaudCode(uint32_t baud) {
  switch (baud) {
    case 300:    return 0;
    case 600:    return 1;
    case 1200:   return 2;
    case 1800:   return 3;
    case 2400:   return 4;
    case 4800:   return 5;
    case 9600:   return 6;
    case 14400:  return 7;
    case 19200:  return 8;
    case 38400:  return 9;
    case 57600:  return 10;
    case 115200: return 11;
    case 230400: return 12;
    case 460800: return 13;
    case 921600: return 14;
    default:     return 0xFF;
  }
}

// WIZ750SR, W5500S2E-S1, WIZ550S2E. Two-letter commands: the bare pair reads a
// setting, the pair followed by a value writes it.
class WizS2EBridge : public TextCommandSession {
 public:
  explicit WizS2EBridge(const SerialPort& port) : TextCommandSession(port) {}

  // Switches from data mode to configuration mode. The module needs a quiet
  // line for a moment either side of the escape sequence, or it treats "+++"
  // as ordinary payload and forwards it to the network.
  Status enterCommandMode(uint32_t guard_ms = 600) {
    discardInput();
    port_.clock.waitMs(guard_ms);
    const uint8_t escape[3] = {'+', '+', '+'};
    const Status status = sendRaw(ConstBuffer(escape, 3));
    if (status != NB_OK) return status;
    port_.clock.waitMs(guard_ms);

    // The module answers with its own product name once it is listening.
    char reply[48];
    if ((readLine(reply, sizeof(reply), 1000) == NB_OK)) return NB_OK;
    // Some firmware answers nothing at all; prove the mode another way.
    return expect("MC", ":");
  }

  Status exitCommandMode() { return sendLine("EX"); }

  // -- Identity --------------------------------------------------------------

  Status macAddress(char* out, size_t capacity) { return query("MC", out, capacity); }
  Status firmwareVersion(char* out, size_t capacity) { return query("VR", out, capacity); }
  Status productName(char* out, size_t capacity) { return query("MN", out, capacity); }
  Status operatingStatus(char* out, size_t capacity) { return query("ST", out, capacity); }

  // -- Network ---------------------------------------------------------------

  Status networkMode(char* out, size_t capacity) { return query("OP", out, capacity); }
  Status setNetworkMode(WizNetworkMode mode) {
    return sendWithNumber("OP", static_cast<uint8_t>(mode));
  }

  Status setIpMode(WizIpMode mode) {
    return sendWithNumber("IM", static_cast<uint8_t>(mode));
  }
  Status enableDhcp() { return setIpMode(WIZ_DHCP); }

  Status localIp(char* out, size_t capacity) { return query("LI", out, capacity); }
  Status setLocalIp(const char* dotted) { return sendWithText("LI", dotted); }
  Status setSubnetMask(const char* dotted) { return sendWithText("SM", dotted); }
  Status setGateway(const char* dotted) { return sendWithText("GW", dotted); }
  Status setDnsServer(const char* dotted) { return sendWithText("DS", dotted); }

  Status setLocalPort(uint16_t port) { return sendWithNumber("LP", port); }
  Status setRemoteHost(const char* host) { return sendWithText("RH", host); }
  Status setRemotePort(uint16_t port) { return sendWithNumber("RP", port); }

  // -- Serial side -----------------------------------------------------------

  // BR selects the baud rate by index, not by value: 0=300 ... 10=115200,
  // 11=230400, 12=460800, 13=921600. Use wizBaudCode() to convert.
  Status setBaudRateCode(uint8_t code) { return sendWithNumber("BR", code); }
  Status setDataBits(uint8_t code) { return sendWithNumber("DB", code); }
  Status setParity(uint8_t code) { return sendWithNumber("PR", code); }
  Status setStopBits(uint8_t code) { return sendWithNumber("SB", code); }
  Status setFlowControl(uint8_t code) { return sendWithNumber("FL", code); }

  // -- Persistence -----------------------------------------------------------

  // Settings live in RAM until you save them; a reboot without SV silently
  // throws the whole session away.
  Status save() { return sendLine("SV"); }
  Status reboot() { return sendLine("RT"); }
  Status factoryReset() { return sendLine("FR"); }

  // Writes a static configuration and makes it stick. The module reboots, so
  // give it a couple of seconds before expecting traffic.
  Status applyStaticConfiguration(const char* ip, const char* subnet,
                                  const char* gateway, WizNetworkMode mode,
                                  uint16_t local_port) {
    Status status = setIpMode(WIZ_STATIC_IP);
    status = chain(status, setLocalIp(ip));
    status = chain(status, setSubnetMask(subnet));
    status = chain(status, setGateway(gateway));
    status = chain(status, setNetworkMode(mode));
    status = chain(status, setLocalPort(local_port));
    status = chain(status, save());
    return chain(status, reboot());
  }

};

// --- USR-IOT AT family ------------------------------------------------------

enum UsrParity : uint8_t {
  USR_PARITY_NONE, USR_PARITY_ODD, USR_PARITY_EVEN, USR_PARITY_MARK,
  USR_PARITY_SPACE
};

enum UsrFlowControl : uint8_t {
  USR_FLOW_NONE, USR_FLOW_XON_XOFF, USR_FLOW_RTS_CTS
};

enum UsrSocketMode : uint8_t {
  USR_TCP_SERVER, USR_TCP_CLIENT, USR_UDP_SERVER, USR_UDP_CLIENT
};

// USR-TCP232-T2 and its relatives. Commands are "AT+NAME" to read and
// "AT+NAME=value" to write; every one is answered by "+NAME:value" and "OK",
// or by "ERR".
class UsrTcp232Bridge : public TextCommandSession {
 public:
  explicit UsrTcp232Bridge(const SerialPort& port) : TextCommandSession(port) {}

  // "+++" then "a". The module answers "a" to the first and "+ok" to the
  // second, and both have to happen inside its escape window.
  Status enterCommandMode() {
    discardInput();
    port_.clock.waitMs(500);
    const uint8_t escape[3] = {'+', '+', '+'};
    Status status = sendRaw(ConstBuffer(escape, 3));
    if (status != NB_OK) return status;

    char reply[16];
    readLine(reply, sizeof(reply), 500);   // usually "a", sometimes nothing

    const uint8_t confirm[1] = {'a'};
    status = sendRaw(ConstBuffer(confirm, 1));
    if (status != NB_OK) return status;

    if ((readLine(reply, sizeof(reply), 1000) != NB_OK)) return NB_TIMEOUT;
    return contains(reply, "ok") ? NB_OK : NB_PROTOCOL_ERROR;
  }

  Status exitCommandMode() { return expect("AT+ENTM", "OK"); }

  Status macAddress(char* out, size_t capacity) { return query("AT+MAC", out, capacity); }
  Status moduleName(char* out, size_t capacity) { return query("AT+MID", out, capacity); }
  Status version(char* out, size_t capacity) { return query("AT+VER", out, capacity); }

  Status setEcho(bool on) { return sendWithText("AT+E=", on ? "on" : "off"); }

  Status enableDhcp() { return sendWithText("AT+WANN=", "dhcp"); }

  Status setStaticAddress(const char* ip, const char* subnet, const char* gateway) {
    char line[80];
    size_t length = 0;
    length += append(line, sizeof(line), length, "AT+WANN=static,");
    length += append(line, sizeof(line), length, ip);
    length += append(line, sizeof(line), length, ",");
    length += append(line, sizeof(line), length, subnet);
    length += append(line, sizeof(line), length, ",");
    length += append(line, sizeof(line), length, gateway);
    line[length] = '\0';
    return sendLine(line);
  }

  Status setDnsServer(const char* dotted) { return sendWithText("AT+DNS=", dotted); }

  // AT+SOCK=<mode>,<remote host or 0>,<port>
  Status setSocket(UsrSocketMode mode, const char* remote_host, uint16_t port) {
    char line[80];
    size_t length = 0;
    length += append(line, sizeof(line), length, "AT+SOCK=");
    length += append(line, sizeof(line), length, socketModeText(mode));
    length += append(line, sizeof(line), length, ",");
    length += append(line, sizeof(line), length, (remote_host != 0) ? remote_host : "0");
    length += append(line, sizeof(line), length, ",");
    length += formatUnsigned(port, line + length, sizeof(line) - length);
    line[length] = '\0';
    return sendLine(line);
  }

  // AT+UART=<baud>,<data bits>,<stop bits>,<parity>,<flow control>
  Status setUart(uint32_t baud, uint8_t data_bits, uint8_t stop_bits,
                 UsrParity parity, UsrFlowControl flow) {
    char line[64];
    size_t length = 0;
    length += append(line, sizeof(line), length, "AT+UART=");
    length += formatUnsigned(baud, line + length, sizeof(line) - length);
    length += append(line, sizeof(line), length, ",");
    length += formatUnsigned(data_bits, line + length, sizeof(line) - length);
    length += append(line, sizeof(line), length, ",");
    length += formatUnsigned(stop_bits, line + length, sizeof(line) - length);
    length += append(line, sizeof(line), length, ",");
    length += append(line, sizeof(line), length, parityText(parity));
    length += append(line, sizeof(line), length, ",");
    length += append(line, sizeof(line), length, flowText(flow));
    line[length] = '\0';
    return sendLine(line);
  }

  Status socketStatus(char* out, size_t capacity) {
    return query("AT+SOCKLK", out, capacity);
  }

  // Saves and restarts. Unlike the WIZnet modules, USR firmware commits each
  // setting immediately - this only reboots into the new configuration.
  Status restart() { return sendLine("AT+Z"); }
  Status factoryReset() { return sendLine("AT+RELD"); }

 private:
  static size_t append(char* buffer, size_t capacity, size_t offset,
                       const char* text) {
    size_t written = 0;
    while (text != 0 && *text != '\0' && offset + written + 1u < capacity) {
      buffer[offset + written] = *text++;
      ++written;
    }
    return written;
  }

  static const char* parityText(UsrParity parity) {
    switch (parity) {
      case USR_PARITY_NONE:  return "NONE";
      case USR_PARITY_ODD:   return "ODD";
      case USR_PARITY_EVEN:  return "EVEN";
      case USR_PARITY_MARK:  return "MARK";
      case USR_PARITY_SPACE: return "SPACE";
    }
    return "NONE";
  }

  static const char* flowText(UsrFlowControl flow) {
    switch (flow) {
      case USR_FLOW_NONE:    return "NFC";
      case USR_FLOW_XON_XOFF: return "XON/XOFF";
      case USR_FLOW_RTS_CTS:  return "RTS/CTS";
    }
    return "NFC";
  }

  static const char* socketModeText(UsrSocketMode mode) {
    switch (mode) {
      case USR_TCP_SERVER: return "TCPS";
      case USR_TCP_CLIENT: return "TCPC";
      case USR_UDP_SERVER: return "UDPS";
      case USR_UDP_CLIENT: return "UDPC";
    }
    return "TCPS";
  }
};

}  // namespace niusbus

#endif  // NIUSBUS_SERIAL_BRIDGE_H
