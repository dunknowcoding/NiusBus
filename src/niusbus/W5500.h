// niusbus/W5500.h - WIZnet W5500 hardwired TCP/IP Ethernet controller over SPI.
//
// The W5500 runs the whole stack - ARP, IP, TCP, UDP, ICMP - inside the chip,
// so an 8-bit MCU only moves payload bytes. Eight sockets, 16 KB of buffer.
//
// Boards this drives, with the labels printed on them:
//
//   W5500 Lite / USR-ES1
//       Silkscreen: NC INT RST MISO MOSI SCS SCLK GND 3.3V 5V
//       The magnetics can is marked HanRun HR911105A.
//   WIZ850io / WIZ550io
//       Silkscreen: 3.3V GND RSTn SCSn SCLK MISO MOSI INTn (WIZ550io adds RDY)
//   Generic "W5500 Ethernet Network Module"
//       Same pin order as the Lite; some have a 5V pin that feeds an on-board
//       regulator and some do not. Check before you connect 5 V.
//
// SCS is the chip select, RST is active LOW and INT is active LOW. The signal
// pins are 5 V tolerant on the WIZnet modules, but the supply pin marked 3.3V
// is not - powering the board from 5 V through that pin destroys it.

#ifndef NIUSBUS_W5500_H
#define NIUSBUS_W5500_H

#include "Adapters.h"
#include "Net.h"

namespace niusbus {

// --- Socket state -----------------------------------------------------------

enum W5500SocketState : uint8_t {
  SOCKET_CLOSED       = 0x00,
  SOCKET_INIT         = 0x13,
  SOCKET_LISTEN       = 0x14,
  SOCKET_SYN_SENT     = 0x15,
  SOCKET_SYN_RECEIVED = 0x16,
  SOCKET_ESTABLISHED  = 0x17,
  SOCKET_FIN_WAIT     = 0x18,
  SOCKET_CLOSING      = 0x1A,
  SOCKET_TIME_WAIT    = 0x1B,
  SOCKET_CLOSE_WAIT   = 0x1C,
  SOCKET_LAST_ACK     = 0x1D,
  SOCKET_UDP          = 0x22,
  SOCKET_MACRAW       = 0x42
};

inline const char* toString(W5500SocketState state) {
  switch (state) {
    case SOCKET_CLOSED:      return "closed";
    case SOCKET_INIT:        return "init";
    case SOCKET_LISTEN:      return "listening";
    case SOCKET_SYN_SENT:     return "SYN sent";
    case SOCKET_SYN_RECEIVED:     return "SYN received";
    case SOCKET_ESTABLISHED: return "established";
    case SOCKET_FIN_WAIT:     return "FIN wait";
    case SOCKET_CLOSING:     return "closing";
    case SOCKET_TIME_WAIT:    return "time wait";
    case SOCKET_CLOSE_WAIT:   return "close wait";
    case SOCKET_LAST_ACK:     return "last ACK";
    case SOCKET_UDP:         return "UDP";
    case SOCKET_MACRAW:      return "MAC raw";
  }
  return "unknown";
}

// The chip has eight independent sockets, numbered 0 to 7.
static const uint8_t W5500_SOCKET_COUNT = 8;

// --- Socket event flags -----------------------------------------------------
//
// The bits in Sn_IR, passed to enableSocketEvents() and returned by
// socketEvents().

static const uint8_t W5500_IR_CONNECTED = 0x01;
static const uint8_t W5500_IR_DISCONNECTED = 0x02;
static const uint8_t W5500_IR_RECEIVED = 0x04;
static const uint8_t W5500_IR_TIMEOUT = 0x08;
static const uint8_t W5500_IR_SEND_OK = 0x10;

// --- Wiring -----------------------------------------------------------------

struct W5500Bus {
  SpiBus spi;
  DigitalOut chip_select;    // silkscreen SCS
  DigitalOut reset_pin;      // silkscreen RST - optional, active LOW
  DigitalIn interrupt_pin;   // silkscreen INT - optional, active LOW
  Clock clock;

  bool valid() const { return spi.valid() && chip_select.valid() && clock.valid(); }
};

// --- Driver -----------------------------------------------------------------

class W5500Driver {
 public:
  explicit W5500Driver(const W5500Bus& bus)
      : bus_(bus), next_local_port_(49152u) {}

  const Clock& clock() const { return bus_.clock; }

  // -- Diagnostics -----------------------------------------------------------

  // Link state, the last thing that went wrong, and the running byte and
  // failure totals. This is what to print when a connection that used to work
  // has started dropping.
  Status diagnostics(EthDiagnostics* out) {
    if (out == 0) return NB_INVALID_ARGUMENT;
    const Status status = linkStatus(&diagnostics_.link);
    if (status != NB_OK) return status;
    if (!diagnostics_.link.up) diagnostics_.last_error = ETH_ERR_LINK_DOWN;
    *out = diagnostics_;
    return NB_OK;
  }

  void clearDiagnostics() { diagnostics_ = EthDiagnostics(); }

  // The last network-level fault, which is often more use than the Status the
  // failing call returned: NB_TIMEOUT from connect() could be a dead cable or
  // a firewall, and this says which.
  EthError lastError() const { return diagnostics_.last_error; }

  // -- Bring-up --------------------------------------------------------------

  // Resets the chip, checks it answered, and applies a static configuration.
  // For DHCP call beginDhcp() instead.
  Status begin(const NetworkConfig& config) {
    Status status = beginRaw(config.mac);
    if (status != NB_OK) return status;
    status = chain(status, setGateway(config.gateway));
    status = chain(status, setSubnet(config.subnet));
    status = chain(status, setLocalIp(config.ip));
    return status;
  }

  // Resets the chip and sets only the MAC. Use it before beginDhcp().
  Status beginRaw(const MacAddress& mac) {
    if (!bus_.valid()) return NB_INVALID_ARGUMENT;

    Status status = hardReset();
    if (status != NB_OK) return status;

    uint8_t version = 0;
    status = readCommon(kRegVersionR, &version, 1);
    if (status != NB_OK) return status;
    // VERSIONR is hardwired to 0x04 on every W5500. 0x00 or 0xFF means the SPI
    // link is not working - check SCS, and check MISO is on SO not SI.
    if (version != 0x04u) return NB_DEVICE_NOT_FOUND;

    return setMac(mac);
  }

  Status hardReset() {
    if (bus_.reset_pin.valid()) {
      bus_.reset_pin.low();
      bus_.clock.waitUs(600);     // datasheet: RSTn low for at least 500 us
      bus_.reset_pin.high();
      bus_.clock.waitMs(60);      // and 50 ms before the first SPI access
    }
    return softReset();
  }

  Status softReset() {
    Status status = writeCommonByte(kRegMr, 0x80u);
    if (status != NB_OK) return status;

    Deadline deadline(bus_.clock, 200);
    while (!deadline.expired()) {
      uint8_t mr = 0;
      status = readCommon(kRegMr, &mr, 1);
      if (status != NB_OK) return status;
      if ((mr & 0x80u) == 0u) {
        bus_.clock.waitMs(2);
        return NB_OK;
      }
      bus_.clock.waitMs(1);
    }
    return NB_NOT_READY;
  }

  // -- Addressing ------------------------------------------------------------

  Status setMac(const MacAddress& mac) { return writeCommon(kRegShar, mac.bytes, 6); }
  Status setLocalIp(const Ipv4& ip) { return writeCommon(kRegSipr, ip.octets, 4); }
  Status setSubnet(const Ipv4& mask) { return writeCommon(kRegSubr, mask.octets, 4); }
  Status setGateway(const Ipv4& gateway) { return writeCommon(kRegGar, gateway.octets, 4); }

  Status localIp(Ipv4* ip) const {
    if (ip == 0) return NB_INVALID_ARGUMENT;
    return readCommon(kRegSipr, ip->octets, 4);
  }

  Status mac(MacAddress* out) const {
    if (out == 0) return NB_INVALID_ARGUMENT;
    return readCommon(kRegShar, out->bytes, 6);
  }

  // -- PHY -------------------------------------------------------------------

  Status linkStatus(EthLinkStatus* out) const {
    if (out == 0) return NB_INVALID_ARGUMENT;
    uint8_t phycfgr = 0;
    const Status status = readCommon(kRegPhycfgr, &phycfgr, 1);
    if (status != NB_OK) return status;
    out->up = (phycfgr & 0x01u) != 0u;
    out->speed_100m = (phycfgr & 0x02u) != 0u;
    out->full_duplex = (phycfgr & 0x04u) != 0u;
    return NB_OK;
  }

  bool linkUp() const {
    EthLinkStatus status;
    return (linkStatus(&status) == NB_OK) && status.up;
  }

  // Blocks until the PHY reports a carrier. Nothing else will work until it
  // does, and a fresh board takes a second or two to negotiate.
  Status waitForLink(uint32_t timeout_ms = 5000) {
    Deadline deadline(bus_.clock, timeout_ms);
    while (!deadline.expired()) {
      if (linkUp()) return NB_OK;
      bus_.clock.waitMs(50);
    }
    return NB_TIMEOUT;
  }

  // -- Reliability -----------------------------------------------------------
  //
  // The defaults are WIZnet's: retry every 200 ms, eight times, so a send into
  // a hole takes 1.6 seconds to fail. That is a long time in a control loop,
  // and on a quiet wired segment it is far longer than it needs to be.

  // How long the chip waits for an acknowledgement before retransmitting, and
  // how many times it tries before giving up.
  //   timeout_ms  1..6553. The register counts in units of 100 microseconds.
  //   count       0..255. The total time before failure is timeout x (count+1).
  //
  //   eth.driver().setRetryPolicy(50, 3);   // fail in 200 ms, not 1.6 seconds
  Status setRetryPolicy(uint16_t timeout_ms, uint8_t count) {
    if (timeout_ms == 0) return NB_INVALID_ARGUMENT;
    const uint32_t ticks = static_cast<uint32_t>(timeout_ms) * 10ul;
    if (ticks > 0xFFFFul) return NB_INVALID_ARGUMENT;

    uint8_t raw[2];
    be::put16(raw, static_cast<uint16_t>(ticks));
    Status status = writeCommon(kRegRtr, raw, 2);
    return chain(status, writeCommonByte(kRegRcr, count));
  }

  // Sends a TCP keepalive probe every `seconds` of silence, so a peer that
  // vanished without a FIN is noticed rather than leaving the socket wedged
  // open forever. 0 disables it, which is the reset default.
  //   seconds  0..1275; the register counts in 5-second units.
  Status setKeepAlive(uint8_t socket, uint16_t seconds) {
    if (socket >= W5500_SOCKET_COUNT) return NB_INVALID_ARGUMENT;
    const uint16_t units = static_cast<uint16_t>(seconds / 5u);
    if (units > 0xFFu) return NB_INVALID_ARGUMENT;
    return writeSocketByte(socket, kSnKpAlvTr, static_cast<uint8_t>(units));
  }

  // Divides the chip's 16 KB of transmit and 16 KB of receive buffer between
  // the eight sockets.
  //   sizes_kb  one entry per socket, each 0, 1, 2, 4, 8 or 16. They must add
  //             up to no more than 16. A socket given 0 cannot be used.
  //
  // Two sockets at 8 KB each move bulk data far better than eight at 2 KB, and
  // a design that only ever opens one connection should say so.
  //
  // Call it while every socket is closed - normally right after begin(). The
  // chip reads these sizes when a socket is opened, so changing them under a
  // live connection leaves that socket's pointers pointing into the wrong part
  // of the buffer.
  Status setSocketBufferSizes(const uint8_t* sizes_kb) {
    if (sizes_kb == 0) return NB_INVALID_ARGUMENT;

    uint8_t total = 0;
    for (uint8_t i = 0; i < W5500_SOCKET_COUNT; ++i) {
      const uint8_t size = sizes_kb[i];
      if (size != 0 && size != 1 && size != 2 && size != 4 && size != 8 &&
          size != 16) {
        return NB_INVALID_ARGUMENT;
      }
      total = static_cast<uint8_t>(total + size);
    }
    if (total > 16u) return NB_BUFFER_TOO_SMALL;

    Status status = NB_OK;
    for (uint8_t i = 0; i < W5500_SOCKET_COUNT; ++i) {
      status = chain(status, writeSocketByte(i, kSnRxBufSize, sizes_kb[i]));
      status = chain(status, writeSocketByte(i, kSnTxBufSize, sizes_kb[i]));
    }
    return status;
  }

  // -- Interrupts --------------------------------------------------------------

  // Which sockets may raise the INT pin. Bit 0 is socket 0.
  Status enableSocketInterrupts(uint8_t socket_mask) {
    return writeCommonByte(kRegSimr, socket_mask);
  }

  // Which events on one socket may raise it.
  //   mask  any of W5500_IR_CONNECTED, _DISCONNECTED, _RECEIVED, _TIMEOUT,
  //         _SEND_OK
  Status enableSocketEvents(uint8_t socket, uint8_t mask) {
    if (socket >= W5500_SOCKET_COUNT) return NB_INVALID_ARGUMENT;
    return writeSocketByte(socket, kSnImr, mask);
  }

  // Which sockets are currently asserting. Read this in the interrupt handler
  // to find out which one needs attention.
  Status pendingSocketInterrupts(uint8_t* socket_mask) const {
    if (socket_mask == 0) return NB_INVALID_ARGUMENT;
    return readCommon(kRegSir, socket_mask, 1);
  }

  Status socketEvents(uint8_t socket, uint8_t* events) const {
    if (socket >= W5500_SOCKET_COUNT || events == 0) return NB_INVALID_ARGUMENT;
    return readSocket(socket, kSnIr, events, 1);
  }

  // Events latch until acknowledged; write back the bits you have handled.
  Status clearSocketEvents(uint8_t socket, uint8_t events) {
    if (socket >= W5500_SOCKET_COUNT) return NB_INVALID_ARGUMENT;
    return writeSocketByte(socket, kSnIr, events);
  }

  bool interruptAsserted() const {
    return bus_.interrupt_pin.valid() && !bus_.interrupt_pin.get();
  }

  // -- Sockets ---------------------------------------------------------------

  Status socketState(uint8_t socket, W5500SocketState* state) const {
    if (socket >= W5500_SOCKET_COUNT || state == 0) return NB_INVALID_ARGUMENT;
    uint8_t value = 0;
    const Status status = readSocket(socket, kSnSr, &value, 1);
    if (status == NB_OK) *state = static_cast<W5500SocketState>(value);
    return status;
  }

  Status openTcp(uint8_t socket, uint16_t local_port = 0) {
    // A TCP socket with source port 0 never completes a handshake. When the
    // caller does not care, hand out an ephemeral port from the dynamic range.
    if (local_port == 0) local_port = nextEphemeralPort();
    return openSocket(socket, kModeTcp, local_port);
  }

  Status openUdp(uint8_t socket, uint16_t local_port) {
    return openSocket(socket, kModeUdp, local_port);
  }

  Status connect(uint8_t socket, const Ipv4& remote_ip, uint16_t remote_port,
                 uint32_t timeout_ms = 5000) {
    if (socket >= W5500_SOCKET_COUNT) return NB_INVALID_ARGUMENT;

    // Clear whatever the last attempt left behind. Sn_IR latches, so a TIMEOUT
    // flag from a previous connect that was never acknowledged would be seen
    // immediately and reported as this attempt failing.
    Status status = writeSocketByte(socket, kSnIr, 0xFFu);
    status = chain(status, writeSocket(socket, kSnDipr, remote_ip.octets, 4));
    status = chain(status, writeSocketWord(socket, kSnDport, remote_port));
    status = chain(status, issueCommand(socket, kCmdConnect));
    if (status != NB_OK) return status;

    Deadline deadline(bus_.clock, timeout_ms);
    while (!deadline.expired()) {
      uint8_t sr = 0, ir = 0;
      status = readSocket(socket, kSnSr, &sr, 1);
      if (status != NB_OK) return status;
      if (sr == static_cast<uint8_t>(SOCKET_ESTABLISHED)) {
        return NB_OK;
      }
      status = readSocket(socket, kSnIr, &ir, 1);
      if (status != NB_OK) return status;
      if ((ir & kIrTimeout) != 0u) {
        writeSocketByte(socket, kSnIr, kIrTimeout);
        ++diagnostics_.connect_failures;
        // The chip raises the same flag whether ARP went unanswered or the
        // SYN did, so the link state is what separates them.
        diagnostics_.last_error = linkUp() ? ETH_ERR_CONNECT_TIMEOUT
                                           : ETH_ERR_LINK_DOWN;
        return NB_TIMEOUT;
      }
      if (sr == static_cast<uint8_t>(SOCKET_CLOSED)) {
        ++diagnostics_.connect_failures;
        diagnostics_.last_error = ETH_ERR_CONNECT_REFUSED;
        return NB_IO_ERROR;
      }
      bus_.clock.waitMs(1);
    }
    ++diagnostics_.connect_failures;
    diagnostics_.last_error = ETH_ERR_CONNECT_TIMEOUT;
    return NB_TIMEOUT;
  }

  // Puts the socket in the listening state. Poll socketState() until it reads
  // kEstablished to learn that a client has arrived.
  Status listen(uint8_t socket, uint16_t local_port) {
    Status status = openSocket(socket, kModeTcp, local_port);
    return chain(status, issueCommand(socket, kCmdListen));
  }

  Status remoteEndpoint(uint8_t socket, Ipv4* ip, uint16_t* port) const {
    if (socket >= W5500_SOCKET_COUNT) return NB_INVALID_ARGUMENT;
    Status status = NB_OK;
    if (ip) status = readSocket(socket, kSnDipr, ip->octets, 4);
    if ((status == NB_OK) && port) {
      uint8_t raw[2] = {0, 0};
      status = readSocket(socket, kSnDport, raw, 2);
      if (status == NB_OK) *port = be::get16(raw);
    }
    return status;
  }

  // Graceful shutdown: send FIN, then release the socket either way.
  Status disconnect(uint8_t socket, uint32_t timeout_ms = 1000) {
    if (socket >= W5500_SOCKET_COUNT) return NB_INVALID_ARGUMENT;
    Status status = issueCommand(socket, kCmdDiscon);
    Deadline deadline(bus_.clock, timeout_ms);
    while (!deadline.expired()) {
      uint8_t sr = 0;
      if (readSocket(socket, kSnSr, &sr, 1) != NB_OK) break;
      if (sr == static_cast<uint8_t>(SOCKET_CLOSED)) return NB_OK;
      bus_.clock.waitMs(1);
    }
    return chain(status, closeSocket(socket));
  }

  // Immediate teardown, no FIN. Safe on UDP sockets, which have no connection
  // to shut down in the first place.
  Status closeSocket(uint8_t socket) {
    if (socket >= W5500_SOCKET_COUNT) return NB_INVALID_ARGUMENT;
    Status status = issueCommand(socket, kCmdClose);
    return chain(status, writeSocketByte(socket, kSnIr, 0xFFu));
  }

  bool established(uint8_t socket) const {
    W5500SocketState state = SOCKET_CLOSED;
    return (socketState(socket, &state) == NB_OK) &&
           state == SOCKET_ESTABLISHED;
  }

  // -- TCP data --------------------------------------------------------------

  // Copies the payload into the socket's transmit buffer and waits for the chip
  // to report SEND_OK. Waiting matters: without it, back-to-back sends race the
  // write pointer and the second one corrupts the first.
  // Sends the whole payload, in as many chunks as the socket's transmit buffer
  // requires. A single write larger than that buffer can never complete, so
  // without the chunking a 4 KB payload on a 2 KB socket simply timed out.
  Status send(uint8_t socket, ConstBuffer payload, uint32_t timeout_ms = 5000) {
    if (socket >= W5500_SOCKET_COUNT || !payload.valid()) return NB_INVALID_ARGUMENT;

    Deadline deadline(bus_.clock, timeout_ms);
    size_t offset = 0;
    while (offset < payload.size) {
      const size_t remaining = payload.size - offset;
      const size_t chunk = (remaining > kMaxSendChunk) ? kMaxSendChunk : remaining;
      const Status status = sendChunk(
          socket, ConstBuffer(payload.data + offset, chunk), deadline);
      if (status != NB_OK) return status;
      offset += chunk;
    }
    return NB_OK;
  }

 private:
  // The smallest transmit buffer the chip can be configured with, so a chunk
  // this size always fits whatever the socket was given.
  static const size_t kMaxSendChunk = 1024;

  Status sendChunk(uint8_t socket, ConstBuffer payload, Deadline& deadline) {
    uint16_t free_space = 0;
    for (;;) {
      const Status status = readSocketWord(socket, kSnTxFsr, &free_space);
      if (status != NB_OK) return status;
      if (free_space >= payload.size) break;
      if (deadline.expired()) return NB_TIMEOUT;
      // A UDP socket is never "established"; only bail out on a TCP one that
      // has gone away underneath us.
      uint8_t sr = 0;
      if (readSocket(socket, kSnSr, &sr, 1) == NB_OK &&
          sr != static_cast<uint8_t>(SOCKET_ESTABLISHED) &&
          sr != static_cast<uint8_t>(SOCKET_UDP)) {
        diagnostics_.last_error = ETH_ERR_PEER_CLOSED;
        return NB_NOT_READY;
      }
      bus_.clock.waitMs(1);
    }

    uint16_t write_pointer = 0;
    Status status = readSocketWord(socket, kSnTxWr, &write_pointer);
    if (status != NB_OK) return status;

    // The chip wraps the buffer window internally, so a linear write is enough.
    status = writeBlock(txBlock(socket), write_pointer, payload.data, payload.size);
    status = chain(status, writeSocketWord(
        socket, kSnTxWr,
        static_cast<uint16_t>(write_pointer + static_cast<uint16_t>(payload.size))));
    status = chain(status, writeSocketByte(socket, kSnIr, kIrSendOk));
    status = chain(status, issueCommand(socket, kCmdSend));
    if (status != NB_OK) return status;

    while (!deadline.expired()) {
      uint8_t ir = 0;
      status = readSocket(socket, kSnIr, &ir, 1);
      if (status != NB_OK) return status;
      if ((ir & kIrSendOk) != 0u) {
        ++diagnostics_.frames_sent;
        return writeSocketByte(socket, kSnIr, kIrSendOk);
      }
      if ((ir & kIrTimeout) != 0u) {
        writeSocketByte(socket, kSnIr, kIrTimeout);
        ++diagnostics_.send_failures;
        diagnostics_.last_error = ETH_ERR_SEND_TIMEOUT;
        return NB_TIMEOUT;      // the peer stopped acknowledging
      }
      bus_.clock.waitUs(200);
    }
    ++diagnostics_.send_failures;
    diagnostics_.last_error = ETH_ERR_SEND_TIMEOUT;
    return NB_TIMEOUT;
  }

 public:
  // Bytes waiting in the receive buffer.
  //
  // The counter is updated by the chip's own state machine while we read it, so
  // a single read can catch it mid-update. The datasheet's remedy is to read it
  // twice and only trust a value that comes back the same both times.
  Status available(uint8_t socket, uint16_t* count) const {
    if (socket >= W5500_SOCKET_COUNT || count == 0) return NB_INVALID_ARGUMENT;
    uint16_t first = 0, second = 0;
    Status status = readSocketWord(socket, kSnRxRsr, &first);
    if (status != NB_OK) return status;
    for (uint8_t attempt = 0; attempt < 4u; ++attempt) {
      status = readSocketWord(socket, kSnRxRsr, &second);
      if (status != NB_OK) return status;
      if (first == second) { *count = first; return NB_OK; }
      first = second;
    }
    *count = second;
    return NB_OK;
  }

  // Reads whatever has arrived, up to the buffer size. kNoData when empty.
  Status receive(uint8_t socket, MutableBuffer buffer, size_t* bytes_read) {
    if (socket >= W5500_SOCKET_COUNT || !buffer.valid() || bytes_read == 0) {
      return NB_INVALID_ARGUMENT;
    }

    uint16_t waiting = 0;
    Status status = available(socket, &waiting);
    if (status != NB_OK) return status;
    if (waiting == 0) { *bytes_read = 0; return NB_NO_DATA; }

    const uint16_t to_read = (waiting < buffer.size)
                                 ? waiting
                                 : static_cast<uint16_t>(buffer.size);
    status = peek(socket, 0, buffer.data, to_read);
    if (status != NB_OK) return status;
    status = consume(socket, to_read);
    if (status != NB_OK) return status;

    ++diagnostics_.frames_received;
    *bytes_read = to_read;
    return NB_OK;
  }

  // Reads without moving the read pointer, `offset` bytes into what is queued.
  // Lets a protocol inspect a header before deciding how much to take.
  Status peek(uint8_t socket, uint16_t offset, uint8_t* data, uint16_t length) const {
    if (socket >= W5500_SOCKET_COUNT || data == 0 || length == 0) {
      return NB_INVALID_ARGUMENT;
    }
    uint16_t read_pointer = 0;
    const Status status = readSocketWord(socket, kSnRxRd, &read_pointer);
    if (status != NB_OK) return status;
    return readBlock(rxBlock(socket), static_cast<uint16_t>(read_pointer + offset),
                     data, length);
  }

  // Drops `length` bytes from the front of the receive buffer.
  Status consume(uint8_t socket, uint16_t length) {
    if (socket >= W5500_SOCKET_COUNT) return NB_INVALID_ARGUMENT;
    uint16_t read_pointer = 0;
    Status status = readSocketWord(socket, kSnRxRd, &read_pointer);
    if (status != NB_OK) return status;
    status = writeSocketWord(socket, kSnRxRd,
                             static_cast<uint16_t>(read_pointer + length));
    return chain(status, issueCommand(socket, kCmdRecv));
  }

  // -- UDP data --------------------------------------------------------------
  //
  // The chip prefixes every received datagram with an 8-byte header: source IP,
  // source port, then the payload length.

  Status sendTo(uint8_t socket, const Ipv4& destination, uint16_t port,
                ConstBuffer payload, uint32_t timeout_ms = 2000) {
    if (socket >= W5500_SOCKET_COUNT || !payload.valid()) return NB_INVALID_ARGUMENT;
    Status status = writeSocket(socket, kSnDipr, destination.octets, 4);
    status = chain(status, writeSocketWord(socket, kSnDport, port));
    if (status != NB_OK) return status;

    uint16_t write_pointer = 0;
    status = readSocketWord(socket, kSnTxWr, &write_pointer);
    if (status != NB_OK) return status;
    status = writeBlock(txBlock(socket), write_pointer, payload.data, payload.size);
    status = chain(status, writeSocketWord(
        socket, kSnTxWr,
        static_cast<uint16_t>(write_pointer + static_cast<uint16_t>(payload.size))));
    status = chain(status, writeSocketByte(socket, kSnIr, kIrSendOk));
    status = chain(status, issueCommand(socket, kCmdSend));
    if (status != NB_OK) return status;

    Deadline deadline(bus_.clock, timeout_ms);
    while (!deadline.expired()) {
      uint8_t ir = 0;
      status = readSocket(socket, kSnIr, &ir, 1);
      if (status != NB_OK) return status;
      if ((ir & kIrSendOk) != 0u) return writeSocketByte(socket, kSnIr, kIrSendOk);
      if ((ir & kIrTimeout) != 0u) {
        writeSocketByte(socket, kSnIr, kIrTimeout);
        return NB_TIMEOUT;      // ARP failed - no host at that address
      }
      bus_.clock.waitUs(200);
    }
    return NB_TIMEOUT;
  }

  // Reports the sender and size of the next queued datagram without removing it.
  Status peekDatagram(uint8_t socket, Ipv4* source, uint16_t* port,
                      uint16_t* payload_size) const {
    uint16_t waiting = 0;
    const Status status = available(socket, &waiting);
    if (status != NB_OK) return status;
    if (waiting < 8u) return NB_NO_DATA;

    uint8_t header[8] = {0};
    const Status read_status = peek(socket, 0, header, 8);
    if (read_status != NB_OK) return read_status;

    if (source) copyBytes(source->octets, header, 4);
    if (port) *port = be::get16(header + 4);
    if (payload_size) *payload_size = be::get16(header + 6);
    return NB_OK;
  }

  // Reads part or all of the queued datagram's payload, without consuming it.
  Status peekDatagramPayload(uint8_t socket, uint16_t offset, uint8_t* data,
                             uint16_t length) const {
    return peek(socket, static_cast<uint16_t>(8u + offset), data, length);
  }

  // Removes the queued datagram, whether or not you read all of it.
  Status discardDatagram(uint8_t socket) {
    uint16_t payload_size = 0;
    const Status status = peekDatagram(socket, 0, 0, &payload_size);
    if (status != NB_OK) return status;
    return consume(socket, static_cast<uint16_t>(8u + payload_size));
  }

  Status receiveFrom(uint8_t socket, MutableBuffer buffer, size_t* bytes_read,
                     Ipv4* source, uint16_t* port) {
    if (!buffer.valid() || bytes_read == 0) return NB_INVALID_ARGUMENT;
    uint16_t payload_size = 0;
    Status status = peekDatagram(socket, source, port, &payload_size);
    if (status != NB_OK) return status;

    const uint16_t to_read = (payload_size < buffer.size)
                                 ? payload_size
                                 : static_cast<uint16_t>(buffer.size);
    if (to_read != 0) {
      status = peekDatagramPayload(socket, 0, buffer.data, to_read);
      if (status != NB_OK) return status;
    }
    status = consume(socket, static_cast<uint16_t>(8u + payload_size));
    if (status != NB_OK) return status;
    *bytes_read = to_read;
    return NB_OK;
  }

  // -- DHCP ------------------------------------------------------------------
  //
  // A complete four-way exchange: DISCOVER, wait for an OFFER, REQUEST the
  // address that was offered, wait for the ACK. Anything less does not work
  // with a real router, which never sends an ACK it was not asked for.
  //
  // The messages are assembled straight into the chip's transmit buffer and the
  // replies are scanned in place, so this costs about 80 bytes of stack rather
  // than the 548 a DHCP frame would otherwise need.

  Status beginDhcp(const MacAddress& mac, DhcpLease* lease,
                   uint32_t timeout_ms = 15000, uint8_t socket = 0) {
    if (lease == 0) return NB_INVALID_ARGUMENT;

    Status status = beginRaw(mac);
    if (status != NB_OK) return status;
    status = waitForLink(timeout_ms);
    if (status != NB_OK) return status;

    // The client has no address yet, so it must talk from 0.0.0.0 to the
    // broadcast address and ask the server to broadcast its replies back.
    status = setLocalIp(Ipv4(0, 0, 0, 0));
    status = chain(status, setSubnet(Ipv4(0, 0, 0, 0)));
    status = chain(status, setGateway(Ipv4(0, 0, 0, 0)));
    status = chain(status, openUdp(socket, kDhcpClientPort));
    if (status != NB_OK) return status;

    const uint32_t xid = 0x4E425553ul ^ (static_cast<uint32_t>(mac.bytes[2]) << 24) ^
                         (static_cast<uint32_t>(mac.bytes[3]) << 16) ^
                         (static_cast<uint32_t>(mac.bytes[4]) << 8) ^ mac.bytes[5] ^
                         bus_.clock.nowMs();

    Deadline overall(bus_.clock, timeout_ms);
    DhcpLease offer;
    for (uint8_t attempt = 0; attempt < 4u && !overall.expired(); ++attempt) {
      status = sendDhcp(socket, mac, xid, kDhcpDiscover, Ipv4(), Ipv4());
      if (status != NB_OK) { closeSocket(socket); return status; }

      if (awaitDhcp(socket, xid, kDhcpOffer, &offer, 4000) != NB_OK) {
        diagnostics_.last_error = ETH_ERR_DHCP_NO_OFFER;
        continue;
      }

      status = sendDhcp(socket, mac, xid, kDhcpRequest, offer.ip, offer.server);
      if (status != NB_OK) { closeSocket(socket); return status; }

      DhcpLease ack;
      if (awaitDhcp(socket, xid, kDhcpAck, &ack, 4000) != NB_OK) {
        // The server offered and then would not confirm - usually another
        // device already holds the address it picked for us.
        diagnostics_.last_error = ETH_ERR_DHCP_NAK;
        continue;
      }

      // A server may leave the mask or router out of the ACK if it already sent
      // them in the OFFER; fall back rather than configuring 0.0.0.0.
      if (ack.subnet.isZero()) ack.subnet = offer.subnet;
      if (ack.gateway.isZero()) ack.gateway = offer.gateway;
      if (ack.dns.isZero()) ack.dns = offer.dns;
      if (ack.subnet.isZero()) ack.subnet = Ipv4(255, 255, 255, 0);

      closeSocket(socket);
      status = setLocalIp(ack.ip);
      status = chain(status, setSubnet(ack.subnet));
      status = chain(status, setGateway(ack.gateway));
      if (status != NB_OK) return status;
      *lease = ack;
      diagnostics_.last_error = ETH_ERR_NONE;
      return NB_OK;
    }

    closeSocket(socket);
    return NB_TIMEOUT;
  }

  // -- Debugging -------------------------------------------------------------

  // Reads the common registers and, for `socket`, that socket's own block.
  // Pass 0xFF to skip the socket half.
  //
  //   eth.driver().probe(printRegisterProbe, &Serial, 0);
  Status probe(ProbeVisitor visit, void* context, uint8_t socket = 0xFF) const {
    if (visit == 0) return NB_INVALID_ARGUMENT;

    uint8_t byte_value = 0;
    Status status = readCommon(kRegVersionR, &byte_value, 1);
    if (status != NB_OK) return status;
    visit(RegisterProbe(NB_TEXT("VERSIONR"), kRegVersionR, byte_value, 1,
                        (byte_value == 0x04u) ? NB_TEXT("W5500 present")
                                              : NB_TEXT("NOT A W5500 - link is dead")),
          context);

    status = chain(status, emitByte(visit, context, NB_TEXT("MR"), kRegMr));
    status = chain(status, emitAddress(visit, context, NB_TEXT("SHAR"), kRegShar, 6));
    status = chain(status, emitAddress(visit, context, NB_TEXT("SIPR"), kRegSipr, 4));
    status = chain(status, emitAddress(visit, context, NB_TEXT("SUBR"), kRegSubr, 4));
    status = chain(status, emitAddress(visit, context, NB_TEXT("GAR"), kRegGar, 4));
    status = chain(status, emitAddress(visit, context, NB_TEXT("RTR"), kRegRtr, 2));
    status = chain(status, emitByte(visit, context, NB_TEXT("RCR"), kRegRcr));
    status = chain(status, emitByte(visit, context, NB_TEXT("SIR"), kRegSir));
    status = chain(status, emitByte(visit, context, NB_TEXT("SIMR"), kRegSimr));

    status = chain(status, readCommon(kRegPhycfgr, &byte_value, 1));
    if (status == NB_OK) {
      visit(RegisterProbe(NB_TEXT("PHYCFGR"), kRegPhycfgr, byte_value, 1,
                          phyText(byte_value)),
            context);
    }

    if (socket >= W5500_SOCKET_COUNT) return status;

    uint8_t sr = 0;
    status = chain(status, readSocket(socket, kSnSr, &sr, 1));
    if (status == NB_OK) {
      visit(RegisterProbe(NB_TEXT("Sn_SR"), kSnSr, sr, 1,
                          toString(static_cast<W5500SocketState>(sr))),
            context);
    }
    status = chain(status, emitSocketByte(visit, context, NB_TEXT("Sn_MR"), socket, kSnMr));
    status = chain(status, emitSocketByte(visit, context, NB_TEXT("Sn_CR"), socket, kSnCr));

    uint8_t ir = 0;
    status = chain(status, readSocket(socket, kSnIr, &ir, 1));
    if (status == NB_OK) {
      visit(RegisterProbe(NB_TEXT("Sn_IR"), kSnIr, ir, 1, socketEventText(ir)), context);
    }

    status = chain(status, emitSocketWord(visit, context, NB_TEXT("Sn_PORT"), socket, kSnPort));
    status = chain(status, emitSocketWord(visit, context, NB_TEXT("Sn_DPORT"), socket, kSnDport));
    status = chain(status, emitSocketWord(visit, context, NB_TEXT("Sn_TX_FSR"), socket, kSnTxFsr));
    status = chain(status, emitSocketWord(visit, context, NB_TEXT("Sn_RX_RSR"), socket, kSnRxRsr));
    status = chain(status, emitSocketByte(visit, context, NB_TEXT("Sn_RXBUF_SIZE"), socket,
                                          kSnRxBufSize));
    status = chain(status, emitSocketByte(visit, context, NB_TEXT("Sn_TXBUF_SIZE"), socket,
                                          kSnTxBufSize));
    return status;
  }

  // Walks the bring-up chain: SPI link, register write, MAC set, carrier.
  Status selfTest(SelfTestResult* out) {
    if (out == 0) return NB_INVALID_ARGUMENT;
    *out = SelfTestResult();

    out->stage = PROBE_STAGE_WIRING;
    if (!bus_.valid()) {
      out->fail(PROBE_STAGE_WIRING, NB_INVALID_ARGUMENT,
                NB_TEXT("the SPI bus, chip select or clock adapter is not set up"));
      return NB_OK;
    }

    // VERSIONR is hardwired to 0x04 on every W5500 ever made, which makes it
    // the cleanest possible presence check.
    out->stage = PROBE_STAGE_SPI_LINK;
    uint8_t version = 0;
    Status status = readCommon(kRegVersionR, &version, 1);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_SPI_LINK, status, NB_TEXT("the SPI transfer itself failed"));
      return NB_OK;
    }
    if (version != 0x04u) {
      out->fail(PROBE_STAGE_SPI_LINK, NB_DEVICE_NOT_FOUND,
                (version == 0x00u || version == 0xFFu)
                    ? NB_TEXT("no answer from the chip - check SCS, and that MISO and "
                              "MOSI are not swapped")
                    : NB_TEXT("something answered, but it is not a W5500"),
                NB_TEXT("VERSIONR"), kRegVersionR, version, 0x04u);
      return NB_OK;
    }

    // RTR controls retransmission time. Probe only on an idle interface.
    out->stage = PROBE_STAGE_CONFIG;
    uint8_t saved[2] = {0, 0};
    status = readCommon(kRegRtr, saved, 2);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_CONFIG, status, NB_TEXT("cannot save RTR"));
      return NB_OK;
    }
    const uint8_t pattern[2] = {0x12, static_cast<uint8_t>(saved[1] == 0x34 ? 0x35 : 0x34)};
    uint8_t readback[2] = {0, 0};
    status = writeCommon(kRegRtr, pattern, 2);
    if (status == NB_OK) status = readCommon(kRegRtr, readback, 2);
    // A failed pattern write may have reached the hardware in part.
    uint8_t restored[2] = {0, 0};
    if (writeCommon(kRegRtr, saved, 2) != NB_OK ||
        readCommon(kRegRtr, restored, 2) != NB_OK || be::get16(restored) != be::get16(saved)) {
      out->fail(PROBE_STAGE_CONFIG, NB_IO_ERROR,
                NB_TEXT("cannot verify RTR restoration - reinitialize the controller"));
      return NB_OK;
    }
    if (status != NB_OK || be::get16(readback) != be::get16(pattern)) {
      out->fail(PROBE_STAGE_CONFIG, NB_IO_ERROR, NB_TEXT("RTR write or readback failed"),
                NB_TEXT("RTR"), kRegRtr, be::get16(readback), be::get16(pattern));
      return NB_OK;
    }

    MacAddress mac;
    status = readCommon(kRegShar, mac.bytes, 6);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_CONFIG, status, NB_TEXT("cannot read SHAR"));
      return NB_OK;
    }
    bool all_zero = true;
    for (uint8_t i = 0; i < 6u; ++i) {
      if (mac.bytes[i] != 0u) all_zero = false;
    }
    if (all_zero) {
      out->fail(PROBE_STAGE_CONFIG, NB_NOT_READY,
                NB_TEXT("the MAC address is all zeroes, so begin() has not run"),
                NB_TEXT("SHAR"), kRegShar, 0, 1);
      return NB_OK;
    }

    // Carrier last, because everything above can pass with the cable out.
    out->stage = PROBE_STAGE_LINK;
    uint8_t phycfgr = 0;
    status = readCommon(kRegPhycfgr, &phycfgr, 1);
    if (status != NB_OK) {
      out->fail(PROBE_STAGE_LINK, status, NB_TEXT("cannot read PHYCFGR"));
      return NB_OK;
    }
    if ((phycfgr & 0x01u) == 0u) {
      out->fail(PROBE_STAGE_LINK, NB_BUS_ERROR,
                NB_TEXT("no carrier - check the cable and the switch port"),
                NB_TEXT("PHYCFGR"), kRegPhycfgr, phycfgr, phycfgr | 0x01u);
      return NB_OK;
    }

    out->pass();
    return NB_OK;
  }

  // -- Raw register access ---------------------------------------------------
  //
  // Every SPI frame is: address high, address low, control, then data.
  // The control byte carries the block select (which register bank or buffer),
  // the read/write bit and the length mode.

  Status readCommon(uint16_t address, uint8_t* data, uint16_t length) const {
    return readBlock(0x00, address, data, length);
  }

  Status writeCommon(uint16_t address, const uint8_t* data, uint16_t length) {
    return writeBlock(0x00, address, data, length);
  }

  Status writeCommonByte(uint16_t address, uint8_t value) {
    return writeBlock(0x00, address, &value, 1);
  }

  Status readSocket(uint8_t socket, uint16_t address, uint8_t* data,
                    uint16_t length) const {
    return readBlock(registerBlock(socket), address, data, length);
  }

  Status writeSocket(uint8_t socket, uint16_t address, const uint8_t* data,
                     uint16_t length) {
    return writeBlock(registerBlock(socket), address, data, length);
  }

  Status writeSocketByte(uint8_t socket, uint16_t address, uint8_t value) {
    return writeBlock(registerBlock(socket), address, &value, 1);
  }

  Status readSocketWord(uint8_t socket, uint16_t address, uint16_t* value) const {
    if (value == 0) return NB_INVALID_ARGUMENT;
    uint8_t raw[2] = {0, 0};
    const Status status = readSocket(socket, address, raw, 2);
    if (status == NB_OK) *value = be::get16(raw);
    return status;
  }

  Status writeSocketWord(uint8_t socket, uint16_t address, uint16_t value) {
    uint8_t raw[2];
    be::put16(raw, value);
    return writeSocket(socket, address, raw, 2);
  }

 private:
  Status emitByte(ProbeVisitor visit, void* context, const char* name,
                  uint16_t address) const {
    uint8_t value = 0;
    const Status status = readCommon(address, &value, 1);
    if (status == NB_OK) visit(RegisterProbe(name, address, value, 1), context);
    return status;
  }

  // Multi-byte common registers are packed into the probe value big-endian,
  // which is how they read on the wire.
  Status emitAddress(ProbeVisitor visit, void* context, const char* name,
                     uint16_t address, uint8_t length) const {
    uint8_t raw[6] = {0, 0, 0, 0, 0, 0};
    if (length > 6u) return NB_INVALID_ARGUMENT;
    const Status status = readCommon(address, raw, length);
    if (status != NB_OK) return status;

    uint32_t packed = 0;
    const uint8_t take = (length > 4u) ? 4u : length;
    for (uint8_t i = 0; i < take; ++i) {
      packed = (packed << 8) | raw[i];
    }
    visit(RegisterProbe(name, address, packed, take), context);
    return NB_OK;
  }

  Status emitSocketByte(ProbeVisitor visit, void* context, const char* name,
                        uint8_t socket, uint16_t address) const {
    uint8_t value = 0;
    const Status status = readSocket(socket, address, &value, 1);
    if (status == NB_OK) visit(RegisterProbe(name, address, value, 1), context);
    return status;
  }

  Status emitSocketWord(ProbeVisitor visit, void* context, const char* name,
                        uint8_t socket, uint16_t address) const {
    uint16_t value = 0;
    const Status status = readSocketWord(socket, address, &value);
    if (status == NB_OK) visit(RegisterProbe(name, address, value, 2), context);
    return status;
  }

  static const char* phyText(uint8_t phycfgr) {
    if ((phycfgr & 0x01u) == 0u) return NB_TEXT("NO CARRIER");
    if ((phycfgr & 0x02u) != 0u) {
      return ((phycfgr & 0x04u) != 0u) ? NB_TEXT("100 Mbps full duplex")
                                       : NB_TEXT("100 Mbps half duplex");
    }
    return ((phycfgr & 0x04u) != 0u) ? NB_TEXT("10 Mbps full duplex")
                                     : NB_TEXT("10 Mbps half duplex");
  }

  static const char* socketEventText(uint8_t ir) {
    if ((ir & 0x08u) != 0u) return NB_TEXT("TIMEOUT latched");
    if ((ir & 0x02u) != 0u) return NB_TEXT("peer disconnected");
    if ((ir & 0x01u) != 0u) return NB_TEXT("connected");
    if ((ir & 0x04u) != 0u) return NB_TEXT("data waiting");
    if ((ir & 0x10u) != 0u) return NB_TEXT("send completed");
    return NB_TEXT("nothing pending");
  }

  // Common registers
  static const uint16_t kRegMr = 0x0000;
  static const uint16_t kRegGar = 0x0001;
  static const uint16_t kRegSubr = 0x0005;
  static const uint16_t kRegShar = 0x0009;
  static const uint16_t kRegSipr = 0x000F;
  static const uint16_t kRegSir = 0x0017;
  static const uint16_t kRegSimr = 0x0018;
  static const uint16_t kRegRtr = 0x0019;
  static const uint16_t kRegRcr = 0x001B;
  static const uint16_t kRegPhycfgr = 0x002E;
  static const uint16_t kRegVersionR = 0x0039;

  // Socket registers
  static const uint16_t kSnMr = 0x0000;
  static const uint16_t kSnCr = 0x0001;
  static const uint16_t kSnIr = 0x0002;
  static const uint16_t kSnSr = 0x0003;
  static const uint16_t kSnPort = 0x0004;
  static const uint16_t kSnDipr = 0x000C;
  static const uint16_t kSnDport = 0x0010;
  static const uint16_t kSnRxBufSize = 0x001E;
  static const uint16_t kSnTxBufSize = 0x001F;
  static const uint16_t kSnTxFsr = 0x0020;
  static const uint16_t kSnTxWr = 0x0024;
  static const uint16_t kSnRxRsr = 0x0026;
  static const uint16_t kSnRxRd = 0x0028;
  static const uint16_t kSnImr = 0x002C;
  static const uint16_t kSnKpAlvTr = 0x002F;

  static const uint8_t kModeTcp = 0x01;
  static const uint8_t kModeUdp = 0x02;

  static const uint8_t kCmdOpen = 0x01;
  static const uint8_t kCmdListen = 0x02;
  static const uint8_t kCmdConnect = 0x04;
  static const uint8_t kCmdDiscon = 0x08;
  static const uint8_t kCmdClose = 0x10;
  static const uint8_t kCmdSend = 0x20;
  static const uint8_t kCmdRecv = 0x40;

  static const uint8_t kIrTimeout = 0x08;
  static const uint8_t kIrSendOk = 0x10;

  static const uint16_t kDhcpClientPort = 68;
  static const uint16_t kDhcpServerPort = 67;
  static const uint8_t kDhcpDiscover = 1;
  static const uint8_t kDhcpOffer = 2;
  static const uint8_t kDhcpRequest = 3;
  static const uint8_t kDhcpAck = 5;

  static uint8_t registerBlock(uint8_t socket) {
    return static_cast<uint8_t>((socket * 4u) + 1u);
  }
  static uint8_t txBlock(uint8_t socket) {
    return static_cast<uint8_t>((socket * 4u) + 2u);
  }
  static uint8_t rxBlock(uint8_t socket) {
    return static_cast<uint8_t>((socket * 4u) + 3u);
  }

  Status readBlock(uint8_t block, uint16_t address, uint8_t* data,
                   uint16_t length) const {
    if (data == 0 || length == 0) return NB_INVALID_ARGUMENT;
    const uint8_t header[3] = {static_cast<uint8_t>(address >> 8),
                               static_cast<uint8_t>(address),
                               static_cast<uint8_t>(block << 3)};   // read, VDM
    SpiSelection selection(bus_.spi, bus_.chip_select);
    const Status status = selection.transfer(header, 0, 3);
    return status == NB_OK ? selection.transfer(0, data, length) : status;
  }

  Status writeBlock(uint8_t block, uint16_t address, const uint8_t* data,
                    uint16_t length) {
    if (data == 0 || length == 0) return NB_INVALID_ARGUMENT;
    const uint8_t header[3] = {
        static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address),
        static_cast<uint8_t>((block << 3) | 0x04u)};                // write, VDM
    SpiSelection selection(bus_.spi, bus_.chip_select);
    const Status status = selection.transfer(header, 0, 3);
    return status == NB_OK ? selection.transfer(data, 0, length) : status;
  }

  Status openSocket(uint8_t socket, uint8_t mode, uint16_t local_port) {
    if (socket >= W5500_SOCKET_COUNT) return NB_INVALID_ARGUMENT;
    Status status = closeSocket(socket);
    status = chain(status, writeSocketByte(socket, kSnMr, mode));
    status = chain(status, writeSocketWord(socket, kSnPort, local_port));
    status = chain(status, issueCommand(socket, kCmdOpen));
    if (status != NB_OK) return status;

    Deadline deadline(bus_.clock, 100);
    const uint8_t expected = (mode == kModeUdp)
                                 ? static_cast<uint8_t>(SOCKET_UDP)
                                 : static_cast<uint8_t>(SOCKET_INIT);
    while (!deadline.expired()) {
      uint8_t sr = 0;
      status = readSocket(socket, kSnSr, &sr, 1);
      if (status != NB_OK) return status;
      if (sr == expected) return NB_OK;
      bus_.clock.waitUs(200);
    }
    return NB_NOT_READY;
  }

  // Sn_CR self-clears once the chip has accepted the command.
  Status issueCommand(uint8_t socket, uint8_t command) {
    Status status = writeSocketByte(socket, kSnCr, command);
    if (status != NB_OK) return status;
    Deadline deadline(bus_.clock, 100);
    while (!deadline.expired()) {
      uint8_t value = 0;
      status = readSocket(socket, kSnCr, &value, 1);
      if (status != NB_OK) return status;
      if (value == 0x00u) return NB_OK;
    }
    return NB_TIMEOUT;
  }

  uint16_t nextEphemeralPort() {
    if (next_local_port_ < 49152u || next_local_port_ >= 65535u) {
      next_local_port_ = 49152u;
    }
    return next_local_port_++;
  }

  // -- DHCP internals --------------------------------------------------------

  // Writes a BOOTP message into the socket transmit buffer piece by piece, so
  // the whole 300-byte frame never exists in MCU RAM at once.
  Status sendDhcp(uint8_t socket, const MacAddress& mac, uint32_t xid,
                  uint8_t message_type, const Ipv4& requested_ip,
                  const Ipv4& server_id) {
    uint16_t write_pointer = 0;
    Status status = readSocketWord(socket, kSnTxWr, &write_pointer);
    if (status != NB_OK) return status;

    const uint8_t block = txBlock(socket);
    uint16_t offset = 0;
    uint8_t chunk[16];

    // Fixed BOOTP header, bytes 0-27.
    fillBytes(chunk, sizeof(chunk), 0);
    chunk[0] = 0x01;                       // op: BOOTREQUEST
    chunk[1] = 0x01;                       // htype: Ethernet
    chunk[2] = 0x06;                       // hlen
    chunk[3] = 0x00;                       // hops
    be::put32(chunk + 4, xid);
    // secs stays 0; flags = 0x8000 asks the server to broadcast its reply,
    // which it must, because we cannot receive a unicast to an address we do
    // not have yet.
    chunk[10] = 0x80;
    chunk[11] = 0x00;
    status = chain(status, writeBlock(block, static_cast<uint16_t>(write_pointer + offset),
                                      chunk, 16));
    offset += 16;

    // ciaddr, yiaddr, siaddr - all zero for a client without a lease.
    fillBytes(chunk, sizeof(chunk), 0);
    status = chain(status, writeBlock(block, static_cast<uint16_t>(write_pointer + offset),
                                      chunk, 12));
    offset += 12;

    // chaddr: 6 bytes of MAC padded to 16.
    fillBytes(chunk, sizeof(chunk), 0);
    copyBytes(chunk, mac.bytes, 6);
    status = chain(status, writeBlock(block, static_cast<uint16_t>(write_pointer + offset),
                                      chunk, 16));
    offset += 16;

    // sname (64) + file (128), all zero.
    fillBytes(chunk, sizeof(chunk), 0);
    for (uint8_t i = 0; i < 12u; ++i) {
      status = chain(status, writeBlock(block,
                                        static_cast<uint16_t>(write_pointer + offset),
                                        chunk, 16));
      offset += 16;
    }

    // Magic cookie and options.
    uint8_t options[48];
    uint8_t n = 0;
    options[n++] = 99; options[n++] = 130; options[n++] = 83; options[n++] = 99;
    options[n++] = 53; options[n++] = 1; options[n++] = message_type;
    options[n++] = 61; options[n++] = 7; options[n++] = 1;      // client identifier
    for (uint8_t i = 0; i < 6u; ++i) options[n++] = mac.bytes[i];
    if (!requested_ip.isZero()) {
      options[n++] = 50; options[n++] = 4;
      for (uint8_t i = 0; i < 4u; ++i) options[n++] = requested_ip.octets[i];
    }
    if (!server_id.isZero()) {
      options[n++] = 54; options[n++] = 4;
      for (uint8_t i = 0; i < 4u; ++i) options[n++] = server_id.octets[i];
    }
    options[n++] = 55; options[n++] = 3;                        // parameter request
    options[n++] = 1;                                           //   subnet mask
    options[n++] = 3;                                           //   router
    options[n++] = 6;                                           //   DNS
    options[n++] = 255;                                         // end
    status = chain(status, writeBlock(block, static_cast<uint16_t>(write_pointer + offset),
                                      options, n));
    offset = static_cast<uint16_t>(offset + n);

    // Some servers still enforce the historical 300-byte minimum BOOTP message
    // and drop anything shorter without a word.
    fillBytes(chunk, sizeof(chunk), 0);
    while (offset < 300u) {
      const uint16_t pad = (300u - offset < 16u) ? static_cast<uint16_t>(300u - offset)
                                                 : 16u;
      status = chain(status, writeBlock(block,
                                        static_cast<uint16_t>(write_pointer + offset),
                                        chunk, pad));
      offset = static_cast<uint16_t>(offset + pad);
    }
    if (status != NB_OK) return status;

    status = writeSocket(socket, kSnDipr, broadcastIp().octets, 4);
    status = chain(status, writeSocketWord(socket, kSnDport, kDhcpServerPort));
    status = chain(status, writeSocketWord(
        socket, kSnTxWr, static_cast<uint16_t>(write_pointer + offset)));
    status = chain(status, writeSocketByte(socket, kSnIr, kIrSendOk));
    return chain(status, issueCommand(socket, kCmdSend));
  }

  // Waits for a BOOTP reply carrying our transaction id and the wanted message
  // type, and pulls the address and options out of it in place.
  Status awaitDhcp(uint8_t socket, uint32_t xid, uint8_t wanted_type,
                   DhcpLease* lease, uint32_t timeout_ms) {
    Deadline deadline(bus_.clock, timeout_ms);
    while (!deadline.expired()) {
      uint16_t payload_size = 0;
      if (peekDatagram(socket, 0, 0, &payload_size) != NB_OK) {
        bus_.clock.waitMs(5);
        continue;
      }
      if (payload_size < 240u) { discardDatagram(socket); continue; }

      uint8_t header[24] = {0};
      if (peekDatagramPayload(socket, 0, header, 24) != NB_OK) {
        discardDatagram(socket);
        continue;
      }
      const bool is_reply = header[0] == 0x02u && be::get32(header + 4) == xid;
      if (!is_reply) { discardDatagram(socket); continue; }

      uint8_t cookie[4] = {0};
      if ((peekDatagramPayload(socket, 236, cookie, 4) != NB_OK) || cookie[0] != 99u ||
          cookie[1] != 130u || cookie[2] != 83u || cookie[3] != 99u) {
        discardDatagram(socket);
        continue;
      }

      DhcpLease parsed;
      copyBytes(parsed.ip.octets, header + 16, 4);   // yiaddr
      uint8_t message_type = 0;
      const Status scan = scanDhcpOptions(socket, payload_size, &parsed, &message_type);
      discardDatagram(socket);
      if (scan != NB_OK) continue;
      if (message_type != wanted_type) continue;

      *lease = parsed;
      return NB_OK;
    }
    return NB_TIMEOUT;
  }

  // Walks the option list two bytes at a time, so nothing larger than one
  // option value is ever held in RAM.
  Status scanDhcpOptions(uint8_t socket, uint16_t payload_size, DhcpLease* lease,
                         uint8_t* message_type) {
    uint16_t offset = 240;
    while (offset + 1u < payload_size) {
      uint8_t tag_and_length[2] = {0, 0};
      const Status status = peekDatagramPayload(socket, offset, tag_and_length, 2);
      if (status != NB_OK) return status;

      const uint8_t tag = tag_and_length[0];
      if (tag == 255u) break;          // end of options
      if (tag == 0u) { offset += 1u; continue; }   // pad

      const uint8_t length = tag_and_length[1];
      const uint16_t value_at = static_cast<uint16_t>(offset + 2u);
      if (value_at + length > payload_size) break;

      uint8_t value[4] = {0, 0, 0, 0};
      const uint8_t take = (length < 4u) ? length : 4u;
      if (take != 0 && (peekDatagramPayload(socket, value_at, value, take) != NB_OK)) {
        return NB_IO_ERROR;
      }

      switch (tag) {
        case 1:  copyBytes(lease->subnet.octets, value, 4); break;   // subnet mask
        case 3:  copyBytes(lease->gateway.octets, value, 4); break;  // router
        case 6:  copyBytes(lease->dns.octets, value, 4); break;      // DNS
        case 51: lease->lease_seconds = be::get32(value); break;     // lease time
        case 53: *message_type = value[0]; break;                    // message type
        case 54: copyBytes(lease->server.octets, value, 4); break;   // server id
        default: break;
      }
      offset = static_cast<uint16_t>(value_at + length);
    }
    return NB_OK;
  }

  W5500Bus bus_;
  EthDiagnostics diagnostics_;
  uint16_t next_local_port_;
};

// --- Socket handle ----------------------------------------------------------
//
// A FullDuplexTransport view of one W5500 socket, so ModbusTcpClient - or any
// other protocol written against the interface - can use it directly.

class W5500Socket : public FullDuplexTransport {
 public:
  W5500Socket() : driver_(0), index_(0) {}
  W5500Socket(W5500Driver& driver, uint8_t index)
      : driver_(&driver), index_(index) {}

  void attach(W5500Driver& driver, uint8_t index) {
    driver_ = &driver;
    index_ = index;
  }

  Status connect(const Ipv4& remote_ip, uint16_t remote_port,
                 uint32_t timeout_ms = 5000) {
    if (driver_ == 0) return NB_NOT_READY;
    const Status status = driver_->openTcp(index_);
    if (status != NB_OK) return status;
    return driver_->connect(index_, remote_ip, remote_port, timeout_ms);
  }

  Status listen(uint16_t local_port) {
    if (driver_ == 0) return NB_NOT_READY;
    return driver_->listen(index_, local_port);
  }

  Status close() {
    if (driver_ == 0) return NB_NOT_READY;
    return driver_->disconnect(index_);
  }

  bool connected() const {
    return driver_ != 0 && driver_->established(index_);
  }

  Status write(ConstBuffer payload) {
    if (driver_ == 0) return NB_NOT_READY;
    return driver_->send(index_, payload);
  }

  Status readSome(MutableBuffer payload, size_t* bytes_read) {
    if (driver_ == 0) return NB_NOT_READY;
    return driver_->receive(index_, payload, bytes_read);
  }

  Status readExactly(MutableBuffer payload, uint32_t timeout_ms) {
    if (driver_ == 0) return NB_NOT_READY;
    if (!payload.valid()) return NB_INVALID_ARGUMENT;

    size_t total = 0;
    const uint32_t start = clockMs();
    while (total < payload.size) {
      size_t got = 0;
      const Status status = driver_->receive(
          index_, MutableBuffer(payload.data + total, payload.size - total), &got);
      if (status == NB_NO_DATA) {
        if (elapsed(start, clockMs(), timeout_ms)) return NB_TIMEOUT;
        if (!connected()) return NB_NOT_READY;
        driver_->clock().waitUs(200);
        continue;
      }
      if (status != NB_OK) return status;
      total += got;
    }
    return NB_OK;
  }

  uint16_t available() const {
    if (driver_ == 0) return 0;
    uint16_t count = 0;
    return (driver_->available(index_, &count) == NB_OK) ? count : 0;
  }

  uint8_t index() const { return index_; }
  W5500Driver* driver() const { return driver_; }

 private:
  uint32_t clockMs() const { return driver_->clock().nowMs(); }

  W5500Driver* driver_;
  uint8_t index_;
};

}  // namespace niusbus

#endif  // NIUSBUS_W5500_H
