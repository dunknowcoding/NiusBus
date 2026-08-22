// niusbus/Net.h - the types every Ethernet module in this library shares.
//
// The W5500 runs a TCP/IP stack in hardware and the ENC28J60 moves raw frames,
// but an address is an address and a dead link is a dead link, so both drivers
// use the types here rather than each inventing their own.

#ifndef NIUSBUS_NET_H
#define NIUSBUS_NET_H

#include "Core.h"
#include "Probe.h"

namespace niusbus {

// --- Addresses --------------------------------------------------------------

struct Ipv4 {
  uint8_t octets[4];

  Ipv4() { fillBytes(octets, 4, 0); }
  Ipv4(uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
    octets[0] = a; octets[1] = b; octets[2] = c; octets[3] = d;
  }

  bool operator==(const Ipv4& other) const {
    return equalBytes(octets, other.octets, 4);
  }
  bool operator!=(const Ipv4& other) const { return !(*this == other); }
  bool isZero() const {
    return octets[0] == 0 && octets[1] == 0 && octets[2] == 0 && octets[3] == 0;
  }
};

inline Ipv4 broadcastIp() { return Ipv4(255, 255, 255, 255); }

struct MacAddress {
  uint8_t bytes[6];

  MacAddress() { fillBytes(bytes, 6, 0); }
  MacAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d, uint8_t e, uint8_t f) {
    bytes[0] = a; bytes[1] = b; bytes[2] = c;
    bytes[3] = d; bytes[4] = e; bytes[5] = f;
  }

  bool operator==(const MacAddress& other) const {
    return equalBytes(bytes, other.bytes, 6);
  }
};

// Invents a MAC address that is safe to use: the "locally administered" bit is
// set and the multicast bit is clear, so no manufacturer will ever be assigned
// it. Give it four digits of your own and change them on every board you build
// - two devices with the same address on one segment break both of them.
//
//   MacAddress mac = localMac(0xA1, 0xB2, 0xC3, 0x01);
inline MacAddress localMac(uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
  return MacAddress(0x02, a, b, c, d, 0x01);
}

// The all-ones address every station on the segment accepts.
inline MacAddress broadcastMac() {
  return MacAddress(0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF);
}

// --- Configuration ----------------------------------------------------------

struct NetworkConfig {
  MacAddress mac;
  Ipv4 ip;
  Ipv4 subnet;
  Ipv4 gateway;
  Ipv4 dns;

  NetworkConfig() {}
};

// Builds a fixed-address configuration.
//   mac      this board's hardware address; localMac() invents a safe one
//   ip       the address to claim, e.g. Ipv4(192, 168, 1, 50)
//   gateway  the router, e.g. Ipv4(192, 168, 1, 1)
//   subnet   the netmask; 255.255.255.0 unless your network says otherwise
inline NetworkConfig staticNetwork(const MacAddress& mac, const Ipv4& ip,
                                   const Ipv4& gateway,
                                   const Ipv4& subnet = Ipv4(255, 255, 255, 0)) {
  NetworkConfig config;
  config.mac = mac;
  config.ip = ip;
  config.gateway = gateway;
  config.subnet = subnet;
  config.dns = gateway;
  return config;
}

// What a DHCP server handed out. `lease_seconds` is how long the address is
// yours; renewing before it runs out is the sketch's job.
struct DhcpLease {
  Ipv4 ip;
  Ipv4 subnet;
  Ipv4 gateway;
  Ipv4 dns;
  Ipv4 server;
  uint32_t lease_seconds;

  DhcpLease() : lease_seconds(0) {}
};

// --- Link -------------------------------------------------------------------

struct EthLinkStatus {
  bool up;
  bool full_duplex;
  bool speed_100m;    // false means 10 Mbps, which is all an ENC28J60 does

  EthLinkStatus() : up(false), full_duplex(false), speed_100m(false) {}
};

// --- Errors -----------------------------------------------------------------
//
// Status says what a call did. EthError says what the network did, which is
// usually the more useful of the two when nothing works.

enum EthError : uint8_t {
  ETH_ERR_NONE,
  ETH_ERR_LINK_DOWN,          // no carrier: cable, switch port, or PHY
  ETH_ERR_ARP_FAILED,         // nothing answered for that IP on this segment
  ETH_ERR_CONNECT_REFUSED,    // the host is there but nothing is listening
  ETH_ERR_CONNECT_TIMEOUT,    // no answer at all: wrong address, or a firewall
  ETH_ERR_PEER_CLOSED,        // the other end hung up
  ETH_ERR_SEND_TIMEOUT,       // the peer stopped acknowledging mid-transfer
  ETH_ERR_RX_OVERFLOW,        // frames were dropped; the MCU is not keeping up
  ETH_ERR_CRC,                // a frame arrived corrupted
  ETH_ERR_SOCKET_CLOSED,      // the socket was used after it was torn down
  ETH_ERR_DHCP_NO_OFFER,      // no DHCP server answered the discover
  ETH_ERR_DHCP_NAK            // a server answered, and refused
};

inline const char* toString(EthError error) {
  switch (error) {
    case ETH_ERR_NONE:            return "none";
    case ETH_ERR_LINK_DOWN:       return "link down";
    case ETH_ERR_ARP_FAILED:      return "no ARP reply from that address";
    case ETH_ERR_CONNECT_REFUSED: return "connection refused";
    case ETH_ERR_CONNECT_TIMEOUT: return "connection timed out";
    case ETH_ERR_PEER_CLOSED:     return "peer closed the connection";
    case ETH_ERR_SEND_TIMEOUT:    return "send timed out";
    case ETH_ERR_RX_OVERFLOW:     return "receive overflow, frames dropped";
    case ETH_ERR_CRC:             return "frame CRC error";
    case ETH_ERR_SOCKET_CLOSED:   return "socket closed";
    case ETH_ERR_DHCP_NO_OFFER:   return "no DHCP server answered";
    case ETH_ERR_DHCP_NAK:        return "DHCP server refused";
  }
  return "unknown";
}

// Running totals since begin(). Poll this to notice a link that is technically
// up but losing traffic - the failure mode that otherwise just looks like the
// sketch being slow.
struct EthDiagnostics {
  EthLinkStatus link;
  EthError last_error;

  uint16_t frames_received;
  uint16_t frames_sent;
  uint16_t frames_dropped;      // receive OVERFLOW EVENTS, not frames: the
                                // controller raises one sticky flag however
                                // many frames it discarded, so a single event
                                // can stand for hundreds. Use it to tell a
                                // healthy link from a struggling one, and a
                                // sequence number in your own payload if you
                                // need the true figure.
  uint16_t crc_errors;          // corrupted frames the hardware caught
  uint16_t send_failures;       // timeouts and aborted transmissions
  uint16_t connect_failures;

  EthDiagnostics()
      : last_error(ETH_ERR_NONE), frames_received(0), frames_sent(0),
        frames_dropped(0), crc_errors(0), send_failures(0),
        connect_failures(0) {}

  // True when the link is up and nothing has been lost.
  bool healthy() const {
    return link.up && frames_dropped == 0 && crc_errors == 0 &&
           send_failures == 0;
  }

  // Frames lost for any reason, as a share of everything that should have
  // arrived, in parts per thousand. 0 is perfect, 1000 is total loss.
  uint16_t lossPermille() const {
    const uint32_t lost = static_cast<uint32_t>(frames_dropped) + crc_errors;
    const uint32_t total = lost + frames_received;
    if (total == 0) return 0;
    return static_cast<uint16_t>((lost * 1000ul) / total);
  }
};

}  // namespace niusbus

#endif  // NIUSBUS_NET_H
