# Ethernet

[← API index](README.md) · [← the book](../README.md)

`niusbus/Net.h`, `niusbus/W5500.h`, `niusbus/Enc28j60.h`

Two chips that both say "Ethernet" on the listing and are not remotely the same
thing:

| | W5500 | ENC28J60 |
| --- | --- | --- |
| What it is | The whole TCP/IP stack in hardware | A MAC and a PHY, nothing more |
| You get | Eight sockets, TCP, UDP, DHCP, ARP, ICMP | Raw Ethernet frames |
| Speed | 100 Mbps full duplex | 10 Mbps half duplex |
| RAM cost on the MCU | Almost none | Whatever a frame needs |
| Use it when | You want sockets | You want frames, or you are feeding uIP |

Both share the address and diagnostic types below.

- [Addresses](#addresses)
- [W5500](#w5500) · [Sockets](#w5500socket) · [DHCP](#dhcp)
- [Enc28j60](#enc28j60)
- [Diagnostics](#diagnostics)

---

## Addresses

```cpp
struct Ipv4 {
  uint8_t octets[4];
  Ipv4();                                             // 0.0.0.0
  Ipv4(uint8_t a, uint8_t b, uint8_t c, uint8_t d);
  bool operator==(const Ipv4& other) const;
  bool isZero() const;
};

struct MacAddress {
  uint8_t bytes[6];
  MacAddress();                                       // 00:00:00:00:00:00
  MacAddress(uint8_t a, ..., uint8_t f);
  bool operator==(const MacAddress& other) const;
};
```

One `MacAddress` type serves both drivers.

### `MacAddress localMac(uint8_t a, uint8_t b, uint8_t c, uint8_t d)`

Invents an address that is safe to use: the locally-administered bit is set and
the multicast bit is clear, so no manufacturer will ever be assigned it.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `a`–`d` | `uint8_t` | Four digits of your own choosing. |

**Returns** — `02:a:b:c:d:01`.

```cpp
MacAddress mac = localMac(0xA1, 0xB2, 0xC3, 0x01);
```

**Change the digits on every board you build.** Two devices with the same
address on one segment break both of them, intermittently and confusingly.

### `MacAddress broadcastMac()` · `Ipv4 broadcastIp()`

`ff:ff:ff:ff:ff:ff` and `255.255.255.255`.

### `NetworkConfig staticNetwork(const MacAddress& mac, const Ipv4& ip, const Ipv4& gateway, const Ipv4& subnet = Ipv4(255,255,255,0))`

| Parameter | Type | Meaning |
| --- | --- | --- |
| `mac` | `const MacAddress&` | This board's hardware address. |
| `ip` | `const Ipv4&` | The address to claim. |
| `gateway` | `const Ipv4&` | The router. |
| `subnet` | `const Ipv4&` | The netmask. |

---

## W5500

```cpp
W5500 eth(uint8_t cs_pin,
          uint8_t reset_pin = NB_NO_PIN,
          uint8_t int_pin = NB_NO_PIN,
          SPIClass* spi = &SPI,
          uint32_t spi_hz = 14000000);
```

| Parameter | Type | Meaning |
| --- | --- | --- |
| `cs_pin` | `uint8_t` | The pin wired to `SCS`. |
| `reset_pin` | `uint8_t` | The pin wired to `RST`, active LOW. Worth wiring: it makes reset reliable. |
| `int_pin` | `uint8_t` | The pin wired to `INT`, active LOW. |
| `spi_hz` | `uint32_t` | The chip is rated far higher, but 14 MHz is as fast as jumper wires reliably manage. |

### `Status begin(const MacAddress& mac, const Ipv4& ip, const Ipv4& gateway, const Ipv4& subnet = Ipv4(255,255,255,0))`

Starts SPI, resets the chip, verifies it answered, and applies a static address.

**Returns** — `NB_OK`; `NB_DEVICE_NOT_FOUND` when the version register does not
read `0x04`, which means the SPI link is not working — check `SCS`, and that
MISO and MOSI are not swapped.

```cpp
Status status = eth.begin(localMac(0xA1, 0xB2, 0xC3, 0x01),
                          Ipv4(192, 168, 1, 50),
                          Ipv4(192, 168, 1, 1));
```

### `Status begin(const NetworkConfig& config)`

### `Status beginDhcp(const MacAddress& mac, DhcpLease* lease, uint32_t timeout_ms = 15000)`

A complete four-way exchange: DISCOVER, wait for an OFFER, REQUEST the offered
address, wait for the ACK.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `mac` | `const MacAddress&` | A unique address. |
| `lease` | `DhcpLease*` | Filled in on success. |
| `timeout_ms` | `uint32_t` | The **whole exchange**, not one message. |

```cpp
struct DhcpLease {
  Ipv4     ip, subnet, gateway, dns, server;
  uint32_t lease_seconds;
};
```

```cpp
DhcpLease lease;
if (eth.beginDhcp(localMac(0xA1, 0xB2, 0xC3, 0x01), &lease) == NB_OK) {
  Serial.println(lease.ip.octets[3]);
}
```

The exchange is assembled straight into the chip's transmit buffer and the
replies are scanned in place, so it costs about 80 bytes of stack rather than
the 548 a DHCP frame would otherwise need — which is what makes it usable on an
Uno at all.

`lease_seconds` is how long the address is yours. Renewing before it runs out is
the sketch's job; this call does not do it for you.

### Link

| Signature | Description |
| --- | --- |
| `bool linkUp() const` | Carrier present. |
| `Status linkStatus(EthLinkStatus* out) const` | Also speed and duplex. |
| `Status waitForLink(uint32_t timeout_ms = 5000)` | Blocks until carrier. A fresh board takes a second or two to negotiate, so calling this before anything else saves a lot of confusion. |

```cpp
struct EthLinkStatus { bool up; bool full_duplex; bool speed_100m; };
```

### Reliability

The reset defaults are WIZnet's: retry every 200 ms, eight times, so a send into
a hole takes 1.6 seconds to fail. That is a long time in a control loop, and far
longer than a quiet wired segment needs.

#### `Status setRetryPolicy(uint16_t timeout_ms, uint8_t count)`

| Parameter | Type | Meaning |
| --- | --- | --- |
| `timeout_ms` | `uint16_t` | 1-6553. How long the chip waits for an acknowledgement before retransmitting. |
| `count` | `uint8_t` | 0-255. Attempts before giving up. Total time to failure is `timeout_ms x (count + 1)`. |

```cpp
eth.driver().setRetryPolicy(50, 3);      // fail in 200 ms, not 1.6 seconds
```

#### `Status setKeepAlive(uint8_t socket, uint16_t seconds)`

Sends a TCP keepalive probe after `seconds` of silence, so a peer that vanished
without a FIN is noticed instead of leaving the socket wedged open. 0 disables
it, which is the reset default. The register counts in five-second units, so the
value is rounded down.

#### `Status setSocketBufferSizes(const uint8_t* sizes_kb)`

Divides the chip's 16 KB of transmit and 16 KB of receive buffer between the
eight sockets.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `sizes_kb` | `const uint8_t*` | Eight entries, each 0, 1, 2, 4, 8 or 16, summing to at most 16. A socket given 0 cannot be used. |

Two sockets at 8 KB each move bulk data far better than eight at 2 KB.

**Call it while every socket is closed**, normally right after `begin()`. The
chip reads these sizes when a socket is opened, so changing them under a live
connection leaves that socket's pointers addressing the wrong part of the
buffer.

```cpp
const uint8_t sizes[8] = {8, 8, 0, 0, 0, 0, 0, 0};
eth.driver().setSocketBufferSizes(sizes);
```

**Returns** - `NB_INVALID_ARGUMENT` for a size that is not one of the allowed
values, `NB_BUFFER_TOO_SMALL` if the total exceeds 16.

### Interrupts

| Signature | Description |
| --- | --- |
| `Status enableSocketInterrupts(uint8_t socket_mask)` | Which sockets may raise `INT`. Bit 0 is socket 0. |
| `Status enableSocketEvents(uint8_t socket, uint8_t mask)` | Which events on one socket. |
| `Status pendingSocketInterrupts(uint8_t* socket_mask) const` | Which sockets are asserting - read this first in an ISR. |
| `Status socketEvents(uint8_t socket, uint8_t* events) const` | |
| `Status clearSocketEvents(uint8_t socket, uint8_t events)` | Events latch; write back the bits you handled. |
| `bool interruptAsserted() const` | True while `INT` is low, if you wired it. |

Event bits: `W5500_IR_CONNECTED`, `W5500_IR_DISCONNECTED`, `W5500_IR_RECEIVED`,
`W5500_IR_TIMEOUT`, `W5500_IR_SEND_OK`.

### Debugging

| Signature | Description |
| --- | --- |
| `Status probe(ProbeVisitor visit, void* context, uint8_t socket = 0xFF) const` | Common registers, plus one socket's block. |
| `Status selfTest(SelfTestResult* out)` | Wiring, SPI link, write-back, MAC set, carrier. |

See [debugging probes](probe.md).

### Sockets, on the driver

Eight, numbered 0–7. Reached through `eth.driver()`.

| Signature | Description |
| --- | --- |
| `Status openTcp(uint8_t socket, uint16_t local_port = 0)` | Port 0 allocates an ephemeral one from the dynamic range. A TCP socket with source port 0 never completes a handshake, so this default matters. |
| `Status openUdp(uint8_t socket, uint16_t local_port)` | |
| `Status connect(uint8_t socket, const Ipv4& ip, uint16_t port, uint32_t timeout_ms = 5000)` | |
| `Status listen(uint8_t socket, uint16_t local_port)` | Then poll `socketState` for `SOCKET_ESTABLISHED`. |
| `Status socketState(uint8_t socket, W5500SocketState* state) const` | |
| `Status remoteEndpoint(uint8_t socket, Ipv4* ip, uint16_t* port) const` | Who connected. |
| `bool established(uint8_t socket) const` | |
| `Status disconnect(uint8_t socket, uint32_t timeout_ms = 1000)` | Graceful: sends FIN. |
| `Status closeSocket(uint8_t socket)` | Immediate. Safe on UDP, which has nothing to shut down. |
| `Status send(uint8_t socket, ConstBuffer payload, uint32_t timeout_ms = 5000)` | Waits for the chip to confirm, so back-to-back sends cannot race. |
| `Status available(uint8_t socket, uint16_t* count) const` | Reads the counter until two reads agree, as the datasheet requires. |
| `Status receive(uint8_t socket, MutableBuffer buffer, size_t* bytes_read)` | |
| `Status peek(uint8_t socket, uint16_t offset, uint8_t* data, uint16_t length) const` | Look without consuming — inspect a header before deciding how much to take. |
| `Status consume(uint8_t socket, uint16_t length)` | Drop bytes from the front. |

```cpp
enum W5500SocketState : uint8_t {
  SOCKET_CLOSED, SOCKET_INIT, SOCKET_LISTEN, SOCKET_SYN_SENT,
  SOCKET_SYN_RECEIVED, SOCKET_ESTABLISHED, SOCKET_FIN_WAIT, SOCKET_CLOSING,
  SOCKET_TIME_WAIT, SOCKET_CLOSE_WAIT, SOCKET_LAST_ACK, SOCKET_UDP,
  SOCKET_MACRAW
};
```

`SOCKET_CLOSE_WAIT` means the client sent FIN and it is your turn to finish the
shutdown — call `disconnect()`. `const char* toString(W5500SocketState)`
renders any of them.

### UDP

| Signature | Description |
| --- | --- |
| `Status sendTo(uint8_t socket, const Ipv4& destination, uint16_t port, ConstBuffer payload, uint32_t timeout_ms = 2000)` | |
| `Status peekDatagram(uint8_t socket, Ipv4* source, uint16_t* port, uint16_t* payload_size) const` | Who sent it and how big, without removing it. |
| `Status peekDatagramPayload(uint8_t socket, uint16_t offset, uint8_t* data, uint16_t length) const` | |
| `Status discardDatagram(uint8_t socket)` | |
| `Status receiveFrom(uint8_t socket, MutableBuffer buffer, size_t* bytes_read, Ipv4* source, uint16_t* port)` | |

The chip prefixes every received datagram with an eight-byte header — source IP,
source port, payload length — which these calls handle for you.

---

## W5500Socket

A [`FullDuplexTransport`](adapters.md#fullduplextransport) view of one socket,
so [`ModbusTcpClient`](modbus.md#modbustcpclient) takes it directly.

```cpp
W5500Socket socket;                       // or W5500Socket(driver, index)
socket.attach(eth.driver(), 0);
```

| Signature | Description |
| --- | --- |
| `void attach(W5500Driver& driver, uint8_t index)` | |
| `Status connect(const Ipv4& ip, uint16_t port, uint32_t timeout_ms = 5000)` | Opens with an ephemeral source port, then connects. |
| `Status listen(uint16_t local_port)` | |
| `Status close()` | |
| `bool connected() const` | |
| `Status write(ConstBuffer payload)` | |
| `Status readSome(MutableBuffer payload, size_t* bytes_read)` | Whatever has arrived. `NB_NO_DATA` if nothing. |
| `Status readExactly(MutableBuffer payload, uint32_t timeout_ms)` | All of it, or `NB_TIMEOUT`. |
| `uint16_t available() const` | |
| `uint8_t index() const` · `W5500Driver* driver() const` | |

```cpp
socket.connect(Ipv4(192, 168, 1, 100), 502);
socket.write(ConstBuffer(request, length));

uint8_t reply[64];
size_t received = 0;
socket.readSome(MutableBuffer(reply, sizeof(reply)), &received);
```

---

## Enc28j60

```cpp
Enc28j60 enc(uint8_t cs_pin,
             uint8_t reset_pin = NB_NO_PIN,
             uint8_t int_pin = NB_NO_PIN,
             SPIClass* spi = &SPI,
             uint32_t spi_hz = 8000000);
```

**This chip has no TCP/IP.** It moves Ethernet frames. That makes it right for a
private protocol between boards, for watching traffic, for wake-on-LAN, and for
feeding an external stack such as uIP — and wrong if you want sockets without
writing one.

It is also 3.3 V and draws around 180 mA, which an Uno's on-board regulator
cannot supply.

### `Status begin(const MacAddress& mac, const Enc28j60Filter& filter = Enc28j60Filter())`

```cpp
struct Enc28j60Filter {
  bool unicast;      // default true  - frames addressed to us
  bool broadcast;    // default true
  bool multicast;    // default false
  bool promiscuous;  // default false - everything, filter off
  bool require_crc;  // default true
};
```

Leave `multicast` and `promiscuous` off unless you need them. A busy office
network will otherwise flood an 8-bit MCU with frames it has no use for.

**Returns** — `NB_OK`; `NB_DEVICE_NOT_FOUND` if the revision register reads 0 or
0xFF, which means the SPI link is not working or the board is not properly
powered.

### Sending

#### `Status sendFrame(ConstBuffer frame, uint32_t timeout_ms = 100)`

A complete frame: 6 bytes destination MAC, 6 bytes source MAC, 2 bytes
EtherType, then the payload. The chip appends the CRC and pads short frames to
60 bytes.

#### `Status sendFrame(const MacAddress& destination, const MacAddress& source, uint16_t ether_type, ConstBuffer payload)`

Builds the 14-byte header for you.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `destination` | `const MacAddress&` | Who it is for, or `broadcastMac()`. |
| `source` | `const MacAddress&` | Normally this board's own address. |
| `ether_type` | `uint16_t` | ≥ 0x0600 identifies a protocol. **0x88B5 and 0x88B6 are reserved by the IEEE for private experimental use** — use those for your own protocol rather than squatting on someone else's number. |
| `payload` | `ConstBuffer` | The data. |

```cpp
enc.driver().sendFrame(broadcastMac(), our_mac, 0x88B5,
                       ConstBuffer(payload, sizeof(payload)));
```

### Receiving

| Signature | Description |
| --- | --- |
| `uint8_t packetsWaiting() const` | How many frames are queued in the chip. |
| `bool available() const` | |
| `Status receiveFrame(MutableBuffer buffer, size_t* bytes_read)` | Copies the next frame, minus the CRC. |
| `Status dropFrame()` | Discard without copying. |

**Returns from `receiveFrame`** — `NB_OK`; `NB_NO_DATA` nothing queued;
`NB_CRC_MISMATCH` the frame was corrupt (and is dropped);
`NB_BUFFER_TOO_SMALL` it will not fit (and is dropped, so the queue keeps
moving); `NB_FRAME_ERROR` the chip's buffer state is corrupt, which the driver
recovers from by restarting the receiver.

```cpp
uint8_t frame[128];
size_t length = 0;
if (enc.receiveFrame(frame, sizeof(frame), &length) == NB_OK && length >= 14) {
  // frame[0..5]   destination MAC
  // frame[6..11]  source MAC
  // frame[12..13] EtherType
  // frame[14..]   payload
}
```

### Other calls

| Signature | Description |
| --- | --- |
| `uint8_t revision() const` | Silicon revision, 1–7. |
| `bool linkUp() const` · `Status waitForLink(uint32_t timeout_ms = 5000)` | |
| `Status setMac(const MacAddress& mac)` · `Status mac(MacAddress* out) const` | |
| `Status setLedMode(uint16_t phlcon)` | Default `0x3476`. `0x0880` turns both LEDs off. |
| `Status restartReceiver()` | Clears an overflow and starts again. |
| `bool interruptAsserted() const` | |
| `Status readControlRegister` / `writeControlRegister` / `readPhy` / `writePhy` | Raw access. |
| `Status probe(ProbeVisitor visit, void* context) const` | Register dump. |
| `Status selfTest(SelfTestResult* out)` | Wiring, SPI link, clock ready, write-back, carrier. |

The driver works around the two ENC28J60 errata that actually bite: it resets
the transmit block before every frame, and it never leaves an even value in the
receive read pointer. Both are the difference between a link that runs for
months and one that stops after an hour.

---

## Diagnostics

Both drivers report through the same type.

### `enum EthError : uint8_t`

| Value | Meaning |
| --- | --- |
| `ETH_ERR_NONE` | |
| `ETH_ERR_LINK_DOWN` | No carrier: cable, switch port, or PHY. |
| `ETH_ERR_ARP_FAILED` | Nothing answered for that IP on this segment. |
| `ETH_ERR_CONNECT_REFUSED` | The host is there, but nothing is listening on that port. |
| `ETH_ERR_CONNECT_TIMEOUT` | No answer at all: wrong address, or a firewall. |
| `ETH_ERR_PEER_CLOSED` | The other end hung up. |
| `ETH_ERR_SEND_TIMEOUT` | The peer stopped acknowledging mid-transfer. |
| `ETH_ERR_RX_OVERFLOW` | Frames were dropped; the MCU is not keeping up. |
| `ETH_ERR_CRC` | A frame arrived corrupted. |
| `ETH_ERR_SOCKET_CLOSED` | The socket was used after teardown. |
| `ETH_ERR_DHCP_NO_OFFER` | No DHCP server answered. |
| `ETH_ERR_DHCP_NAK` | A server answered and refused — usually the address it picked is already taken. |

`const char* toString(EthError error)` renders it.

### `struct EthDiagnostics`

```cpp
EthLinkStatus link;
EthError      last_error;
uint16_t      frames_received;
uint16_t      frames_sent;
uint16_t      frames_dropped;    // receive overflows
uint16_t      crc_errors;
uint16_t      send_failures;
uint16_t      connect_failures;

bool     healthy() const;        // link up and nothing lost
uint16_t lossPermille() const;   // lost frames per thousand expected
```

| Signature | Description |
| --- | --- |
| `Status diagnostics(EthDiagnostics* out)` | On both drivers. |
| `void clearDiagnostics()` | |
| `EthError lastError() const` | |

```cpp
EthDiagnostics health;
if (eth.driver().diagnostics(&health) == NB_OK) {
  Serial.print(health.link.up ? F("up") : F("DOWN"));
  Serial.print(F("  loss "));
  Serial.print(health.lossPermille());
  Serial.print(F("/1000  "));
  Serial.println(toString(health.last_error));
}
```

`lastError()` is often more use than the `Status` the failing call returned:
`NB_TIMEOUT` from `connect()` could be a dead cable or a firewall, and this says
which.
