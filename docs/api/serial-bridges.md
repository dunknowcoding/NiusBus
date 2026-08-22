# Serial bridges

[← API index](README.md) · [← the book](../README.md)

`niusbus/SerialBridge.h`

A serial-to-Ethernet bridge pipes a UART to a TCP or UDP socket. In normal
operation you do not talk to it at all — you write bytes and they come out of
the network. What you need is a way to *configure* it from the MCU instead of
from a Windows utility, which is what this file is for: building fifty units, or
letting a device reconfigure itself in the field.

Both families share [`TextCommandSession`](#textcommandsession), so the plumbing
is the same and only the command vocabulary differs.

- [WizS2E](#wizs2e) — WIZ750SR, W5500S2E-S1, WIZ550S2E
- [UsrTcp232](#usrtcp232) — USR-TCP232-T2 and relatives
- [TextCommandSession](#textcommandsession)

---

## WizS2E

```cpp
WizS2E wiz(Stream& stream, uint32_t baud);
```

| Parameter | Type | Meaning |
| --- | --- | --- |
| `stream` | `Stream&` | The UART, which you open yourself. |
| `baud` | `uint32_t` | The same rate again, for the session's timing. |

```cpp
Serial1.begin(9600);
WizS2E wiz(Serial1, 9600);
```

Two-letter commands, one per line: the bare pair reads a setting, the pair
followed by a value writes it.

### Getting into command mode

#### `Status enterCommandMode(uint32_t guard_ms = 600)`

Sends `+++` with a quiet line either side.

**Returns** — `NB_OK`; `NB_TIMEOUT` or `NB_PROTOCOL_ERROR` if the module did not
answer.

The module needs the line silent for a moment before and after the escape
sequence. If it is busy forwarding traffic when you send it, it treats `+++` as
ordinary payload and pushes it out to the network instead.

**Pulling `CFGn` low at power-up is far more reliable** — the module then never
enters data mode at all. Use it if you have the pin.

#### `Status exitCommandMode()`

### Identity

| Signature | Description |
| --- | --- |
| `Status macAddress(char* out, size_t capacity)` | |
| `Status firmwareVersion(char* out, size_t capacity)` | |
| `Status productName(char* out, size_t capacity)` | |
| `Status operatingStatus(char* out, size_t capacity)` | |

Each writes a NUL-terminated string into `out`, truncated to `capacity`.

```cpp
char reply[48];
if (wiz.productName(reply, sizeof(reply)) == NB_OK) Serial.println(reply);
```

### Network

| Signature | Description |
| --- | --- |
| `Status setNetworkMode(WizNetworkMode mode)` | `WIZ_TCP_CLIENT`, `WIZ_TCP_SERVER`, `WIZ_TCP_MIXED`, `WIZ_UDP`. |
| `Status networkMode(char* out, size_t capacity)` | |
| `Status setIpMode(WizIpMode mode)` | `WIZ_STATIC_IP` or `WIZ_DHCP`. |
| `Status enableDhcp()` | |
| `Status setLocalIp(const char* dotted)` | `"192.168.1.60"`. |
| `Status localIp(char* out, size_t capacity)` | |
| `Status setSubnetMask(const char* dotted)` | |
| `Status setGateway(const char* dotted)` | |
| `Status setDnsServer(const char* dotted)` | |
| `Status setLocalPort(uint16_t port)` | |
| `Status setRemoteHost(const char* host)` | For client mode. |
| `Status setRemotePort(uint16_t port)` | |

### Serial side

| Signature | Description |
| --- | --- |
| `Status setBaudRateCode(uint8_t code)` | **An index, not a rate.** Use `wizBaudCode()`. |
| `Status setDataBits(uint8_t code)` · `setParity` · `setStopBits` · `setFlowControl` | |

#### `uint8_t wizBaudCode(uint32_t baud)`

Converts a real baud rate to the index the `BR` command wants.

**Returns** — 0–14, or `0xFF` if the module has no such rate.

```cpp
uint8_t code = wizBaudCode(115200);       // 11
if (code != 0xFF) wiz.setBaudRateCode(code);
```

### Persistence

| Signature | Description |
| --- | --- |
| `Status save()` | |
| `Status reboot()` | |
| `Status factoryReset()` | |

**Settings live in RAM until `save()`.** Reboot without it and the whole session
is thrown away, silently, with every call having returned `NB_OK`.

#### `Status applyStaticConfiguration(const char* ip, const char* subnet, const char* gateway, WizNetworkMode mode, uint16_t local_port)`

Does the lot and makes it stick: static mode, the three addresses, the network
mode, the port, then save and reboot.

```cpp
wiz.applyStaticConfiguration("192.168.1.60", "255.255.255.0", "192.168.1.1",
                             WIZ_TCP_SERVER, 5000);
```

The module reboots, so give it a couple of seconds before expecting traffic.

---

## UsrTcp232

```cpp
UsrTcp232 usr(Stream& stream, uint32_t baud);
```

AT-style commands: `AT+NAME` reads, `AT+NAME=value` writes.

### `Status enterCommandMode()`

Sends `+++`, then the single letter `a`; the module answers `a+ok`. Both halves
have to land inside its escape window, so this occasionally needs a second
attempt.

**Returns** — `NB_OK`; `NB_TIMEOUT`; `NB_PROTOCOL_ERROR` if it answered
something else.

### Commands

| Signature | Description |
| --- | --- |
| `Status exitCommandMode()` | |
| `Status macAddress(char* out, size_t capacity)` | |
| `Status moduleName(char* out, size_t capacity)` | |
| `Status version(char* out, size_t capacity)` | |
| `Status setEcho(bool on)` | |
| `Status enableDhcp()` | |
| `Status setStaticAddress(const char* ip, const char* subnet, const char* gateway)` | |
| `Status setDnsServer(const char* dotted)` | |
| `Status setSocket(UsrSocketMode mode, const char* remote_host, uint16_t port)` | `USR_TCP_SERVER`, `USR_TCP_CLIENT`, `USR_UDP_SERVER`, `USR_UDP_CLIENT`. Pass `0` for `remote_host` in server mode. |
| `Status setUart(uint32_t baud, uint8_t data_bits, uint8_t stop_bits, UsrParity parity, UsrFlowControl flow)` | A real baud rate here, not an index. |
| `Status socketStatus(char* out, size_t capacity)` | |
| `Status restart()` | |
| `Status factoryReset()` | |

```cpp
enum UsrParity      : uint8_t { USR_PARITY_NONE, USR_PARITY_ODD, USR_PARITY_EVEN,
                                USR_PARITY_MARK, USR_PARITY_SPACE };
enum UsrFlowControl : uint8_t { USR_FLOW_NONE, USR_FLOW_XON_XOFF,
                                USR_FLOW_RTS_CTS };
enum UsrSocketMode  : uint8_t { USR_TCP_SERVER, USR_TCP_CLIENT,
                                USR_UDP_SERVER, USR_UDP_CLIENT };
```

```cpp
usr.enableDhcp();
usr.setUart(9600, 8, 1, USR_PARITY_NONE, USR_FLOW_NONE);
usr.setSocket(USR_TCP_SERVER, 0, 5000);
usr.restart();
```

Unlike the WIZnet modules, USR firmware commits each setting immediately;
`restart()` only reboots into the new configuration.

---

## TextCommandSession

The shared machinery. Both classes above derive from it, and you can use it
directly for a module neither covers.

| Signature | Description |
| --- | --- |
| `Status sendLine(const char* command)` | Sends the text followed by CR LF. |
| `Status sendRaw(ConstBuffer payload)` | No line ending — for `+++` and other escapes. |
| `Status readLine(char* line, size_t capacity, uint32_t timeout_ms = 1000)` | One CR- or LF-terminated line, always NUL-terminated. Blank lines are skipped, because most of these modules pad their answers. |
| `Status query(const char* command, char* reply, size_t capacity, uint32_t timeout_ms = 1000)` | Send, then read one line. |
| `Status expect(const char* command, const char* expected, uint32_t timeout_ms = 1000)` | Send, then check the reply contains `expected`. `NB_PROTOCOL_ERROR` if not. |
| `void discardInput()` | |
| `static bool contains(const char* haystack, const char* needle)` | |
| `const SerialPort& port() const` | |

```cpp
TextCommandSession session(platform::serialPort(Serial1, 9600));
char reply[64];
session.query("AT+VER", reply, sizeof(reply));
```

Every call here reads what the module actually said, so a sketch can tell
"configured" from "shouted into the void" — which is the whole reason to
configure these things from code rather than by hand.
