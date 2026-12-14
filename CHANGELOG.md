# Changelog

## 0.2.2

- Enforce MCP2515 bit segment and resynchronization constraints. Reject
  8 MHz / 1 Mbps before accessing SPI. Report timing only after initialization.
- Validate register saves and restoration in MCP2515 and W5500 self-tests.
  Report SPI errors during MAC and link checks. Stop after failed W5500 headers.
- Add selectable example clocks, hardware probe builds and host fault injection.

## 0.2.1

Preserve Modbus TCP request identity across retries and reject invalid lengths on 16-bit targets. Update TWAI callbacks, WIZ850io documentation and version reporting.

## 0.2.0

- Adds a bounded ESP32 on-chip TWAI classic-CAN backend with fixed queues,
  acceptance filtering, retained diagnostics, and explicit bus-off recovery.
- Validates standard and extended identifiers, payload length, and remote-frame
  shape before any supported classic-CAN controller transmits a frame.
- Adds an ESP32 TWAI example and composition guidance for non-blocking service
  loops and application-sized queues.

## 0.1.0

Initial public release with MCP2515, MCP2518FD, RS-485/Modbus, Ethernet, and
serial-bridge drivers.
