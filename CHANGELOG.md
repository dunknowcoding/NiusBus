# Changelog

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
