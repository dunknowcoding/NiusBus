// niusbus/Catalog.h - a reference table of the modules this library drives.
//
// This header is NOT pulled in by <NiusBus.h>. Include it only when a sketch
// wants to look modules up at runtime:  #include <NiusBusCatalog.h>
//
// Everything in the table lives in flash, including the strings, so a full
// 38-entry catalog costs a couple of hundred bytes of RAM on an AVR instead of
// the two kilobytes it would take as ordinary constants. Read an entry with
// load(), and print its text with printText() or copyText().
//
//   niusbus::CatalogEntry entry;
//   if (niusbus::catalogFind("mcp2515-hw184", &entry)) {
//     niusbus::catalogPrintText(Serial, entry.pins);
//   }

#ifndef NIUSBUS_CATALOG_H
#define NIUSBUS_CATALOG_H

#include "Core.h"

#if defined(__AVR__)
#include <avr/pgmspace.h>
#define NIUSBUS_PGM PROGMEM
#else
#define NIUSBUS_PGM
#endif

#if defined(ARDUINO)
#include <Arduino.h>
#endif

namespace niusbus {

// --- Classification ---------------------------------------------------------

enum BusFamily : uint8_t {
  FAMILY_CAN_CONTROLLER,      // its own protocol engine; talks SPI to the MCU
  FAMILY_CAN_TRANSCEIVER,     // physical layer only; needs an MCU with CAN
  FAMILY_CANFD_CONTROLLER,
  FAMILY_CANFD_TRANSCEIVER,
  FAMILY_RS485,
  FAMILY_ETHERNET_MAC,        // raw frames only, no TCP/IP in hardware
  FAMILY_ETHERNET_OFFLOAD,    // the full stack inside the chip
  FAMILY_ETHERNET_PHY,        // RMII/MII PHY for MCUs with an Ethernet MAC
  FAMILY_SERIAL_BRIDGE        // UART in, TCP/UDP out, set up over text commands
};

inline const char* toString(BusFamily family) {
  switch (family) {
    case FAMILY_CAN_CONTROLLER:    return "CAN controller";
    case FAMILY_CAN_TRANSCEIVER:   return "CAN transceiver";
    case FAMILY_CANFD_CONTROLLER:  return "CAN FD controller";
    case FAMILY_CANFD_TRANSCEIVER: return "CAN FD transceiver";
    case FAMILY_RS485:             return "RS-485";
    case FAMILY_ETHERNET_MAC:      return "Ethernet MAC";
    case FAMILY_ETHERNET_OFFLOAD:  return "Ethernet + TCP/IP offload";
    case FAMILY_ETHERNET_PHY:      return "Ethernet PHY";
    case FAMILY_SERIAL_BRIDGE:     return "serial-to-Ethernet bridge";
  }
  return "unknown";
}

enum Logic : uint8_t {
  LOGIC_3V3,            // 3.3 V only - a 5 V MCU needs level shifting
  LOGIC_5V,             // 5 V part
  LOGIC_3V3_TOLERANT,   // 3.3 V core with 5 V tolerant inputs
  LOGIC_DUAL            // works at either supply
};

inline const char* toString(Logic logic) {
  switch (logic) {
    case LOGIC_3V3:          return "3.3 V only";
    case LOGIC_5V:           return "5 V";
    case LOGIC_3V3_TOLERANT: return "3.3 V, 5 V tolerant inputs";
    case LOGIC_DUAL:         return "3.3 V or 5 V";
  }
  return "unknown";
}

// Bit positions in Entry::mcu_mask.
enum McuBit : uint16_t {
  MCU_AVR      = 1u << 0,   // Uno, Nano, Mega, Leonardo
  MCU_MEGA_AVR = 1u << 1,   // Uno WiFi Rev2, Nano Every
  MCU_SAMD     = 1u << 2,   // Zero, MKR, Nano 33 IoT
  MCU_STM32    = 1u << 3,
  MCU_ESP8266  = 1u << 4,
  MCU_ESP32    = 1u << 5,
  MCU_RP2040   = 1u << 6,
  MCU_TEENSY4  = 1u << 7,
  MCU_RENESAS  = 1u << 8,   // Uno R4
  MCU_NRF52    = 1u << 9    // Nano 33 BLE
};

// Any MCU with an SPI peripheral, which is all of them.
static const uint16_t MCU_ANY = 0x03FFu;
// Only the parts with a CAN controller built in.
static const uint16_t MCU_WITH_CAN = MCU_STM32 | MCU_ESP32 | MCU_TEENSY4 | MCU_RENESAS;
// Only the parts with a CAN FD controller built in.
static const uint16_t MCU_WITH_CANFD = MCU_STM32 | MCU_TEENSY4;
// Only the parts with an Ethernet MAC that can drive an RMII PHY.
static const uint16_t MCU_WITH_RMII = MCU_ESP32 | MCU_STM32;

// --- Entry ------------------------------------------------------------------

struct CatalogEntry {
  const char* key;          // stable identifier used by find()
  const char* name;         // what the module is
  const char* silkscreen;   // the marking actually printed on the PCB
  const char* pins;         // header order, exactly as labelled on the board
  const char* driver;       // the NiusBus class that drives it, or "-"
  const char* note;         // the thing that trips people up
  BusFamily family;
  Logic logic;
  uint16_t mcu_mask;
};

// --- The table --------------------------------------------------------------
//
// Silkscreens are transcribed from the boards themselves. Where a seller ships
// the same PCB under several names, the entry is keyed by the marking.

#define NIUSBUS_MODULE_TABLE(X)                                                       \
  /* -- CAN controllers, SPI ------------------------------------------------ */     \
  X(hw184, "mcp2515-hw184", "MCP2515 + TJA1050, 8 MHz", "HW-184",                     \
    "VCC GND CS SO SI SCK INT | H L", "Mcp2515",                                      \
    "5 V only. Check the can: an 8 MHz part configured as 16 MHz runs at half rate.", \
    FAMILY_CAN_CONTROLLER, LOGIC_5V, MCU_ANY)                                  \
  X(hw184_16, "mcp2515-16mhz", "MCP2515 + TJA1050, 16 MHz", "HW-184 / 16.000",        \
    "VCC GND CS SO SI SCK INT | H L", "Mcp2515",                                      \
    "Same PCB as the 8 MHz board. Pass 16000000 as the crystal.",                           \
    FAMILY_CAN_CONTROLLER, LOGIC_5V, MCU_ANY)                                  \
  X(mcp2515_2551, "mcp2515-mcp2551", "MCP2515 + MCP2551", "MCP2515 CAN MODULE",       \
    "VCC GND CS SO SI SCK INT | CANH CANL", "Mcp2515",                                \
    "MCP2551 needs a full 5 V supply; it will not drive the bus from 3.3 V.",         \
    FAMILY_CAN_CONTROLLER, LOGIC_5V, MCU_ANY)                                  \
  X(niren2515, "mcp2515-niren", "NiRen MCP2515 CAN", "NiRen MCP2515_CAN",             \
    "VCC GND CS SO SI SCK INT | H L", "Mcp2515",                                      \
    "Ships terminated: the jumper by the CAN terminal fits the 120 ohm.",             \
    FAMILY_CAN_CONTROLLER, LOGIC_5V, MCU_ANY)                                  \
  X(mcp25625, "mcp25625", "MCP25625 controller + transceiver", "MCP25625",             \
    "VCC GND CS SO SI SCK INT | CANH CANL", "Mcp2515",                                \
    "MCP2515 and a transceiver in one package. Same registers, same driver.",         \
    FAMILY_CAN_CONTROLLER, LOGIC_5V, MCU_ANY)                                         \
  X(can485hat, "rs485-can-hat", "Waveshare RS485 CAN HAT", "RS485 CAN HAT",            \
    "MCP2515 on SPI0 CE0, SP3485 on the PL011 UART", "Mcp2515",                       \
    "12 MHz can on most revisions, not 8 or 16 - read it before setting the rate.",   \
    FAMILY_CAN_CONTROLLER, LOGIC_3V3, MCU_ANY)                                        \
  X(seeedcan, "seeed-can-shield", "Seeed CAN-BUS Shield V2", "CAN-BUS Shield V2.0",   \
    "D9 or D10 CS (jumper), D2 INT, DB9", "Mcp2515",                                  \
    "16 MHz can. The CS jumper ships on D9 on V2 and D10 on V1.",                     \
    FAMILY_CAN_CONTROLLER, LOGIC_5V, MCU_ANY)                                  \
  /* -- CAN FD controllers, SPI --------------------------------------------- */     \
  X(mcp2518_ata, "mcp2518fd-ata6560", "MCP2518FD + ATA6560", "MCP2518FD CANFD",       \
    "VCC GND CS SO SI SCK INT STBY | H L", "Mcp2518fd",                               \
    "STBY must be LOW to transmit. 40 MHz can on almost every clone.",                \
    FAMILY_CANFD_CONTROLLER, LOGIC_3V3_TOLERANT, MCU_ANY)                           \
  X(mcp2517_click, "mcp2517fd-click", "MikroE CAN FD Click", "CAN FD click",          \
    "CS SCK MISO MOSI INT STB | CANH CANL", "Mcp2518fd",                              \
    "MCP2517FD with a 40 MHz can; identical register file to the MCP2518FD.",         \
    FAMILY_CANFD_CONTROLLER, LOGIC_3V3, MCU_ANY)                               \
  /* -- CAN transceivers ----------------------------------------------------- */    \
  X(hvd230, "sn65hvd230", "SN65HVD230 CAN board", "SN65HVD230",                       \
    "3.3V GND RX TX | CANH CANL", "CanTransceiver",                                   \
    "3.3 V. Most boards fix RS with a 10k (marked 103) - slope control, not 1 Mbps.", \
    FAMILY_CAN_TRANSCEIVER, LOGIC_3V3, MCU_WITH_CAN)                          \
  X(tja1050, "tja1050", "TJA1050 CAN transceiver", "TJA1050",                         \
    "VCC GND TXD RXD S | CANH CANL", "CanTransceiver",                                \
    "S HIGH is silent mode. Floating S is why a new board never transmits.",          \
    FAMILY_CAN_TRANSCEIVER, LOGIC_5V, MCU_WITH_CAN)                           \
  X(tja1051, "tja1051", "TJA1051 CAN transceiver", "TJA1051T/3",                      \
    "VCC GND TXD RXD S | CANH CANL", "CanTransceiver",                                \
    "The /3 suffix has a VIO pin for 3.3 V logic against a 5 V bus supply.",          \
    FAMILY_CAN_TRANSCEIVER, LOGIC_DUAL, MCU_WITH_CAN)                         \
  X(mcp2551, "mcp2551", "MCP2551 CAN transceiver", "MCP2551",                         \
    "VCC GND TXD RXD RS | CANH CANL", "CanTransceiver",                               \
    "5 V only, and its RX output is 5 V - do not wire it straight to an ESP32.",      \
    FAMILY_CAN_TRANSCEIVER, LOGIC_5V, MCU_WITH_CAN)                           \
  X(tja1042, "tja1042", "TJA1042 CAN transceiver", "TJA1042T/3",                       \
    "VCC VIO GND TXD RXD STB | CANH CANL", "CanTransceiver",                          \
    "STB is active HIGH. The /3 has a VIO pin for 3.3 V logic on a 5 V bus.",         \
    FAMILY_CAN_TRANSCEIVER, LOGIC_DUAL, MCU_WITH_CAN)                                 \
  X(sit65hvd230, "sit65hvd230", "SIT65HVD230 CAN board", "SIT65HVD230",                \
    "3V3 GND CTX CRX RS | CANH CANL", "CanTransceiver",                               \
    "A common SN65HVD230 clone. Same pins, same RS behaviour, same 3.3 V limit.",     \
    FAMILY_CAN_TRANSCEIVER, LOGIC_3V3, MCU_WITH_CAN)                                  \
  X(mcp2562, "mcp2562", "MCP2562FD CAN FD transceiver", "MCP2562FD",                  \
    "VDD VIO GND TXD RXD STBY | CANH CANL", "CanTransceiver",                         \
    "Good to 5 Mbps. VIO lets a 3.3 V MCU drive a 5 V supplied transceiver.",         \
    FAMILY_CANFD_TRANSCEIVER, LOGIC_DUAL, MCU_WITH_CANFD)                     \
  X(ata6560, "ata6560", "ATA6560 CAN FD transceiver", "ATA6560",                      \
    "VCC GND TXD RXD STB | CANH CANL", "CanTransceiver",                              \
    "STB is active HIGH: pull it LOW or the board stays deaf and mute.",              \
    FAMILY_CANFD_TRANSCEIVER, LOGIC_DUAL, MCU_WITH_CANFD)                     \
  /* -- RS-485 --------------------------------------------------------------- */    \
  X(max485, "max485", "MAX485 TTL to RS-485", "RO RE DE DI",                          \
    "VCC A B GND | RO RE DE DI VCC GND", "Rs485",                                     \
    "5 V only. RE is active LOW; jumper it to DE to save an MCU pin.",                \
    FAMILY_RS485, LOGIC_5V, MCU_ANY)                                          \
  X(hw0519, "hw-0519", "HW-0519 MAX485 board", "HW-0519",                             \
    "VCC A B GND | RO RE DE DI VCC GND", "Rs485",                                     \
    "The MAX485 clone fitted here is often a 3.3 V part despite the 5 V label.",      \
    FAMILY_RS485, LOGIC_5V, MCU_ANY)                                          \
  X(max3485, "max3485", "MAX3485 3.3 V RS-485", "MAX3485",                            \
    "VCC A B GND | RO RE DE DI VCC GND", "Rs485",                                     \
    "Pin-compatible with the MAX485 but runs from 3.3 V. Same DE/RE polarity.",       \
    FAMILY_RS485, LOGIC_3V3, MCU_ANY)                                         \
  X(sp3485, "sp3485", "SP3485 3.3 V RS-485", "SP3485",                                \
    "VCC A B GND | RO RE DE DI VCC GND", "Rs485",                                     \
    "The usual 3.3 V drop-in for the MAX485 on ESP and STM32 boards.",                \
    FAMILY_RS485, LOGIC_3V3, MCU_ANY)                                         \
  X(xy017, "xy-017", "XY-017 automatic RS-485", "XY-017",                             \
    "VCC GND TXD RXD | A B", "Rs485",                                                 \
    "Switches direction itself. No enable pin, so use rs485AutoDirection.",   \
    FAMILY_RS485, LOGIC_DUAL, MCU_ANY)                                        \
  X(xyk485, "xy-k485", "XY-K485 automatic RS-485", "XY-K485",                         \
    "VCC GND TXD RXD | A B", "Rs485",                                                 \
    "Automatic direction with a wider supply range than the XY-017.",                 \
    FAMILY_RS485, LOGIC_DUAL, MCU_ANY)                                        \
  X(max13487, "max13487", "MAX13487E auto-direction RS-485", "MAX13487",              \
    "VCC GND RO DI | A B", "Rs485",                                                   \
    "Automatic direction inside the chip itself, so it works at any baud rate.",      \
    FAMILY_RS485, LOGIC_5V, MCU_ANY)                                                  \
  X(adm2483, "adm2483", "ADM2483 isolated RS-485", "ADM2483",                          \
    "VDD1 GND1 RXD TXD DE | A B GND2", "Rs485",                                       \
    "Magnetically isolated, 2.5 kV. DE is a real pin, so use separate enables.",      \
    FAMILY_RS485, LOGIC_DUAL, MCU_ANY)                                                \
  X(rs485iso, "rs485-isolated", "Isolated RS-485 (B0505S)", "B0505S-1W",              \
    "VCC GND RXD TXD EN | A B GND", "Rs485",                                          \
    "EN behaves like DE and RE tied together. The isolated side has its own GND.",    \
    FAMILY_RS485, LOGIC_DUAL, MCU_ANY)                                        \
  X(ws485_5v, "waveshare-rs485-5v", "Waveshare RS485 Board (5 V)", "TTL TO RS485",    \
    "VCC GND RXD TXD RSE | A B", "Rs485",                                             \
    "RSE is the direction pin; the board also works with RSE left floating.",         \
    FAMILY_RS485, LOGIC_5V, MCU_ANY)                                          \
  X(ws485_iso, "waveshare-rs485-iso", "Waveshare RS485 isolated",                     \
    "TTL TO RS485 (C)", "VCC GND RXD TXD | A B", "Rs485",                             \
    "Automatic direction plus galvanic isolation. No control pin.",                   \
    FAMILY_RS485, LOGIC_DUAL, MCU_ANY)                                        \
  X(ws485_rail, "waveshare-rs485-rail", "Waveshare RS485 DIN rail",                   \
    "RS485 TO TTL (B)", "VCC GND RXD TXD | A B GND", "Rs485",                         \
    "Rail-mount isolated variant. Terminator selected by the on-board switch.",       \
    FAMILY_RS485, LOGIC_DUAL, MCU_ANY)                                        \
  /* -- Ethernet with the stack in hardware ---------------------------------- */    \
  X(w5500lite, "w5500-lite", "W5500 Lite Ethernet", "W5500 Lite",                     \
    "NC INT RST MISO MOSI SCS SCLK GND 3.3V 5V", "W5500",                             \
    "Signals are 5 V tolerant; the 3.3V pin is not. Feed 5 V only to the 5V pin.",    \
    FAMILY_ETHERNET_OFFLOAD, LOGIC_3V3_TOLERANT, MCU_ANY)                           \
  X(usres1, "usr-es1", "USR-ES1 W5500 module", "USR-ES1",                             \
    "NC INT RST MISO MOSI SCS SCLK GND 3.3V 5V", "W5500",                             \
    "Same layout as the W5500 Lite; magnetics can marked HanRun HR911105A.",          \
    FAMILY_ETHERNET_OFFLOAD, LOGIC_3V3_TOLERANT, MCU_ANY)                           \
  X(wiz850io, "wiz850io", "WIZnet WIZ850io", "WIZ850io",                              \
    "3.3V GND RSTn SCSn SCLK MISO MOSI INTn", "W5500",                                \
    "Genuine WIZnet module with the magnetics on board. 3.3 V supply only.",          \
    FAMILY_ETHERNET_OFFLOAD, LOGIC_3V3_TOLERANT, MCU_ANY)                           \
  X(wiz550io, "wiz550io", "WIZnet WIZ550io", "WIZ550io",                              \
    "3.3V GND RSTn SCSn SCLK MISO MOSI INTn RDY", "W5500",                            \
    "WIZ850io plus a factory MAC address and a RDY pin. Wait for RDY after reset.",   \
    FAMILY_ETHERNET_OFFLOAD, LOGIC_3V3_TOLERANT, MCU_ANY)                           \
  X(w5500shield, "w5500-shield", "W5500 Ethernet Shield", "W5500 Ethernet Shield",    \
    "D10 SCS, D11 MOSI, D12 MISO, D13 SCK, D4 SD card CS", "W5500",                   \
    "Pass cs_pin 10. Raise the SD card's D4 high first or it fights for MISO.",       \
    FAMILY_ETHERNET_OFFLOAD, LOGIC_3V3_TOLERANT, MCU_ANY)                             \
  X(wiz550poe, "wiz550io-poe", "WIZnet W5500 PoE module", "WIZ550io PoE",               \
    "3.3V GND RSTn SCSn SCLK MISO MOSI INTn RDY", "W5500",                            \
    "Same silicon behind a PoE front end. Wait for RDY after reset.",                 \
    FAMILY_ETHERNET_OFFLOAD, LOGIC_3V3_TOLERANT, MCU_ANY)                             \
  X(w5100shield, "w5100-shield", "Arduino Ethernet Shield (W5100)", "W5100",          \
    "D10 SCS, D11 MOSI, D12 MISO, D13 SCK, D4 SD card CS", "-",                       \
    "Not driven by NiusBus: the W5100 uses a different SPI framing. Use Ethernet.h.", \
    FAMILY_ETHERNET_OFFLOAD, LOGIC_3V3_TOLERANT, MCU_ANY)                           \
  X(wiz820io, "wiz820io", "WIZnet WIZ820io (W5200)", "WIZ820io",                      \
    "3.3V GND RSTn SCSn SCLK MISO MOSI INTn PWDN", "-",                               \
    "W5200 silicon; its SPI frame differs from the W5500's. Listed for reference.",   \
    FAMILY_ETHERNET_OFFLOAD, LOGIC_3V3_TOLERANT, MCU_ANY)                           \
  /* -- Ethernet MAC only ---------------------------------------------------- */    \
  X(enc28j60, "enc28j60-mini", "ENC28J60 mini Ethernet", "ENC28J60",                  \
    "CLKOUT INT WOL SO SI SCK CS RST VCC GND", "Enc28j60",                            \
    "Raw frames only - no TCP/IP in the chip. 3.3 V; SO output is not 5 V.",          \
    FAMILY_ETHERNET_MAC, LOGIC_3V3, MCU_ANY)                                   \
  X(enc28j60hr, "enc28j60-hr911105a", "ENC28J60 + HR911105A", "HR911105A",            \
    "CLKOUT INT WOL SO SI SCK CS RST VCC GND", "Enc28j60",                            \
    "Same board with the magnetics part number on the silkscreen instead.",           \
    FAMILY_ETHERNET_MAC, LOGIC_3V3, MCU_ANY)                                   \
  X(enc28j60shield, "enc28j60-shield", "ENC28J60 Ethernet Shield", "ENC28J60 SHIELD",  \
    "D10 CS, D11 MOSI, D12 MISO, D13 SCK", "Enc28j60",                                \
    "Shield form of the mini. Still 3.3 V logic and still ~180 mA.",                  \
    FAMILY_ETHERNET_MAC, LOGIC_3V3, MCU_ANY)                                          \
  X(lan8720, "lan8720", "LAN8720 RMII PHY", "LAN8720",                                \
    "TX1 TX0 TXEN RX0 RX1 CRS MDIO MDC nINT/REFCLK", "-",                             \
    "Needs an MCU with an Ethernet MAC. Not an SPI device; listed for reference.",    \
    FAMILY_ETHERNET_PHY, LOGIC_3V3, MCU_WITH_RMII)                                  \
  /* -- Serial-to-Ethernet bridges ------------------------------------------- */    \
  X(usrt2, "usr-tcp232-t2", "USR-TCP232-T2", "USR-TCP232-T2",                         \
    "VCC GND TXD RXD RST CFG | RJ45", "UsrTcp232",                                    \
    "AT command mode: send +++ then a, wait for the module to answer ok.",            \
    FAMILY_SERIAL_BRIDGE, LOGIC_DUAL, MCU_ANY)                                 \
  X(usrt24, "usr-tcp232-t24", "USR-TCP232-T24", "USR-TCP232-T24",                     \
    "VCC GND TXD RXD RST CFG RLD | RJ45", "UsrTcp232",                                \
    "Adds a reload pin; hold RLD low for 5 s for a factory reset.",                   \
    FAMILY_SERIAL_BRIDGE, LOGIC_DUAL, MCU_ANY)                                 \
  X(usrk7, "usr-k7", "USR-K7 serial to Ethernet", "USR-K7",                            \
    "3.3V GND TXD RXD RST CFG RLD | RJ45", "UsrTcp232",                               \
    "Same AT command set as the TCP232 range, in a smaller module.",                  \
    FAMILY_SERIAL_BRIDGE, LOGIC_3V3, MCU_ANY)                             \
  X(wiz750sr, "wiz750sr", "WIZnet WIZ750SR", "WIZ750SR",                              \
    "3.3V GND TXD RXD RSTn CFGn HW_TRIG", "WizS2E",                                   \
    "Pull CFGn low at power-up to boot straight into command mode.",                  \
    FAMILY_SERIAL_BRIDGE, LOGIC_3V3, MCU_ANY)                                  \
  X(wiz750sr485, "wiz750sr-485", "WIZ750SR-485", "WIZ750SR-485",                      \
    "3.3V GND A B RSTn CFGn HW_TRIG", "WizS2E",                                       \
    "RS-485 on the serial side; the module handles its own direction control.",       \
    FAMILY_SERIAL_BRIDGE, LOGIC_DUAL, MCU_ANY)                                 \
  X(w5500s2e, "w5500s2e-s1", "WIZnet W5500S2E-S1", "W5500S2E-S1",                     \
    "5V GND TXD RXD RSTn CFGn | RJ45", "WizS2E",                                      \
    "Same two-letter command set as the WIZ750SR, in a boxed RJ45 form factor.",      \
    FAMILY_SERIAL_BRIDGE, LOGIC_DUAL, MCU_ANY)                                 \
  X(wiz550z1, "wiz550s2e-z1", "WIZnet WIZ550S2E-Z1", "WIZ550S2E-Z1",                  \
    "3.3V GND TXD RXD RSTn CFGn", "WizS2E",                                           \
    "Module-only variant meant to be soldered down. Command set unchanged.",          \
    FAMILY_SERIAL_BRIDGE, LOGIC_3V3, MCU_ANY)

// Declare the strings first, then the table that points at them. Both end up in
// flash, which is the whole point of the exercise.
#define NIUSBUS_DECLARE_STRINGS(id, key, name, silk, pins, driver, note, fam, lvl, \
                                mcus)                                              \
  static const char id##_key[] NIUSBUS_PGM = key;                                  \
  static const char id##_name[] NIUSBUS_PGM = name;                                \
  static const char id##_silk[] NIUSBUS_PGM = silk;                                \
  static const char id##_pins[] NIUSBUS_PGM = pins;                                \
  static const char id##_drv[] NIUSBUS_PGM = driver;                               \
  static const char id##_note[] NIUSBUS_PGM = note;

NIUSBUS_MODULE_TABLE(NIUSBUS_DECLARE_STRINGS)

#define NIUSBUS_TABLE_ROW(id, key, name, silk, pins, driver, note, fam, lvl, mcus) \
  {id##_key, id##_name, id##_silk, id##_pins, id##_drv, id##_note, fam, lvl, mcus},

static const CatalogEntry kEntries[] NIUSBUS_PGM = {NIUSBUS_MODULE_TABLE(NIUSBUS_TABLE_ROW)};

#undef NIUSBUS_DECLARE_STRINGS
#undef NIUSBUS_TABLE_ROW

// --- Access -----------------------------------------------------------------

inline size_t catalogCount() { return sizeof(kEntries) / sizeof(kEntries[0]); }

// Copies one entry out of flash. The pointers it contains still point into
// flash, so read them with copyText() or printText() rather than dereferencing.
inline bool catalogLoad(size_t index, CatalogEntry* out) {
  if (out == 0 || index >= catalogCount()) return false;
#if defined(__AVR__)
  memcpy_P(out, &kEntries[index], sizeof(CatalogEntry));
#else
  *out = kEntries[index];
#endif
  return true;
}

// Copies a catalog string into RAM, always NUL-terminating. Returns the number
// of characters written, not counting the terminator.
inline size_t catalogCopyText(const char* text, char* buffer, size_t capacity) {
  if (buffer == 0 || capacity == 0) return 0;
  if (text == 0) { buffer[0] = '\0'; return 0; }
  size_t written = 0;
  while (written + 1u < capacity) {
#if defined(__AVR__)
    const char value = static_cast<char>(pgm_read_byte(text + written));
#else
    const char value = text[written];
#endif
    if (value == '\0') break;
    buffer[written++] = value;
  }
  buffer[written] = '\0';
  return written;
}

// Compares a catalog string against an ordinary RAM string.
inline bool catalogTextEquals(const char* text, const char* other) {
  if (text == 0 || other == 0) return false;
  for (size_t i = 0;; ++i) {
#if defined(__AVR__)
    const char value = static_cast<char>(pgm_read_byte(text + i));
#else
    const char value = text[i];
#endif
    if (value != other[i]) return false;
    if (value == '\0') return true;
  }
}

inline bool catalogFind(const char* key, CatalogEntry* out) {
  CatalogEntry entry;
  for (size_t i = 0; i < catalogCount(); ++i) {
    if (!catalogLoad(i, &entry)) return false;
    if (catalogTextEquals(entry.key, key)) {
      if (out) *out = entry;
      return true;
    }
  }
  return false;
}

inline bool catalogSupports(const CatalogEntry& entry, McuBit mcu) {
  return (entry.mcu_mask & static_cast<uint16_t>(mcu)) != 0u;
}

// The MCU family this sketch is being compiled for, so a catalog listing can
// mark the entries that will actually work here.
inline McuBit catalogThisMcu() {
#if defined(TEENSYDUINO)
  return MCU_TEENSY4;
#elif defined(ARDUINO_ARCH_RP2040)
  return MCU_RP2040;
#elif defined(ARDUINO_ARCH_ESP32)
  return MCU_ESP32;
#elif defined(ARDUINO_ARCH_ESP8266)
  return MCU_ESP8266;
#elif defined(ARDUINO_ARCH_STM32)
  return MCU_STM32;
#elif defined(ARDUINO_ARCH_SAMD)
  return MCU_SAMD;
#elif defined(ARDUINO_ARCH_RENESAS) || defined(ARDUINO_ARCH_RENESAS_UNO)
  return MCU_RENESAS;
#elif defined(ARDUINO_ARCH_NRF52) || defined(ARDUINO_ARCH_MBED_NANO)
  return MCU_NRF52;
#elif defined(__AVR_ATmega4809__) || defined(ARDUINO_ARCH_MEGAAVR)
  return MCU_MEGA_AVR;
#else
  return MCU_AVR;
#endif
}

#if defined(ARDUINO)

// Prints a catalog string without copying it into RAM first.
inline void catalogPrintText(Print& out, const char* text) {
  if (text == 0) return;
  for (size_t i = 0;; ++i) {
#if defined(__AVR__)
    const char value = static_cast<char>(pgm_read_byte(text + i));
#else
    const char value = text[i];
#endif
    if (value == '\0') break;
    out.write(value);
  }
}

// Prints one entry as a short block. Handy in a bring-up sketch.
inline void catalogPrintEntry(Print& out, const CatalogEntry& entry) {
  catalogPrintText(out, entry.name);
  out.print(F("  ["));
  catalogPrintText(out, entry.key);
  out.println(F("]"));

  out.print(F("  silkscreen : "));
  catalogPrintText(out, entry.silkscreen);
  out.println();

  out.print(F("  pins       : "));
  catalogPrintText(out, entry.pins);
  out.println();

  out.print(F("  driver     : "));
  catalogPrintText(out, entry.driver);
  out.print(F("   ("));
  out.print(toString(entry.family));
  out.print(F(", "));
  out.print(toString(entry.logic));
  out.println(F(")"));

  out.print(F("  note       : "));
  catalogPrintText(out, entry.note);
  out.println();
}

#endif  // ARDUINO

}  // namespace niusbus

#endif  // NIUSBUS_CATALOG_H
