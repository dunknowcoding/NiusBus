# Module catalog

[← API index](README.md) · [← the book](../README.md)

`niusbus/Catalog.h`, reached through `#include <NiusBusCatalog.h>`

A reference table of the 48 boards NiusBus knows about — what is printed on
each, the order of its header pins, which driver handles it, and the thing that
most often goes wrong with it.

```cpp
#include <NiusBus.h>
#include <NiusBusCatalog.h>       // a separate include on purpose
using namespace niusbus;
```

**Kept out of `<NiusBus.h>` because its text costs flash.** Sketches that do not
need it pay nothing. Everything in the table — the strings included — lives in
flash, so the whole thing costs a few hundred bytes of RAM on an AVR instead of
the two kilobytes it would take as ordinary constants.

The full table in readable form is [the module reference](../modules.md); this
page is the runtime API.

- [CatalogEntry](#catalogentry)
- [Reading the table](#reading-the-table)
- [Reading the strings](#reading-the-strings)
- [Classification](#classification)

---

## CatalogEntry

```cpp
struct CatalogEntry {
  const char* key;         // stable identifier, e.g. "mcp2515-hw184"
  const char* name;        // what the module is
  const char* silkscreen;  // the marking actually printed on the PCB
  const char* pins;        // header order, as labelled on the board
  const char* driver;      // the NiusBus class that drives it, or "-"
  const char* note;        // the thing that trips people up
  BusFamily   family;
  Logic       logic;
  uint16_t    mcu_mask;
};
```

**The `const char*` fields point into flash.** On an AVR you cannot dereference
them the ordinary way — read them with
[`catalogCopyText`](#size_t-catalogcopytextconst-char-text-char-buffer-size_t-capacity)
or [`catalogPrintText`](#void-catalogprinttextprint-out-const-char-text). On
every other architecture they are ordinary pointers, but using the accessors
keeps the code portable.

---

## Reading the table

### `size_t catalogCount()`

How many entries there are.

### `bool catalogLoad(size_t index, CatalogEntry* out)`

Copies one entry out of flash into `*out`.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `index` | `size_t` | 0 to `catalogCount() - 1`. |
| `out` | `CatalogEntry*` | Filled in on success. |

**Returns** — `false` if `out` is null or `index` is out of range.

```cpp
CatalogEntry entry;
for (size_t i = 0; i < catalogCount(); ++i) {
  if (catalogLoad(i, &entry)) catalogPrintEntry(Serial, entry);
}
```

### `bool catalogFind(const char* key, CatalogEntry* out)`

Looks an entry up by its key.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `key` | `const char*` | An ordinary RAM string, e.g. `"w5500-lite"`. |
| `out` | `CatalogEntry*` | Filled in on a match. May be null to test existence. |

**Returns** — `true` if found.

```cpp
CatalogEntry entry;
if (catalogFind("mcp2515-hw184", &entry)) {
  char pins[64];
  catalogCopyText(entry.pins, pins, sizeof(pins));
  Serial.println(pins);     // "VCC GND CS SO SI SCK INT | H L"
}
```

---

## Reading the strings

### `size_t catalogCopyText(const char* text, char* buffer, size_t capacity)`

Copies a catalog string into RAM, always NUL-terminating.

| Parameter | Type | Meaning |
| --- | --- | --- |
| `text` | `const char*` | A field from a `CatalogEntry`. |
| `buffer` | `char*` | Where to put it. |
| `capacity` | `size_t` | Size of `buffer`, terminator included. |

**Returns** — characters written, not counting the terminator. Longer strings
are truncated, never overrun.

### `void catalogPrintText(Print& out, const char* text)`

Prints without copying to RAM first — which on an Uno is the difference between
printing a 60-character note and not being able to.

```cpp
catalogPrintText(Serial, entry.note);
Serial.println();
```

*Arduino only.*

### `void catalogPrintEntry(Print& out, const CatalogEntry& entry)`

Prints one entry as a short block: name, key, silkscreen, pin order, driver,
family, logic level and note. *Arduino only.*

```text
MCP2515 + TJA1050, 8 MHz  [mcp2515-hw184]
  silkscreen : HW-184
  pins       : VCC GND CS SO SI SCK INT | H L
  driver     : Mcp2515   (CAN controller, 5 V)
  note       : 5 V only. Check the can: an 8 MHz part configured as 16 MHz
               runs at half rate.
```

### `bool catalogTextEquals(const char* text, const char* other)`

Compares a catalog string against an ordinary RAM string.

---

## Classification

### `enum BusFamily : uint8_t`

| Value | Meaning |
| --- | --- |
| `FAMILY_CAN_CONTROLLER` | Its own protocol engine; talks SPI to the MCU. |
| `FAMILY_CAN_TRANSCEIVER` | Physical layer only; needs an MCU with CAN built in. |
| `FAMILY_CANFD_CONTROLLER` | |
| `FAMILY_CANFD_TRANSCEIVER` | |
| `FAMILY_RS485` | |
| `FAMILY_ETHERNET_MAC` | Raw frames only, no TCP/IP in hardware. |
| `FAMILY_ETHERNET_OFFLOAD` | The full stack inside the chip. |
| `FAMILY_ETHERNET_PHY` | RMII/MII PHY for MCUs with an Ethernet MAC. |
| `FAMILY_SERIAL_BRIDGE` | UART in, TCP/UDP out. |

### `enum Logic : uint8_t`

| Value | Meaning |
| --- | --- |
| `LOGIC_3V3` | 3.3 V only — a 5 V MCU needs level shifting. |
| `LOGIC_5V` | 5 V part. |
| `LOGIC_3V3_TOLERANT` | 3.3 V core with 5 V tolerant inputs. |
| `LOGIC_DUAL` | Works at either supply. |

Both have a `toString()`.

### `enum McuBit : uint16_t`

One bit per MCU family: `MCU_AVR`, `MCU_MEGA_AVR`, `MCU_SAMD`, `MCU_STM32`,
`MCU_ESP8266`, `MCU_ESP32`, `MCU_RP2040`, `MCU_TEENSY4`, `MCU_RENESAS`,
`MCU_NRF52`.

Ready-made masks: `MCU_ANY`, `MCU_WITH_CAN`, `MCU_WITH_CANFD`, `MCU_WITH_RMII`.

### `bool catalogSupports(const CatalogEntry& entry, McuBit mcu)`

Whether that module works with that MCU family. A CAN transceiver with no
controller needs an MCU that has CAN of its own, and this is how the table says
so.

### `McuBit catalogThisMcu()`

The family this sketch is being compiled for, worked out from the core's own
macros. Lets a listing mark the entries that will actually work on the board in
front of you.

```cpp
const McuBit mcu = catalogThisMcu();

CatalogEntry entry;
for (size_t i = 0; i < catalogCount(); ++i) {
  if (!catalogLoad(i, &entry)) continue;
  catalogPrintEntry(Serial, entry);
  if (!catalogSupports(entry, mcu)) {
    Serial.println(F("  ** needs a different MCU than this one **"));
  }
}
```

See `examples/01_ModuleCatalog` for the whole thing, which prints all 48 entries
in 21 % of an Uno's RAM.
