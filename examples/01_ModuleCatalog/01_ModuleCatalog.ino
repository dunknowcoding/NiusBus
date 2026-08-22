/*
  01 - Module catalog

  Prints every module NiusBus knows about: what it is called, what is printed on
  the PCB, the order of the pins on its header, which driver class handles it,
  and the one thing that most often goes wrong with it.

  Useful when you have a board in front of you and no idea what it is. Search
  the output for the marking on the silkscreen.

  Hardware: none. Any board with a serial port.

  Note: the catalog is a separate include because its text costs flash. Sketches
  that do not need it pay nothing.
*/

#include <NiusBus.h>
#include <NiusBusCatalog.h>

using namespace niusbus;

static void printSeparator() {
  Serial.println(F("--------------------------------------------------------"));
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    // Wait for the USB port on boards that have one, but do not hang forever.
  }

  Serial.println();
  Serial.print(F("NiusBus "));
  Serial.println(F(NIUSBUS_VERSION_STRING));
  Serial.print(F("Modules in the catalog: "));
  Serial.println(catalogCount());
  Serial.println();

  const McuBit mcu = catalogThisMcu();

  CatalogEntry entry;
  for (size_t index = 0; index < catalogCount(); ++index) {
    if (!catalogLoad(index, &entry)) continue;

    printSeparator();
    catalogPrintEntry(Serial, entry);
    if (!catalogSupports(entry, mcu)) {
      Serial.println(F("  ** this module needs a different MCU than the one "
                       "compiling this sketch **"));
    }
  }
  printSeparator();

  // Looking one up by key is how a sketch would use the catalog in anger.
  Serial.println();
  Serial.println(F("Lookup by key: mcp2515-hw184"));
  if (catalogFind("mcp2515-hw184", &entry)) {
    char pins[64];
    catalogCopyText(entry.pins, pins, sizeof(pins));
    Serial.print(F("  header order: "));
    Serial.println(pins);
  }
}

void loop() {
}
