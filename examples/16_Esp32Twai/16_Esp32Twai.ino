/*
  ESP32 on-chip classic CAN (TWAI).

  Connect the selected TX/RX pins to a 3.3 V CAN transceiver. The transceiver,
  not the ESP32 pins, connects to CANH/CANL. Change the two pins for your board.
*/

#include <NiusBus.h>

using namespace niusbus;

static const int kCanTxPin = 5;
static const int kCanRxPin = 4;
Esp32Twai can(kCanTxPin, kCanRxPin);

void setup() {
  Serial.begin(115200);
  const Status status = can.begin(500000);
  if (status != NB_OK) {
    Serial.print("TWAI start failed: ");
    Serial.println(toString(status));
  }
}

void loop() {
  static uint32_t sequence = 0;
  uint8_t payload[4] = {
      static_cast<uint8_t>(sequence),
      static_cast<uint8_t>(sequence >> 8),
      static_cast<uint8_t>(sequence >> 16),
      static_cast<uint8_t>(sequence >> 24)};

  const Status sent = can.sendAndWait(canFrame(0x321, payload, sizeof(payload)));
  if (sent == NB_BUS_ERROR) {
    // Safe to call in every state: it is a no-op on a healthy running bus and
    // continues an already-started recovery after a bounded timeout.
    can.recoverBusOff(1000);
  }

  CanFrame received;
  while (can.receive(&received) == NB_OK) {
    Serial.print("0x");
    Serial.print(received.id, HEX);
    Serial.print(" dlc=");
    Serial.println(received.length);
  }

  ++sequence;
  delay(100);
}
