/*
  12 - ENC28J60 raw Ethernet frames

  The ENC28J60 has no TCP/IP inside it - it moves Ethernet frames and nothing
  else. This sketch sends a broadcast frame with a private EtherType once a
  second and prints the header of everything that arrives.

  Two boards running this will find each other. That is a complete, if minimal,
  private link between two microcontrollers over ordinary Ethernet cable.

  Hardware
    An ENC28J60 module (silkscreen ENC28J60, or HR911105A on the magnetics).

    Module   Arduino Uno    Note
    -------  -------------  ------------------------------------------------
    VCC      3.3V           3.3 V only - 5 V will destroy it
    GND      GND
    CS       D10
    SO       D12 (MISO)     the module's output; it swings to 3.3 V
    SI       D11 (MOSI)     5 V tolerant on most modules, but a divider or a
    SCK      D13            few hundred ohms in series is safer from an Uno
    RST      D9             optional
    INT      D2             optional

    The ENC28J60 draws around 180 mA. An Uno's on-board 3.3 V regulator is
    rated for 50 mA, so it needs its own supply.

  Where this is the right chip
    A raw MAC is the tool for a private protocol between boards, for watching
    traffic, and for feeding an external stack such as uIP. If you want sockets
    without writing a stack, use a W5500 and example 09 instead.
*/

#include <NiusBus.h>

using namespace niusbus;

// Enc28j60(cs_pin, reset_pin, int_pin)
//   cs_pin     the pin wired to CS
//   reset_pin  the pin wired to RST, active LOW; omit it if unwired
//   int_pin    the pin wired to INT, active LOW; omit it if unwired
Enc28j60 enc(/*cs_pin=*/10, /*reset_pin=*/9, /*int_pin=*/2);

// Change the last two digits on each board so they have different addresses.
static const MacAddress kOurMac(0x02, 0x4E, 0x42, 0x00, 0x00, 0x01);

// EtherTypes at or above 0x0600 are protocol identifiers. 0x88B5 and 0x88B6
// are set aside by the IEEE for private experimental use, which is exactly
// what this is.
static const uint16_t kPrivateEtherType = 0x88B5;

static uint32_t last_send_ms = 0;
static uint32_t sequence = 0;

static void printMac(const uint8_t* bytes) {
  for (uint8_t i = 0; i < 6; ++i) {
    if (bytes[i] < 0x10) Serial.print('0');
    Serial.print(bytes[i], HEX);
    if (i < 5) Serial.print(':');
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  Serial.println(F("ENC28J60 raw Ethernet"));

  Enc28j60Filter filter;
  filter.unicast = true;      // frames addressed to us
  filter.broadcast = true;    // and broadcasts, which is how we find each other
  filter.multicast = false;   // leave this off or a busy network floods the MCU
  filter.require_crc = true;

  const Status status = enc.begin(kOurMac, filter);
  if (status != NB_OK) {
    Serial.print(F("begin failed: "));
    Serial.println(toString(status));
    if (status == NB_DEVICE_NOT_FOUND) {
      Serial.println(F("No answer. Check CS, check SO goes to MISO, and check "
                       "the board has a proper 3.3 V supply - the on-board "
                       "regulator of an Uno cannot feed it."));
    }
    for (;;) {
    }
  }

  Serial.print(F("silicon revision "));
  Serial.println(enc.driver().revision());

  Serial.print(F("our address "));
  printMac(kOurMac.bytes);
  Serial.println();

  if (enc.driver().waitForLink(5000) != NB_OK) {
    Serial.println(F("no carrier yet - the sketch will keep running"));
  } else {
    Serial.println(F("link up"));
  }
}

void loop() {
  // --- send a broadcast beacon ---
  if (millis() - last_send_ms >= 1000) {
    last_send_ms = millis();

    uint8_t payload[16];
    memset(payload, 0, sizeof(payload));
    memcpy(payload, "NIUSBUS", 7);
    payload[8] = static_cast<uint8_t>(sequence >> 24);
    payload[9] = static_cast<uint8_t>(sequence >> 16);
    payload[10] = static_cast<uint8_t>(sequence >> 8);
    payload[11] = static_cast<uint8_t>(sequence);
    ++sequence;

    // The three-argument form builds the 14-byte header for you.
    const Status status =
        enc.driver().sendFrame(/*destination=*/broadcastMac(),
                               /*source=*/kOurMac,
                               /*ether_type=*/kPrivateEtherType,
                               ConstBuffer(payload, sizeof(payload)));
    if (status != NB_OK) {
      Serial.print(F("send failed: "));
      Serial.println(toString(status));
    }
  }

  // --- print whatever arrives ---
  while (enc.available()) {
    uint8_t frame[128];
    size_t length = 0;
    const Status status = enc.receiveFrame(frame, sizeof(frame), &length);

    if (status == NB_BUFFER_TOO_SMALL) {
      Serial.println(F("frame too long for the buffer, dropped"));
      continue;
    }
    if (status != NB_OK) {
      Serial.print(F("receive failed: "));
      Serial.println(toString(status));
      continue;
    }
    if (length < 14) continue;

    // Bytes 0-5 destination, 6-11 source, 12-13 EtherType or length.
    const uint16_t ether_type =
        static_cast<uint16_t>((static_cast<uint16_t>(frame[12]) << 8) | frame[13]);

    Serial.print(F("rx "));
    Serial.print(length);
    Serial.print(F(" bytes  from "));
    printMac(frame + 6);
    Serial.print(F("  type 0x"));
    Serial.print(ether_type, HEX);

    if (ether_type == kPrivateEtherType) {
      const uint32_t their_sequence =
          (static_cast<uint32_t>(frame[22]) << 24) |
          (static_cast<uint32_t>(frame[23]) << 16) |
          (static_cast<uint32_t>(frame[24]) << 8) | frame[25];
      Serial.print(F("  <- another NiusBus board, sequence "));
      Serial.print(their_sequence);
    } else if (ether_type == 0x0806) {
      Serial.print(F("  (ARP)"));
    } else if (ether_type == 0x0800) {
      Serial.print(F("  (IPv4)"));
    }
    Serial.println();
  }

  // --- watch for lost frames ---
  //
  // A raw MAC has a small buffer and no flow control, so a sketch that stalls
  // loses frames silently. EthDiagnostics is how you find out.
  static uint32_t last_check_ms = 0;
  if (millis() - last_check_ms >= 5000) {
    last_check_ms = millis();

    EthDiagnostics diagnostics;
    if (enc.driver().diagnostics(&diagnostics) != NB_OK) return;

    Serial.print(F("link "));
    Serial.print(diagnostics.link.up ? F("up") : F("DOWN"));
    Serial.print(F("  rx "));
    Serial.print(diagnostics.frames_received);
    Serial.print(F("  tx "));
    Serial.print(diagnostics.frames_sent);
    Serial.print(F("  dropped "));
    Serial.print(diagnostics.frames_dropped);
    Serial.print(F("  crc errors "));
    Serial.print(diagnostics.crc_errors);
    Serial.print(F("  loss "));
    Serial.print(diagnostics.lossPermille());
    Serial.println(F("/1000"));

    if (diagnostics.last_error != ETH_ERR_NONE) {
      Serial.print(F("  last fault: "));
      Serial.println(toString(diagnostics.last_error));
    }

    if (diagnostics.last_error == ETH_ERR_RX_OVERFLOW) {
      Serial.println(F("  the receiver overflowed - restarting it"));
      enc.driver().restartReceiver();
    }
  }
}
