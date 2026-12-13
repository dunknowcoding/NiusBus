/*
  09 - W5500 Ethernet: link, static address, DHCP

  Brings a W5500 board onto the network and reports what happened at each step.
  Run this before any of the networking examples.

  Hardware
    A W5500 board - W5500 Lite, USR-ES1, WIZ850io, or a generic module.

    Module   Arduino Uno    Note
    -------  -------------  ------------------------------------------------
    3.3V     External 3.3 V  Regulated supply; NEVER 5 V on this pin
    5V       5V             only on boards that have their own regulator
    GND      GND
    SCS      D10
    SCLK     D13
    MOSI     D11
    MISO     D12
    RST      D9             optional but worth wiring: it makes reset reliable
    INT      D2             optional

    Use a shared ground between the Uno and the external supply. The UNO R3
    3.3 V pin is rated for 50 mA; WIZ850io needs 141 mA typical in normal use.
    Its 3.3 V supply is separate from its 5 V-tolerant signal inputs. Verify
    the pinout and logic levels for other modules. Never use both power inputs.

  About the MAC address
    Every device on a network segment needs a different one. The address made
    by localMac() has the locally-administered bit set, which means it
    is yours to invent - but change the digits on each board.

  Set kUseDhcp to false to try the static path instead.
*/

#include <NiusBus.h>

using namespace niusbus;

static const bool kUseDhcp = true;

// W5500(cs_pin, reset_pin, int_pin)
//   cs_pin     the pin wired to the module's SCS
//   reset_pin  the pin wired to RST, active LOW; omit it if unwired
//   int_pin    the pin wired to INT, active LOW; omit it if unwired
W5500 eth(/*cs_pin=*/10, /*reset_pin=*/9, /*int_pin=*/2);

// Change these four digits on every board you build.
static const MacAddress kMac = localMac(0xA1, 0xB2, 0xC3, 0x01);

static void printIp(const __FlashStringHelper* label, const Ipv4& address) {
  Serial.print(label);
  for (uint8_t i = 0; i < 4; ++i) {
    Serial.print(address.octets[i]);
    if (i < 3) Serial.print('.');
  }
  Serial.println();
}

static void printLink() {
  EthLinkStatus link;
  if (eth.driver().linkStatus(&link) != NB_OK) {
    Serial.println(F("could not read the PHY"));
    return;
  }
  Serial.print(F("link: "));
  if (!link.up) {
    Serial.println(F("DOWN - check the cable and the switch"));
    return;
  }
  Serial.print(link.speed_100m ? F("100 Mbps ") : F("10 Mbps "));
  Serial.println(link.full_duplex ? F("full duplex") : F("half duplex"));
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  Serial.println(F("W5500 setup"));

  if (kUseDhcp) {
    DhcpLease lease;
    Serial.println(F("Asking for a DHCP lease..."));
    const Status status = eth.beginDhcp(kMac, &lease);

    if (status != NB_OK) {
      Serial.print(F("DHCP failed: "));
      Serial.println(toString(status));
      if (status == NB_DEVICE_NOT_FOUND) {
        Serial.println(F("The chip did not answer over SPI. Check SCS, and "
                         "that MISO and MOSI are not swapped."));
      } else if (status == NB_TIMEOUT) {
        Serial.println(F("No server answered. Is the cable in? Some switches "
                         "take several seconds to bring a port up."));
      }
      for (;;) {
      }
    }

    Serial.println(F("Lease acquired:"));
    printIp(F("  address : "), lease.ip);
    printIp(F("  netmask : "), lease.subnet);
    printIp(F("  gateway : "), lease.gateway);
    printIp(F("  dns     : "), lease.dns);
    printIp(F("  server  : "), lease.server);
    Serial.print(F("  lease   : "));
    Serial.print(lease.lease_seconds);
    Serial.println(F(" seconds"));
  } else {
    // begin(mac, ip, gateway, subnet)
    const Status status = eth.begin(kMac,
                                    /*ip=*/Ipv4(192, 168, 1, 50),
                                    /*gateway=*/Ipv4(192, 168, 1, 1),
                                    /*subnet=*/Ipv4(255, 255, 255, 0));
    if (status != NB_OK) {
      Serial.print(F("static setup failed: "));
      Serial.println(toString(status));
      for (;;) {
      }
    }
    Serial.println(F("Static address applied."));
  }

  Ipv4 address;
  if (eth.localIp(&address) == NB_OK) printIp(F("in use  : "), address);
  printLink();

  // The chip's own retransmission policy. Out of reset it retries every 200 ms
  // eight times, so a send into a hole takes 1.6 seconds to report failure -
  // an age in a control loop, and far longer than a wired segment needs.
  //   setRetryPolicy(timeout_ms, count)
  eth.driver().setRetryPolicy(/*timeout_ms=*/100, /*count=*/4);

  // A self-test walks the whole bring-up chain and stops at the first fault,
  // naming the register. Worth running once at startup: it distinguishes a
  // dead SPI link from a chip that answers but will not accept writes, and
  // those two look identical from anywhere else.
  SelfTestResult result;
  eth.selfTest(&result);
  printSelfTest(Serial, result);

  Serial.println();
  Serial.println(F("Try pinging this board from your computer."));
}

void loop() {
  // Watch for the cable being pulled out. A W5500 keeps its configuration
  // across a link drop, so there is nothing to redo when it comes back - but a
  // DHCP lease may have expired if it was out for a long time.
  static bool was_up = true;
  static uint32_t last_check_ms = 0;

  if (millis() - last_check_ms < 1000) return;
  last_check_ms = millis();

  const bool up = eth.linkUp();
  if (up != was_up) {
    was_up = up;
    Serial.print(F("link went "));
    Serial.println(up ? F("up") : F("down"));
  }
}
