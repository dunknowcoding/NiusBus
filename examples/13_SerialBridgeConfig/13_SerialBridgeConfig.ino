/*
  13 - Configuring a serial-to-Ethernet bridge from the MCU

  A serial bridge turns a UART into a TCP or UDP socket. Normally you set one up
  once with a Windows utility and forget about it - which is fine until you are
  building fifty of them, or the device has to reconfigure itself in the field.
  This sketch does it over the wire instead.

  Hardware
    Either a WIZnet module (WIZ750SR, W5500S2E-S1, WIZ550S2E) or a USR-IOT one
    (USR-TCP232-T2 and relatives).

    Module   Arduino Mega/Leonardo   Note
    -------  ----------------------  -------------------------------------
    VCC      3.3V or 5V              check the module - the WIZnet ones are
                                     3.3 V, the USR ones usually take both
    GND      GND
    TXD      RX1                     the module's transmit
    RXD      TX1                     the module's receive
    RSTn     D4                      optional
    CFGn     D5                      WIZnet only - pull LOW at power-up to
                                     boot straight into command mode

  Configuration mode
    Both families use "+++" to escape from data mode, and both need the line to
    be quiet for a moment either side of it. If the module is busy forwarding
    traffic when you send it, it will treat "+++" as ordinary payload and push
    it out to the network instead.

    The WIZnet modules also have the CFGn pin, which is far more reliable: hold
    it low while the module powers up and it never enters data mode at all.

  Serial commands
    w   configure a WIZnet module: static IP, TCP server on port 5000
    u   configure a USR module: DHCP, TCP server on port 5000
    q   query whichever module answers
*/

#include <NiusBus.h>

using namespace niusbus;

static const uint32_t kBridgeBaud = 9600;

#if defined(ARDUINO_ARCH_AVR) && !defined(HAVE_HWSERIAL1)
#include <SoftwareSerial.h>
SoftwareSerial bridgeSerial(8, 9);
#define BRIDGE_STREAM bridgeSerial
#define BRIDGE_BEGIN() bridgeSerial.begin(kBridgeBaud)
#else
#define BRIDGE_STREAM Serial1
#define BRIDGE_BEGIN() Serial1.begin(kBridgeBaud)
#endif

// WizS2E(stream, baud) and UsrTcp232(stream, baud)
//   stream  the UART wired to the module, which you open yourself
//   baud    the same rate again, for the session's timing
//
// Both are declared so the sketch can try either command set against whatever
// module is actually attached; only one will answer.
WizS2E wiz(BRIDGE_STREAM, kBridgeBaud);
UsrTcp232 usr(BRIDGE_STREAM, kBridgeBaud);

static void say(const __FlashStringHelper* what, Status status) {
  Serial.print(what);
  Serial.print(F(" -> "));
  Serial.println(toString(status));
}

static void configureWiznet() {
  Serial.println(F("--- WIZnet S2E ---"));

  Status status = wiz.enterCommandMode();
  say(F("enter command mode"), status);
  if (status != NB_OK) {
    Serial.println(F("No answer. Try pulling CFGn low and power-cycling the "
                     "module, or check that TXD and RXD are not swapped."));
    return;
  }

  char reply[48];
  if ((wiz.productName(reply, sizeof(reply)) == NB_OK)) {
    Serial.print(F("  product : "));
    Serial.println(reply);
  }
  if ((wiz.firmwareVersion(reply, sizeof(reply)) == NB_OK)) {
    Serial.print(F("  firmware: "));
    Serial.println(reply);
  }
  if ((wiz.macAddress(reply, sizeof(reply)) == NB_OK)) {
    Serial.print(F("  mac     : "));
    Serial.println(reply);
  }

  // Match the module's serial settings to ours, or the bridge will forward
  // garbage in both directions.
  const uint8_t baud_code = wizBaudCode(kBridgeBaud);
  if (baud_code != 0xFF) say(F("baud rate"), wiz.setBaudRateCode(baud_code));

  // Static address, TCP server on port 5000, saved and rebooted.
  say(F("apply configuration"),
      wiz.applyStaticConfiguration("192.168.1.60", "255.255.255.0", "192.168.1.1",
                                   WIZ_TCP_SERVER, 5000));

  Serial.println(F("The module is rebooting; give it a few seconds, then "
                   "connect to 192.168.1.60:5000."));
}

static void configureUsr() {
  Serial.println(F("--- USR-TCP232 ---"));

  Status status = usr.enterCommandMode();
  say(F("enter AT mode"), status);
  if (status != NB_OK) {
    Serial.println(F("No answer. The escape sequence has to land inside the "
                     "module's timing window - try again, or hold CFG low."));
    return;
  }

  char reply[48];
  if ((usr.version(reply, sizeof(reply)) == NB_OK)) {
    Serial.print(F("  version : "));
    Serial.println(reply);
  }
  if ((usr.macAddress(reply, sizeof(reply)) == NB_OK)) {
    Serial.print(F("  mac     : "));
    Serial.println(reply);
  }

  say(F("dhcp"), usr.enableDhcp());
  say(F("uart"), usr.setUart(kBridgeBaud, 8, 1, USR_PARITY_NONE,
                             USR_FLOW_NONE));
  say(F("socket"), usr.setSocket(USR_TCP_SERVER, 0, 5000));
  say(F("restart"), usr.restart());

  Serial.println(F("The module is restarting. Find its address on your "
                   "router's DHCP list, then connect on port 5000."));
}

static void queryEither() {
  char reply[64];

  Serial.println(F("Trying the WIZnet command set..."));
  if ((wiz.enterCommandMode() == NB_OK) && (wiz.operatingStatus(reply, sizeof(reply)) == NB_OK)) {
    Serial.print(F("  WIZnet status: "));
    Serial.println(reply);
    wiz.exitCommandMode();
    return;
  }

  Serial.println(F("Trying the USR AT command set..."));
  if ((usr.enterCommandMode() == NB_OK) && (usr.version(reply, sizeof(reply)) == NB_OK)) {
    Serial.print(F("  USR version: "));
    Serial.println(reply);
    usr.exitCommandMode();
    return;
  }

  Serial.println(F("Neither answered. Check the baud rate first - a bridge "
                   "left at 115200 will not hear you at 9600."));
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  BRIDGE_BEGIN();

  Serial.println(F("Serial bridge configuration. Commands: w u q"));
}

void loop() {
  while (Serial.available() > 0) {
    switch (Serial.read()) {
      case 'w': configureWiznet(); break;
      case 'u': configureUsr(); break;
      case 'q': queryEither(); break;
      default: break;
    }
  }
}
