/*
  10 - Modbus TCP over a W5500

  Connects to a Modbus TCP server on port 502 and polls it, reconnecting by
  itself when the link drops.

  Hardware: a W5500 board wired as in example 09.

  Something to talk to
    Any Modbus TCP simulator will do. On a PC, run one of the free ones and
    point kServerIp at that machine. Remember to let it through the firewall -
    a blocked port 502 looks exactly like a dead server.

  RTU and TCP, side by side
    The register model is identical, so the calls are identical. The framing is
    not: TCP replaces the CRC with a header that carries an explicit length and
    a transaction id, which is why a TCP client can tell a late reply from the
    one it is waiting for and an RTU master cannot.

    Also note the unit id. On a native TCP device it is usually ignored and 1
    or 255 both work. Through an RTU gateway it selects the serial slave behind
    the gateway, and then it matters a great deal.
*/

#include <NiusBus.h>

using namespace niusbus;

// W5500(cs_pin, reset_pin)
//   cs_pin     the pin wired to the module's SCS
//   reset_pin  the pin wired to RST, active LOW
W5500 eth(/*cs_pin=*/10, /*reset_pin=*/9);

// One of the chip's eight sockets, presented as a full-duplex transport - which
// is all ModbusTcpClient needs, so it would equally take any other one.
W5500Socket socket;
ModbusTcpClient modbus(socket);

static const MacAddress kMac = localMac(0xA1, 0xB2, 0xC3, 0x02);
static const Ipv4 kLocalIp(192, 168, 1, 50);
static const Ipv4 kGateway(192, 168, 1, 1);
static const Ipv4 kServerIp(192, 168, 1, 100);
static const uint16_t kServerPort = 502;
static const uint8_t kUnitId = 1;

static uint32_t last_poll_ms = 0;

static bool ensureConnected() {
  if (socket.connected()) return true;

  Serial.print(F("connecting to the server... "));
  const Status status = socket.connect(kServerIp, kServerPort, 3000);
  if (status == NB_OK) {
    Serial.println(F("connected"));
    return true;
  }

  Serial.println(toString(status));
  if (status == NB_TIMEOUT) {
    Serial.println(F("  Nothing answered. Wrong address, server not running, "
                     "or a firewall is dropping port 502."));
  }
  socket.close();
  return false;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  Serial.println(F("Modbus TCP client"));

  Status status = eth.begin(kMac, kLocalIp, kGateway);
  if (status != NB_OK) {
    Serial.print(F("Ethernet setup failed: "));
    Serial.println(toString(status));
    for (;;) {
    }
  }

  status = eth.driver().waitForLink(10000);
  if (status != NB_OK) {
    Serial.println(F("no carrier - check the cable"));
  }

  // attach(driver, index) - socket 0 of the eight the chip provides.
  socket.attach(eth.driver(), /*index=*/0);

  // Fail faster than the 1.6 seconds the chip defaults to, so a poll that
  // cannot get through does not stall the loop.
  //   setRetryPolicy(timeout_ms, count)
  eth.driver().setRetryPolicy(/*timeout_ms=*/100, /*count=*/4);

  // A peer that vanishes without sending FIN leaves the socket looking open
  // forever, and every later poll times out against a connection that is not
  // there. A keepalive probe after 30 seconds of silence notices it.
  eth.driver().setKeepAlive(/*socket=*/0, /*seconds=*/30);

  modbus.options().response_timeout_ms = 1000;
}

void loop() {
  if (millis() - last_poll_ms < 1000) return;
  last_poll_ms = millis();

  if (!ensureConnected()) return;

  uint16_t values[4] = {0, 0, 0, 0};
  // readHoldingRegisters(unit, address, quantity, values)
  ModbusError error = modbus.readHoldingRegisters(
      /*unit=*/kUnitId, /*address=*/0x0000, /*quantity=*/4, values);
  if (error.ok()) {
    Serial.print(F("holding 0..3 :"));
    for (uint8_t i = 0; i < 4; ++i) {
      Serial.print(F("  "));
      Serial.print(values[i]);
    }
    Serial.println();
  } else {
    Serial.print(F("read failed: "));
    Serial.println(error.describe());
    // A transport failure means the connection is suspect; drop it and let the
    // next pass build a fresh one.
    if (!error.refused()) socket.close();
    return;
  }

  // Writing back proves the link in both directions.
  static uint16_t counter = 0;
  error = modbus.writeRegister(/*unit=*/kUnitId, /*address=*/0x0010,
                               /*value=*/counter++);
  if (!error.ok()) {
    Serial.print(F("write failed: "));
    Serial.println(error.describe());
    if (!error.refused()) socket.close();
  }
}
