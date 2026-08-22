/*
  11 - A TCP server on the W5500

  Listens on port 8080 and echoes back whatever a client sends, prefixed with a
  line count. Connect with:

      telnet 192.168.1.50 8080
      nc 192.168.1.50 8080

  Hardware: a W5500 board wired as in example 09.

  How a W5500 socket listens
    There is no separate "server" object. You put one of the eight sockets into
    the listening state and then watch it: when a client arrives, that same
    socket becomes an established connection. Serving a second client at the
    same time means putting a second socket on the same port.

    When the client goes away the socket lands in close-wait or closed, and it
    has to be closed and re-opened before it will listen again. That is what
    the state machine in loop() is doing.
*/

#include <NiusBus.h>

using namespace niusbus;

// W5500(cs_pin, reset_pin)
//   cs_pin     the pin wired to the module's SCS
//   reset_pin  the pin wired to RST, active LOW
W5500 eth(/*cs_pin=*/10, /*reset_pin=*/9);

static const MacAddress kMac = localMac(0xA1, 0xB2, 0xC3, 0x03);
static const Ipv4 kLocalIp(192, 168, 1, 50);
static const Ipv4 kGateway(192, 168, 1, 1);
static const uint16_t kListenPort = 8080;
static const uint8_t kSocket = 0;

static bool client_connected = false;
static uint32_t lines_served = 0;

static void startListening() {
  // listen(socket, local_port) - the socket itself becomes the connection
  // once a client arrives; there is no separate server object.
  const Status status = eth.driver().listen(/*socket=*/kSocket,
                                            /*local_port=*/kListenPort);
  if (status == NB_OK) {
    Serial.print(F("listening on port "));
    Serial.println(kListenPort);
  } else {
    Serial.print(F("listen failed: "));
    Serial.println(toString(status));
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
  }

  Serial.println(F("W5500 TCP echo server"));

  const Status status = eth.begin(kMac, kLocalIp, kGateway);
  if (status != NB_OK) {
    Serial.print(F("Ethernet setup failed: "));
    Serial.println(toString(status));
    for (;;) {
    }
  }

  eth.driver().waitForLink(10000);

  // This sketch only ever uses one socket, so give it the lot. The chip splits
  // 16 KB of transmit and 16 KB of receive buffer between eight sockets, 2 KB
  // each by default; one socket with 8 KB moves bulk data far better.
  //   sizes_kb - one entry per socket, each 0/1/2/4/8/16, summing to <= 16
  const uint8_t buffer_sizes[8] = {8, 0, 0, 0, 0, 0, 0, 0};
  eth.driver().setSocketBufferSizes(buffer_sizes);

  Ipv4 address;
  if (eth.localIp(&address) == NB_OK) {
    Serial.print(F("address "));
    for (uint8_t i = 0; i < 4; ++i) {
      Serial.print(address.octets[i]);
      if (i < 3) Serial.print('.');
    }
    Serial.print(':');
    Serial.println(kListenPort);
  }

  startListening();
}

void loop() {
  W5500SocketState state = SOCKET_CLOSED;
  if (eth.driver().socketState(kSocket, &state) != NB_OK) return;

  switch (state) {
    case SOCKET_ESTABLISHED: {
      if (!client_connected) {
        client_connected = true;
        Ipv4 peer;
        uint16_t port = 0;
        eth.driver().remoteEndpoint(kSocket, &peer, &port);
        Serial.print(F("client connected from "));
        for (uint8_t i = 0; i < 4; ++i) {
          Serial.print(peer.octets[i]);
          if (i < 3) Serial.print('.');
        }
        Serial.print(':');
        Serial.println(port);

        const char* greeting = "NiusBus echo server. Type something.\r\n";
        eth.driver().send(kSocket,
                          ConstBuffer(reinterpret_cast<const uint8_t*>(greeting),
                                      strlen(greeting)));
      }

      uint8_t buffer[64];
      size_t received = 0;
      const Status status =
          eth.driver().receive(kSocket, MutableBuffer(buffer, sizeof(buffer)),
                               &received);
      if ((status == NB_OK) && received != 0) {
        Serial.print(F("rx "));
        Serial.print(received);
        Serial.println(F(" bytes"));

        char header[24];
        const int header_length =
            snprintf(header, sizeof(header), "[%lu] ",
                     static_cast<unsigned long>(++lines_served));
        eth.driver().send(kSocket,
                          ConstBuffer(reinterpret_cast<const uint8_t*>(header),
                                      static_cast<size_t>(header_length)));
        eth.driver().send(kSocket, ConstBuffer(buffer, received));
      }
      break;
    }

    case SOCKET_LISTEN:
      client_connected = false;
      break;

    case SOCKET_CLOSE_WAIT:
      // The client sent FIN. Finish the shutdown from this side.
      Serial.println(F("client is closing"));
      eth.driver().disconnect(kSocket);
      break;

    default:
      // Closed, or somewhere in a teardown. Recycle the socket.
      if (client_connected) {
        Serial.println(F("client gone"));
        client_connected = false;
      }
      eth.driver().closeSocket(kSocket);
      startListening();
      delay(10);
      break;
  }
}
