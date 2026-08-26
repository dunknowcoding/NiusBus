// NiusBus - Arduino drivers for the CAN, RS-485 and Ethernet modules that
// actually turn up in the post.
//
//   https://github.com/  (see README.md and docs/ for the full guide)
//
// Include this one header to get everything:
//
//   #include <NiusBus.h>
//   using namespace niusbus;
//
//   Mcp2515 can(10, 2);                                   // CS on D10, INT on D2
//   void setup() {
//     Serial.begin(115200);
//     Status status = can.begin(Mcp2515Crystal::k8MHz, CanBitRate::k500k);
//     if (status != NB_OK) Serial.println(toString(status));
//   }
//
// The module catalog is a separate include, because it costs flash that most
// sketches do not need:  #include <NiusBusCatalog.h>

#ifndef NIUSBUS_H
#define NIUSBUS_H

// Portable core - no Arduino dependency, usable in a host-side test.
#include "niusbus/Core.h"
#include "niusbus/Probe.h"
#include "niusbus/Adapters.h"

// Bus protocols and chip drivers.
#include "niusbus/Net.h"
#include "niusbus/Can.h"
#include "niusbus/CanFd.h"
#include "niusbus/Mcp2515.h"
#include "niusbus/Mcp2518fd.h"
#include "niusbus/Twai.h"
#include "niusbus/Rs485.h"
#include "niusbus/SerialTransport.h"
#include "niusbus/Modbus.h"
#include "niusbus/ModbusMaster.h"
#include "niusbus/W5500.h"
#include "niusbus/Enc28j60.h"
#include "niusbus/SerialBridge.h"

// Arduino glue and the one-line board wrappers. Both compile to nothing when
// ARDUINO is not defined.
#include "niusbus/Platform.h"
#include "niusbus/Boards.h"

#endif  // NIUSBUS_H
