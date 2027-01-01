#include <LibBB.h>
#include <LibBBRemotes.h>
#include "BB8Droid.h"
#include "BB8Config.h"
#include "BB8WifiSecrets.h"
#include "BB8Sound.h"
#include <math.h>
#include <limits.h>
#include <wiring_private.h>

using namespace bb;

Uart *dynamixelSerial, *dfplayerSerial, *serialTXSerial;

void setupBoardComm() {
  dynamixelSerial = &Serial1;

  serialTXSerial = new Uart(&sercom3, P_SERIALTX_RX, P_SERIALTX_TX, SERCOM_RX_PAD_1, UART_TX_PAD_0);
  pinPeripheral(P_SERIALTX_RX, PIO_SERCOM);
  pinPeripheral(P_SERIALTX_TX, PIO_SERCOM);

  dfplayerSerial = new Uart(&sercom1, P_DFPLAYER_RX, P_DFPLAYER_TX, SERCOM_RX_PAD_1, UART_TX_PAD_0);
  pinPeripheral(P_DFPLAYER_RX, PIO_SERCOM);
  pinPeripheral(P_DFPLAYER_TX, PIO_SERCOM);
}

void SERCOM1_Handler() {
  dfplayerSerial->IrqHandler();
}

void SERCOM3_Handler() {
  serialTXSerial->IrqHandler();
}

void initializeSubsystems() {
  Runloop::runloop.initialize();
  Console::console.initialize();
  // Wi-Fi console (telnet, port 23) and firmware updates over Wi-Fi ("wifi update", see LibBB BBWifiServer.h), for
  // working on BB-8 with the ball closed. As an access point: channel 6, away from the XBee's channel 26 (2480 MHz).
  WifiServer::server.initialize(WIFI_SSID.c_str(), WIFI_WPA_KEY.c_str(), WIFI_AP_MODE, DEFAULT_UDP_PORT, DEFAULT_TCP_PORT);
  WifiServer::server.setAPChannel(6);
  WifiServer::server.setUpdateAllowedCallback([](ConsoleStream* stream) {
    if(BB8::bb8.isDriveOn()) {
      stream->printf("Switch the drive off first: the update stops the droid for several seconds.\n");
      return false;
    }
    return true;
  });

  Servos::servos.initialize();
  Servos::servos.setRequiredIds({BODY_ROLL_SERVO}); // the dome servos may be missing (dome off): the self test names them
  Servos::servos.setTorqueOffOnStop(true);

  BB8::bb8.initialize(serialTXSerial);   // the XBee: Monaco over XBee (BBRemotes); unused in the Wi-Fi radio build
  Servos::servos.setReconfigureCallback([]() { BB8::bb8.setServoParameters(); });
}

void startSubsystems() {
  Console::console.start();
  WifiServer::server.start(Console::console.serialStream()); // in the Wi-Fi radio build already started by the droid
  bb::Servos::servos.start();
  BB8::bb8.start();
}

void setup() {
  bb::crash::begin();   // first: takes over what a crash left (printed below)
  Serial.begin(2000000);
  //  while(!Serial);
  Serial.println();

  Wire.begin();
  setupBoardComm();

  initializeSubsystems();
  startSubsystems();

  Console::console.printfBroadcast("BB8 Main Board\n");
  Console::console.printfBroadcast("Firmware Version 0.0\n");
  Console::console.printfBroadcast("(c) 2022 Felix Beyer, Björn Giesler\n");
  Console::console.printfBroadcast("===================================\n");
  bb::crash::report();   // memory, last reset cause, last crash

  Runloop::runloop.start();  // never returns
}

void loop() {}  // not needed - replaced by Runloop::runloop.start()