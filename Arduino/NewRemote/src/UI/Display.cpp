#include <Arduino.h>
#include "Config.h"

#include "UI/Display.h"
#include "Input.h"
#include "RDSerialInterface.h"
#include <BBRParameters.h>

using namespace bb;
using namespace bb::rmt;

#define BINARY

static const int CIRCLE_X = 40;
static const int TOP_CIRCLE_Y = 50;
static const int BOTTOM_CIRCLE_Y = 120;
static const int CIRCLE_RADIUS = 30;
static const int CURSOR_SIZE = 5;

#define SQ(a) ((a)*(a))
#define DEG2RAD(a) ((a)*M_PI/180.0)
#define RAD2DEG(a) ((a)*180.0/M_PI)

Display Display::display;

Display::Display():
  ser_(Serial2),   
  statusPixels_(2, pins.P_D_NEOPIXEL, NEO_GRB+NEO_KHZ800)
{
  name_ = "display";
	description_ = "Display";
	help_ = "";
}

Result Display::initialize() {
  statusPixels_.setPin(pins.P_D_NEOPIXEL);
  pinMode(pins.P_D_NEOPIXEL, OUTPUT);
  statusPixels_.begin();
  setLED(LED_COMM, 0, 0, 0);
  setLED(LED_STATUS, 150, 150, 150);

  ParameterRegistry::global().group("display").add("ledBrightness", ledBrightness_).range(0, 255).step(8).help("Status LED brightness").onChange([this](bb::rmt::Parameter& p, bb::rmt::Parameter::Source s) { this->setLEDBrightness(p.asInt()); });

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, isLeftRemote ? HIGH : LOW);


  return Subsystem::initialize();
}

Result Display::start(ConsoleStream *stream) {
  if(isLeftRemote) {
    bb::printf("Initializing display...");
    ser_.begin(921600);
    while(ser_.available()) ser_.read(); // readEmpty

  #if defined(BINARY)
    uint8_t retval = sendBinCommand({rd::CMD_LOGO|0x80, 1}, 100000, true);
    while(ser_.available()) Console::console.printfBroadcast("0x%x\n", ser_.read());
    if(retval != (rd::CMD_NOP|0x80)) {
  #else
    if(sendStringAndWaitForOK(String((char)rd::CMD_LOGO)+"1") == false) {
  #endif

      bb::printf("failure, got 0x%x instead of 0x%x\n", retval, rd::CMD_NOP|0x80);
      // return RES_SUBSYS_COMM_ERROR;
    }
    bb::printf("OK\n");
  }

  operationStatus_ = RES_OK;
  started_ = true;

  return RES_OK;
}
	
Result Display::stop(ConsoleStream *stream) {
  Result res = RES_OK;

#if defined(BINARY)
  if(sendBinCommand({rd::CMD_LOGO|0x80, 1}, 1, true) != (rd::CMD_NOP|0x80)) 
    res = RES_SUBSYS_COMM_ERROR;
#else
  if(sendStringAndWaitForOK(String((char)rd::CMD_LOGO)+"1") == false) res = RES_SUBSYS_COMM_ERROR;
#endif

  started_ = false;
  return res;
}
	
Result Display::step() {
  return RES_OK;
}

String Display::sendStringAndWaitForResponse(const String& str, int timeout, bool nl) {
  if(!isLeftRemote) {
    bb::printf("Display::sendStringAndWaitForResponse() called in right remote, only defined for left remote\n");
    return "";
  }

  ser_.print(str);
  if(nl) {
    ser_.print("\n");
  }
  ser_.flush();

  while(!ser_.available() && timeout>=0) {
    delay(1);
    timeout--;
  }

  if(!ser_.available()) return "";

  String retval;
  if(readString(retval)) {
    return retval;
  }

  return "";
}
  
bool Display::sendStringAndWaitForOK(const String& str, int timeout, bool nl) {
  String result = sendStringAndWaitForResponse(str, timeout, nl);
  //Console::console.printfBroadcast("\"%s\" ==> \"%s\"", str.c_str(), result.c_str());
  if(result.equals("OK.\r\n")) return true;
  return false;
}

uint8_t Display::sendBinCommand(const std::vector<uint8_t>& cmd, int timeout, bool waitForResponse) {
  if(!isLeftRemote) {
    bb::printf("Display::sendStringAndWaitForResponse() called in right remote, only defined for left remote\n");
    return 0;
  }

  // Commands that don't wait still get acknowledged by the display. Drop those stale acks first, so a waiting
  // command really waits for its own reply (and thereby for the display to catch up).
  if(waitForResponse) {
    while(ser_.available()) ser_.read();
  }

  //Console::console.printfBroadcast("Sending... ");
  for(auto byte: cmd) {
    //Console::console.printfBroadcast("%x ", byte);
    ser_.write(byte);
  }
  //Console::console.printfBroadcast("\n");

  if(!waitForResponse) return rd::CMD_NOP|0x80;
  
  while(!ser_.available() && timeout >= 0) {
    delayMicroseconds(100); 
    timeout--;
  }

  if(!ser_.available()) {
    bb::printf("Timeout waiting for display reply sending ");
    for(auto byte: cmd) {
      bb::printf("%x ", byte);
    }
    bb::printf("\n");
    return 0;
  }

  //bb::printf("Available with %dus remaining.\n", timeout);

  uint8_t retval = 0;
  while(ser_.available()) {
    retval = ser_.read();
    //Console::console.printfBroadcast("Read 0x%x\n", retval);
  }
  return retval;
}

bool Display::readString(String& str, unsigned char terminator) {
  if(!isLeftRemote) {
    bb::printf("Display::sendStringAndWaitForResponse() called in right remote, only defined for left remote\n");
    return false;
  }

	while(true) {
		int to = 0;
		while(!ser_.available()) {
			delay(1);
			to++;
			if(to >= 1000) {
        Console::console.printfBroadcast("Timeout! Read so far: \"%s\"\n", str.c_str());
				return false;
			}
		}
		unsigned char c = (unsigned char)ser_.read();
		str += (char)c;
		if(c == terminator) return true;
	}
  return false;
}

Result Display::cls() {
#if defined(BINARY)
  if(sendBinCommand({rd::CMD_CLS|0x80}) != (rd::CMD_NOP|0x80)) return RES_SUBSYS_COMM_ERROR;
#else
  if(!sendStringAndWaitForOK(String((char)rd::CMD_CLS))) return RES_SUBSYS_COMM_ERROR;
#endif
  return RES_OK;
}

Result Display::text(uint8_t x, uint8_t y, uint8_t color, const String& text) {
#if defined(BINARY)
  std::vector<uint8_t> vec = {rd::CMD_TEXT|0x80, x, y, color};
  for(int i=0; i<text.length(); i++) vec.push_back(text[i]);
  vec.push_back(0);
  sendBinCommand(vec, 500, true);
#else
  String str = String((char)rd::CMD_TEXT) + x + "," + y + "," + color + ",\"" + text + "\"";
  if(!sendStringAndWaitForOK(str)) return RES_SUBSYS_COMM_ERROR; 
#endif
  return RES_OK;
}

Result Display::hline(uint8_t x, uint8_t y, uint8_t width, uint8_t color) {
#if defined(BINARY)
   if(sendBinCommand({rd::CMD_HLINE|0x80, x, y, width, color}) != (rd::CMD_NOP|0x80))
    return RES_SUBSYS_COMM_ERROR;
#else
  String str = String((char)rd::CMD_HLINE) + x + "," + y + "," + width + "," + color;
  if(!sendStringAndWaitForOK(str)) return RES_SUBSYS_COMM_ERROR;
#endif
  return RES_OK;
}

Result Display::vline(uint8_t x, uint8_t y, uint8_t height, uint8_t color) {
#if defined(BINARY)
   if(sendBinCommand({rd::CMD_VLINE|0x80, x, y, height, color}) != (rd::CMD_NOP|0x80))
    return RES_SUBSYS_COMM_ERROR;
#else
  String str = String((char)rd::CMD_VLINE) + x + "," + y + "," + height + "," + color;
  if(!sendStringAndWaitForOK(str)) return RES_SUBSYS_COMM_ERROR;
#endif
  return RES_OK;
}

Result Display::line(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, uint8_t color) {
#if defined(BINARY)
   if(sendBinCommand({rd::CMD_LINE|0x80, x1, y1, x2, y2, color}) != (rd::CMD_NOP|0x80))
    return RES_SUBSYS_COMM_ERROR;
#else
  String str = String((char)rd::CMD_LINE) + x1 + "," + y1 + "," + x2 + "," + y2 + color;
  if(!sendStringAndWaitForOK(str)) return RES_SUBSYS_COMM_ERROR;
#endif
  return RES_OK;
}


Result Display::rect(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, uint8_t color, bool filled) {
  uint8_t cmd = filled ? rd::CMD_FILLEDRECT : rd::CMD_RECT;

#if defined(BINARY)
  //if(filled) Console::console.printfBroadcast("R %d %d %d %d 0x%x\n", x1, y1, x2, y2, color);
  if(sendBinCommand({(uint8_t)(cmd|0x80), x1, y1, x2, y2, color}) != (rd::CMD_NOP|0x80))
    return RES_SUBSYS_COMM_ERROR;
#else
  String str = String((char)cmd) + x1 + "," + y1 + "," + x2 + "," + y2 + "," + color;
  if(!sendStringAndWaitForOK(str)) return RES_SUBSYS_COMM_ERROR;
#endif
  return RES_OK;
}

Result Display::circle(uint8_t x, uint8_t y, uint8_t radius, uint8_t color, bool filled) {
  uint8_t cmd = filled ? rd::CMD_FILLEDCIRCLE : rd::CMD_CIRCLE;

#if defined(BINARY)
  if(sendBinCommand({BINCMD(cmd), x, y, radius, color}) != BINCMD(rd::CMD_NOP))
    return RES_SUBSYS_COMM_ERROR;
#else
  String str = String((char)cmd) + x + "," + y + "," + radius + "," + color;
  if(!sendStringAndWaitForOK(str)) return RES_SUBSYS_COMM_ERROR;
#endif
  return RES_OK;
}


Result Display::plot(uint8_t x, uint8_t y, uint8_t color) {
#if defined(BINARY)
   if(sendBinCommand({rd::CMD_POINT|0x80, x, y, color}) != (rd::CMD_NOP|0x80))
    return RES_SUBSYS_COMM_ERROR;
#else
  String str = String((char)rd::CMD_POINT) + x + "," + y + "," + color;
  if(!sendStringAndWaitForOK(str)) return RES_SUBSYS_COMM_ERROR;
#endif
  return RES_OK;
}

Result Display::setLED(Display::WhichLED which, uint8_t r, uint8_t g, uint8_t b) {
  if(which == LED_BOTH) {
    statusPixels_.setPixelColor(0, r, g, b);
    statusPixels_.setPixelColor(1, r, g, b);
  }
  else {
    if(which == LED_STATUS) {
      statusPixels_.setPixelColor(0, r, g, b);
    } 
    if(which == LED_COMM) {
      statusPixels_.setPixelColor(1, r, g, b);
    }
  }
  
  statusPixels_.show();
  return RES_OK;
}

Result Display::setLED(WhichLED which, WhatColor color) {
  switch(color) {
    case LED_RED: return setLED(which, 255, 0, 0); break;
    case LED_GREEN: return setLED(which, 0, 255, 0); break;
    case LED_BLUE: return setLED(which, 0, 0, 255); break;
    case LED_YELLOW: return setLED(which, 255, 255, 0); break;
    case LED_WHITE: return setLED(which, 255, 255, 255); break;
    case LED_OFF: default: return setLED(which, 0, 0, 0); break;
  }
  return RES_COMMON_NOT_IN_LIST;
}

Result Display::flashLED(WhichLED which, uint8_t iterations, uint8_t millisOn, uint8_t millisOff, uint8_t r, uint8_t g, uint8_t b) {
  for(int i=0; i<iterations; i++) {
    setLED(which, r, g, b);
    delay(millisOn);
    setLED(which, 0, 0, 0);
    delay(millisOff);
  }
  return RES_OK;
}

void Display::setLEDBrightness(uint8_t brightness) {
  statusPixels_.setBrightness(brightness);
  statusPixels_.show();
}