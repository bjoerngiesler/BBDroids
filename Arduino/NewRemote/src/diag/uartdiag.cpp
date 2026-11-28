// UART receive diagnostic for the left remote. Build and flash with: pio run -e uartdiag -t upload
// Runs nothing but the XBee UART (Serial1, D7/D6) and the display UART (Serial2, D8/D9), and watches the
// RX pins directly (gpio_get_level), independent of the UART peripheral:
//   - idle level: a connected, idle UART line sits HIGH. LOW means something pulls it down or nothing drives it.
//   - edges: if the peer answers, the RX pin must toggle. Edges but no bytes -> software/pin-mux problem.
//     No edges -> the signal never reaches the pin: hardware (level shifter, wiring, supply, ground) or the
//     peer doesn't answer.
// Loopback check without peripherals: bridge D6->D7 (XBee) or D9->D8 (display); the sent bytes must come back.
#include <Arduino.h>
#include <driver/gpio.h>

static const int XB_RX = D7, XB_TX = D6, DSP_RX = D8, DSP_TX = D9;
static const unsigned long XB_BAUDS[] = {9600, 115200, 230400};

// Sample pin for ms milliseconds while draining the UART; report level, edges and received bytes.
static void watch(const char* name, int pin, HardwareSerial& ser, unsigned long ms) {
    int idle = gpio_get_level((gpio_num_t)pin);
    int last = idle, edges = 0, bytes = 0;
    String rx;
    unsigned long start = millis();
    while(millis() - start < ms) {
        int l = gpio_get_level((gpio_num_t)pin);
        if(l != last) { edges++; last = l; }
        while(ser.available()) {
            int c = ser.read();
            bytes++;
            if(rx.length() < 48) { char buf[4]; snprintf(buf, sizeof(buf), "%02x ", c); rx += buf; }
        }
    }
    Serial.printf("  %-8s RX pin %2d: level at start %s, %4d edges, %3d bytes  %s\n",
                  name, pin, idle ? "HIGH" : "LOW ", edges, bytes, rx.c_str());
}

void setup() {
    Serial.begin(115200);
    delay(2000);
    Serial.printf("\nUART diag -- Arduino core %d.%d.%d\n", ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR, ESP_ARDUINO_VERSION_PATCH);
#if defined(DIAG_SETPINS)
    // Same pattern as the remote firmware: setPins() first, begin(baud) without pins later.
    Serial.println("Variant: setPins() before begin(baud)");
    Serial1.setPins(XB_RX, XB_TX);
    Serial2.setPins(DSP_RX, DSP_TX);
    Serial1.begin(XB_BAUDS[0]);
    Serial2.begin(921600);
#else
    Serial.println("Variant: pins passed to begin()");
    Serial1.begin(XB_BAUDS[0], SERIAL_8N1, XB_RX, XB_TX);
    Serial2.begin(921600, SERIAL_8N1, DSP_RX, DSP_TX);
#endif
}

void loop() {
    static int b = 0;
    unsigned long baud = XB_BAUDS[b];
    b = (b + 1) % (sizeof(XB_BAUDS)/sizeof(XB_BAUDS[0]));

    Serial.printf("XBee at %lu bps: guard time, \"+++\", expecting \"OK\\r\" (4f 4b 0d)\n", baud);
    Serial1.updateBaudRate(baud);
    while(Serial1.available()) Serial1.read();
    delay(1100);                       // XBee command mode guard time
    Serial1.print("+++");
    watch("XBee", XB_RX, Serial1, 1500);

    Serial.println("Display: NOP, expecting an acknowledge byte");
    while(Serial2.available()) Serial2.read();
    Serial2.write((uint8_t)('\n' | 0x80));   // rd::CMD_NOP | 0x80, as Display::sendBinCommand sends it
    watch("Display", DSP_RX, Serial2, 200);
    Serial.println();
}
