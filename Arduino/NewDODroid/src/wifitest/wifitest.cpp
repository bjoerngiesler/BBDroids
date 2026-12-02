// WiFi round-trip test for the MKR WiFi 1010 (NINA-W102 over WiFiNINA): is the radio too weak for Monaco over
// UDP, or was it the way it was used?
//
//   pio run -e wifitest -t upload        (replaces the droid firmware -- and erases its pairing and parameters)
//   pio device monitor -b 115200         status every 5 s
//
// The board opens an access point (WIFITEST_SSID, WPA2 key WIFITEST_KEY, channel WIFITEST_CHANNEL), switches WiFi
// power saving off *after* the AP is up, and echoes every UDP packet on port WIFITEST_PORT back to its sender.
// It polls for packets once every WIFITEST_LOOP_MS (10 ms: the droid's runloop; 0: as fast as it can), so the
// round trips include the time a packet waits for the droid's loop. Measure from the Mac with
// BBRemotes/tools/wifi_rtt.py after joining the access point.
#include <Arduino.h>
#include <WiFiNINA.h>
#include <WiFiUdp.h>

#if !defined(WIFITEST_SSID)
#define WIFITEST_SSID "DO-WiFiTest"
#endif
#if !defined(WIFITEST_KEY)
#define WIFITEST_KEY "monacotest"
#endif
#if !defined(WIFITEST_CHANNEL)
#define WIFITEST_CHANNEL 6
#endif
#if !defined(WIFITEST_PORT)
#define WIFITEST_PORT 7777
#endif
#if !defined(WIFITEST_LOOP_MS)
#define WIFITEST_LOOP_MS 10
#endif

static WiFiUDP udp;
static unsigned long nextTick = 0, lastReport = 0;
static unsigned long echoed = 0, polls = 0, sumEchoUs = 0, maxEchoUs = 0, maxPollUs = 0;

void setup() {
    Serial.begin(115200);
    unsigned long t0 = millis();
    while(!Serial && millis() - t0 < 3000) {}
    Serial.println("\nwifitest: MKR WiFi 1010 UDP echo");

    if(WiFi.status() == WL_NO_MODULE) { Serial.println("No WiFi module (NINA) found"); while(true) {} }
    Serial.print("NINA firmware "); Serial.println(WiFi.firmwareVersion());

    int st = WiFi.beginAP(WIFITEST_SSID, WIFITEST_KEY, WIFITEST_CHANNEL);
    if(st != WL_AP_LISTENING) { Serial.print("beginAP failed, status "); Serial.println(st); while(true) {} }
    WiFi.noLowPowerMode();   // after the AP is up: whether the setting survives beginAP() is one of the questions
    udp.begin(WIFITEST_PORT);
    Serial.print("AP \""); Serial.print(WIFITEST_SSID); Serial.print("\" key \""); Serial.print(WIFITEST_KEY);
    Serial.print("\" channel "); Serial.print(WIFITEST_CHANNEL); Serial.print(", echo on ");
    Serial.print(WiFi.localIP()); Serial.print(":"); Serial.print(WIFITEST_PORT);
    Serial.print(", loop "); Serial.print(WIFITEST_LOOP_MS); Serial.println(" ms");
    nextTick = millis();
}

void loop() {
#if WIFITEST_LOOP_MS > 0
    // the droid's loop: busy until the next tick (its control code runs meanwhile), then the transports get polled
    while((long)(millis() - nextTick) < 0) {}
    nextTick += WIFITEST_LOOP_MS;
#endif
    unsigned long p0 = micros();
    polls++;
    uint8_t buf[64];
    while(udp.parsePacket() > 0) {
        unsigned long e0 = micros();
        int len = udp.read(buf, sizeof(buf));
        IPAddress ip = udp.remoteIP();
        uint16_t port = udp.remotePort();
        if(len > 0) {
            udp.beginPacket(ip, port);
            udp.write(buf, len);
            udp.endPacket();
            echoed++;
        }
        unsigned long e = micros() - e0;
        sumEchoUs += e;
        if(e > maxEchoUs) maxEchoUs = e;
    }
    unsigned long p = micros() - p0;
    if(p > maxPollUs) maxPollUs = p;

    if(millis() - lastReport >= 5000) {
        lastReport = millis();
        char line[160];
        snprintf(line, sizeof(line), "client %s  echoed %lu  echo avg %lu us max %lu us  poll max %lu us  (%lu polls)",
                 WiFi.status() == WL_AP_CONNECTED ? "yes" : "no", echoed, echoed ? sumEchoUs / echoed : 0, maxEchoUs, maxPollUs, polls);
        Serial.println(line);
        echoed = polls = sumEchoUs = maxEchoUs = maxPollUs = 0;
    }
}
