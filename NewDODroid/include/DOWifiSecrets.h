#if !defined(DOWIFISECRETS_H)
#define DOWIFISECRETS_H

// Access point mode: D-O opens its own network. $MAC is replaced by the board's MAC address.
// Change the key before you use this; don't commit your own network's name and password.
static const bool   WIFI_AP_MODE = true;
static const String WIFI_SSID    = "DOWifi-$MAC";
static const String WIFI_WPA_KEY = "DOWifiKey";

#endif
