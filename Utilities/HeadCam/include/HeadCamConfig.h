// HeadCam settings. Wi-Fi: by default the camera opens its own access point. To join a network instead (a
// laptop or phone hotspot), create include/WifiSecrets.h (git ignores it) with
//     #define HEADCAM_STA_SSID "network"
//     #define HEADCAM_STA_PASSWORD "password"
#if !defined(HEADCAMCONFIG_H)
#define HEADCAMCONFIG_H

#if __has_include("WifiSecrets.h")
#include "WifiSecrets.h"
#endif

#define HEADCAM_AP_SSID       "HeadCam"
#define HEADCAM_AP_PASSWORD   "headcam-do"      // at least 8 characters (WPA2)

// I2C slave on the droid's bus, for the clock synchronisation (see main.cpp). XIAO pins D4 = GPIO5 (SDA) and
// D5 = GPIO6 (SCL); the bus runs at 1 MHz (NewDODroid main.cpp), like the head board at 0x17.
#define HEADCAM_I2C_ADDR      0x18
#define HEADCAM_I2C_SDA       5
#define HEADCAM_I2C_SCL       6
#define HEADCAM_I2C_FREQ      1000000

#define HEADCAM_FRAMESIZE     FRAMESIZE_SVGA    // 800x600, the OV2640's fast mode (larger sizes are scaled down from UXGA at
                                                // half the frame rate); calibrate at the resolution you use
#define HEADCAM_JPEG_QUALITY  12                // 0-63, lower is better
#define HEADCAM_XCLK_HZ       20000000          // camera clock; 10000000 for cameras on long flex cables that give
                                                // "Camera capture failed" (fewer frames per second)

#define HEADCAM_LED_PIN       21                // XIAO user LED (active low): on while synchronised with the droid

// XIAO ESP32S3 Sense camera pins (as in the Arduino CameraWebServer example)
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  10
#define SIOD_GPIO_NUM  40
#define SIOC_GPIO_NUM  39
#define Y9_GPIO_NUM    48
#define Y8_GPIO_NUM    11
#define Y7_GPIO_NUM    12
#define Y6_GPIO_NUM    14
#define Y5_GPIO_NUM    16
#define Y4_GPIO_NUM    18
#define Y3_GPIO_NUM    17
#define Y2_GPIO_NUM    15
#define VSYNC_GPIO_NUM 38
#define HREF_GPIO_NUM  47
#define PCLK_GPIO_NUM  13

#endif // HEADCAMCONFIG_H
