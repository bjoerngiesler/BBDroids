# HeadCam

Firmware for a camera in D-O's headbox, for the EKF-SLAM demo ([Utilities/EKFSLAM](../EKFSLAM)): a Seeed Studio
XIAO ESP32S3 Sense streams MJPEG over Wi-Fi and stamps every image with the time it was taken, on the droid's
clock. The laptop can then match images with telemetry exactly, without guessing the camera's delay.

## What it does

- **Stream:** `http://<ip>:81/stream`, MJPEG like the Arduino *CameraWebServer* example, SVGA (800x600, the largest size the OV2640 reads out
  in its fast mode). Each
  image carries `X-Timestamp` (this board's clock, seconds since boot, at the start of the frame), and, while
  synchronised with the droid, `X-Droid-Time` (the droid's `millis()` at the same moment, with fractions).
- **Clock synchronisation:** NewDODroid writes its time since boot (microseconds, 64 bit) to the HeadCam over
  I2C ten times a second. The HeadCam stamps each message on arrival and takes the smallest difference over the
  last 5 s as the offset. On a computer test (`test/test_clocksync.cpp`) with 2 ms of jitter and 30 ppm clock
  drift the error stays below 0.3 ms.
- **Without synchronisation** (droid firmware without it, no I2C connection, droid off) the images only carry
  `X-Timestamp`, and `slam.py` falls back to mapping the camera's clock by itself.
- `http://<ip>/` shows the stream and the synchronisation state, `http://<ip>/status` the state as JSON. The
  XIAO's user LED is on while synchronised; it blinks fast if the camera didn't start.

## Wiring

| XIAO | D-O |
|------|-----|
| 5V | 5 V |
| GND | GND |
| D4 (GPIO5) | I2C SDA (the bus the head board at 0x17 is on) |
| D5 (GPIO6) | I2C SCL |

The HeadCam answers at **0x18**. The bus runs at 1 MHz (NewDODroid `main.cpp`), as for the head board; the
pull-ups are already on the bus. Leave the Sense board's SD card out: its chip select shares GPIO21 with the LED.
The camera draws up to about 300 mA with Wi-Fi.

## Wi-Fi

By default the HeadCam opens an access point **HeadCam** (password `headcam-do`, see
[include/HeadCamConfig.h](include/HeadCamConfig.h)) at `192.168.4.1`: join it with the laptop. To join a
network instead (a phone or laptop hotspot; not eduroam), create `include/WifiSecrets.h`:

```
#define HEADCAM_STA_SSID "network"
#define HEADCAM_STA_PASSWORD "password"
```

The serial console (115200 baud) prints the address.

## Build

Open this folder in VS Code with PlatformIO and upload, or `pio run -t upload`. The droid needs NewDODroid with
the HeadCam synchronisation (it looks for the HeadCam every 5 s and says "HeadCam found" in its log).

Then, on the laptop:

```
python slam.py live --port <remote> --cam http://192.168.4.1:81/stream
```

The map's title and the camera image show `time: droid` once the images carry the droid's clock.
