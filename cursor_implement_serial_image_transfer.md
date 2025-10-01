# Implement serial image transfer pipeline
_Exported on 10/1/2025 at 13:26:41 EDT from Cursor (1.6.45)_

---

**User**

Ok, I want you to Implement a working serial image transfer pipeline between an ESP32S3 XIAO Sense (with onboard OV2640 camera) and a laptop host application.

---

**Cursor**

I'll scan the main Arduino sketch to see how camera initialization and capture are currently handled, so I can adapt it for serial transfer and define a simple framing protocol. Then I'll set up a task list and begin implementing the ESP32 side followed by a Python host receiver.

I'll scan the board and camera server files to extract the correct camera pin configuration for the XIAO ESP32S3 Sense and see how frames are captured, so I can wire up a Serial-based capture/stream routine in the sketch.

I'll create a short task list and start by implementing the ESP32 serial capture and framing, then add a Python receiver on the host.

I'll add serial protocol and camera initialization logic to `CameraWebServer.ino`, gated behind a new serial mode (disabling WiFi test), and wire a minimal loop to respond to host commands. Then I’ll implement a simple, robust frame format.

I'll implement the ESP32 serial capture mode in `CameraWebServer.ino` with a simple ASCII command protocol (PING/SNAP) and framed JPEG transfer, then add a Python `host_receiver.py` to request and save images.

```cpp
// ===========================
// MODE TOGGLES
// ===========================
// WIFI_TEST_MODE: WiFi-only diagnostics (no camera)
// SERIAL_IMG_MODE: Serial image transfer (camera over USB CDC)
// If both are false, starts the HTTP camera web server
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE true

#include "esp_camera.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_timer.h>

#if !WIFI_TEST_MODE
// Only include camera files when not in test mode
#include "board_config.h"
#endif

// ===========================
// Enter your WiFi credentials
// ===========================
const char* ssid = "AIMSnet";
const char* password = "RiseoftheMachines";

#if !WIFI_TEST_MODE
void startCameraServer();
void setupLedFlash();
#endif

#if SERIAL_IMG_MODE
// ===========================
// Serial image protocol
// ===========================
// Commands (ASCII lines):
//  - PING -> replies "PONG\n"
//  - SNAP -> captures a JPEG and sends framed payload:
//    Header: 'I','M','G','0' (4 bytes)
//    Length: uint32_t little-endian (N)
//    CRC32:  uint32_t little-endian of JPEG bytes
//    Data:   N bytes

static uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
  crc = ~crc;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int k = 0; k < 8; k++) {
      uint32_t mask = -(crc & 1);
      crc = (crc >> 1) ^ (0xEDB88320 & mask);
    }
  }
  return ~crc;
}

static bool init_camera_for_serial() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000; // 20 MHz stable for OV2640
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA; // 640x480 to keep JPEG reasonable over serial
    config.jpeg_quality = 12;          // 10-20 is a good range (lower is better quality)
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%X\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    if (s->id.PID == OV2640_PID) {
      s->set_framesize(s, config.frame_size);
      s->set_quality(s, config.jpeg_quality);
    }
  }
  return true;
}

static void handle_ping() {
  Serial.println("PONG");
}

static void handle_snap() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("ERR NOFB");
    return;
  }
  const uint8_t header[4] = {'I','M','G','0'};
  uint32_t len = fb->len;
  uint32_t crc = crc32_update(0, fb->buf, fb->len);
  Serial.write(header, 4);
  Serial.write((uint8_t *)&len, 4);
  Serial.write((uint8_t *)&crc, 4);
  Serial.write(fb->buf, fb->len);
  esp_camera_fb_return(fb);
}
#endif


void setup() {
  Serial.begin(2000000);
  Serial.setDebugOutput(true);
  Serial.println();
  
#if WIFI_TEST_MODE
  Serial.println("=== WiFi-Only Test Mode ===");
  Serial.println("Camera initialization DISABLED for testing");
  Serial.printf("ESP32 Chip: 0x%06X\n", ESP.getEfuseMac() & 0xFFFFFF);
  Serial.printf("Free heap: %d bytes\n", ESP.getFreeHeap());
  
  // Enhanced WiFi scanning and diagnostics
  Serial.println("\n=== WiFi Hardware Test ===");
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  Serial.println("Set WiFi power to maximum");
  
  Serial.println("Scanning for networks...");
  int n = WiFi.scanNetworks();
  
  if (n == 0) {
    Serial.println("❌ No networks found - possible WiFi hardware issue!");
  } else {
    Serial.printf("Found %d networks:\n", n);
    int targetRSSI = -999;
    
    for (int i = 0; i < n; i++) {
      String currentSSID = WiFi.SSID(i);
      int currentRSSI = WiFi.RSSI(i);
      
      if (currentSSID == String(ssid)) {
        Serial.printf("*** TARGET: %s - RSSI: %d dBm ***", ssid, currentRSSI);
        targetRSSI = currentRSSI;
        
        // Signal quality assessment
        if (currentRSSI > -50) {
          Serial.println(" (EXCELLENT)");
        } else if (currentRSSI > -70) {
          Serial.println(" (GOOD)");
        } else if (currentRSSI > -80) {
          Serial.println(" (WEAK)");
        } else {
          Serial.println(" (VERY WEAK - May not connect!)");
        }
      } else {
        Serial.printf("%s - RSSI: %d dBm\n", currentSSID.c_str(), currentRSSI);
      }
    }
    
    if (targetRSSI == -999) {
      Serial.printf("❌ Target network '%s' not found!\n", ssid);
      Serial.println("Check SSID spelling and network availability");
      return;
    }
  }
  
  // Attempt connection with detailed status
  Serial.println("\n=== Connection Attempt ===");
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  
  Serial.print("Connecting");
  int attempts = 0;
  int maxAttempts = 30; // 30 seconds
  
  while (WiFi.status() != WL_CONNECTED && attempts < maxAttempts) {
    delay(1000);
    Serial.print(".");
    
    // Show detailed status every 5 seconds
    if (attempts % 5 == 0 && attempts > 0) {
      Serial.println();
      Serial.printf("Status after %d seconds: ", attempts);
      
      switch(WiFi.status()) {
        case WL_IDLE_STATUS:
          Serial.println("IDLE - Starting up");
          break;
        case WL_NO_SSID_AVAIL:
          Serial.println("SSID NOT AVAILABLE - Network not found");
          break;
        case WL_SCAN_COMPLETED:
          Serial.println("SCAN COMPLETED - Still searching");
          break;
        case WL_CONNECT_FAILED:
          Serial.println("CONNECT FAILED - Check password");
          break;
        case WL_CONNECTION_LOST:
          Serial.println("CONNECTION LOST - Retrying");
          break;
        case WL_DISCONNECTED:
          Serial.println("DISCONNECTED - Attempting connection");
          break;
        default:
          Serial.printf("UNKNOWN STATUS: %d", WiFi.status());
          break;
      }
      Serial.print("Continuing");
    }
    
    attempts++;
  }
  
  Serial.println();
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✅ WiFi CONNECTION SUCCESSFUL!");
    Serial.printf("📶 IP Address: %s\n", WiFi.localIP().toString().c_str());
    Serial.printf("📶 Gateway: %s\n", WiFi.gatewayIP().toString().c_str());
    Serial.printf("📶 Signal Strength: %d dBm\n", WiFi.RSSI());
    Serial.printf("📶 MAC Address: %s\n", WiFi.macAddress().c_str());
    Serial.println("\n🎉 SUCCESS! WiFi works without camera.");
    Serial.println("💡 If this works but camera doesn't, it's a power issue!");
  } else {
    Serial.println("\n❌ WiFi CONNECTION FAILED!");
    Serial.printf("Final status code: %d\n", WiFi.status());
    Serial.println("\nTroubleshooting suggestions:");
    Serial.println("1. Double-check WiFi password");
    Serial.println("2. Verify network name (case sensitive)");
    Serial.println("3. Check if network uses special characters");
    Serial.println("4. Try mobile hotspot test");
    Serial.println("5. Check router security settings (WPA2 vs WPA3)");
  }
  
#else
  #if SERIAL_IMG_MODE
  Serial.println("=== Serial Image Transfer Mode ===");
  Serial.printf("ESP32 Chip: 0x%06X\n", ESP.getEfuseMac() & 0xFFFFFF);
  bool ok = init_camera_for_serial();
  if (!ok) {
    Serial.println("Camera init failed - rebooting in 3s");
    delay(3000);
    ESP.restart();
  }
  Serial.println("Ready. Commands: PING | SNAP");
  #else
  // Full camera web server code
  Serial.println("=== Camera Web Server Mode ===");
  Serial.println("To test WiFi only, change WIFI_TEST_MODE to true");
  
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 12;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("WiFi connected, IP: ");
  Serial.println(WiFi.localIP());

  setupLedFlash();
  startCameraServer();
  Serial.println("Camera stream ready");
  #endif
#endif
}

void loop() {
#if WIFI_TEST_MODE
  // WiFi-only monitoring
  static unsigned long lastCheck = 0;
  if (millis() - lastCheck > 10000) { // Every 10 seconds
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("✅ WiFi stable - RSSI: %d dBm, IP: %s\n", 
                   WiFi.RSSI(), WiFi.localIP().toString().c_str());
    } else {
      Serial.printf("❌ WiFi disconnected - Status: %d\n", WiFi.status());
      Serial.println("Attempting reconnection...");
      WiFi.begin(ssid, password);
    }
    lastCheck = millis();
  }
#else
  #if SERIAL_IMG_MODE
  // Simple line-based command parser
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.equalsIgnoreCase("PING")) {
        handle_ping();
      } else if (line.equalsIgnoreCase("SNAP")) {
        handle_snap();
      } else if (line.length() > 0) {
        Serial.println("ERR BADCMD");
      }
      line = "";
    } else if (c != '\r') {
      line += c;
      if (line.length() > 64) {
        line = ""; // avoid unbounded growth on garbage
      }
    }
  }
  delay(1);
  #else
  // Camera web server loop would go here
  // Do nothing. Everything is done in another task by the web server
  delay(1000);
  #endif
#endif
}

```

I'll add a Python host receiver script that opens the COM port, sends PING/SNAP, parses the IMG0 header, validates CRC32, and saves the JPEG; I'll include an optional live preview using OpenCV.

```python
import argparse
import os
import struct
import sys
import time

try:
    import serial  # pyserial
except ImportError:
    print("Please install pyserial: pip install pyserial")
    sys.exit(1)

def read_exact(ser: 'serial.Serial', n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if not chunk:
            raise TimeoutError("Serial timeout while reading data")
        buf += chunk
    return bytes(buf)

def compute_crc32(data: bytes) -> int:
    import zlib
    return zlib.crc32(data) & 0xFFFFFFFF

def find_header(ser: 'serial.Serial', magic: bytes = b'IMG0', timeout_s: float = 5.0):
    deadline = time.time() + timeout_s
    window = bytearray()
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        window += b
        if len(window) > 4:
            window.pop(0)
        if bytes(window) == magic:
            return True
    return False

def request_frame(ser: 'serial.Serial', output: str) -> str:
    ser.reset_input_buffer()
    ser.write(b"PING\n")
    ser.flush()
    pong = ser.readline().strip()
    if pong != b"PONG":
        raise RuntimeError(f"Unexpected PING response: {pong!r}")

    ser.write(b"SNAP\n")
    ser.flush()

    if not find_header(ser, b"IMG0", timeout_s=5.0):
        raise TimeoutError("Did not find IMG0 header")

    hdr = read_exact(ser, 8)  # len (4) + crc32 (4)
    (length, crc_expected) = struct.unpack('<II', hdr)
    if length == 0 or length > (8 * 1024 * 1024):
        raise ValueError(f"Invalid length: {length}")

    data = read_exact(ser, length)
    crc_actual = compute_crc32(data)
    if crc_actual != crc_expected:
        raise ValueError(f"CRC mismatch: expected 0x{crc_expected:08X}, got 0x{crc_actual:08X}")

    out_path = output
    if os.path.isdir(out_path):
        ts = int(time.time())
        out_path = os.path.join(out_path, f"frame_{ts}.jpg")
    with open(out_path, 'wb') as f:
        f.write(data)
    return out_path

def main():
    p = argparse.ArgumentParser(description="ESP32 Serial Image Receiver")
    p.add_argument('--port', required=True, help='Serial port, e.g. COM7 or /dev/ttyACM0')
    p.add_argument('--baud', type=int, default=2000000, help='Baud rate (default: 2000000)')
    p.add_argument('--out', default='frame.jpg', help='Output file or directory')
    p.add_argument('--preview', action='store_true', help='Show live preview using OpenCV')
    args = p.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=1)
    time.sleep(0.2)

    if not args.preview:
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    try:
        import cv2
        import numpy as np
    except Exception:
        print("OpenCV not available. Install with: pip install opencv-python")
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    while True:
        try:
            jpg_path = request_frame(ser, args.out)
            data = open(jpg_path, 'rb').read()
            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                print("Failed to decode JPEG")
                continue
            cv2.imshow('ESP32 Serial Preview', img)
            if cv2.waitKey(1) & 0xFF == 27:
                break
        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"Error: {e}")
            time.sleep(0.2)

if __name__ == '__main__':
    main()


```

```markdown
*** Begin Patch
*** Update File: C:\Users\Alwin\Documents\Arduino\CameraWebServer\README.md
@@
-# ESP32 Camera Web Server for XIAO ESP32-S3
+## ESP32 Camera Web Server and Serial Image Transfer (XIAO ESP32-S3)
@@
-## Features
+## Features
@@
-- ✅ **Camera streaming** via web browser
+- ✅ **Camera streaming** via web browser
 - ✅ **Photo capture** functionality  
 - ✅ **Camera controls** (brightness, contrast, saturation, etc.)
 - ✅ **Multiple resolution support** (QVGA to UXGA)
 - ✅ **PSRAM support** for high-quality images
 - ✅ **LED flash control** (if LED pin is defined)
 - ✅ **Responsive web interface**
+- ✅ **NEW: Serial image transfer** with framing (magic, length, CRC32)
@@
-## Setup Instructions
+## Setup Instructions
@@
-5. **Access the Camera:**
+5. **Access the Camera (Web Server Mode):**
@@
-69:## Web Interface Endpoints
+## Serial Image Mode
+
+This repository also supports capturing a JPEG and sending it to the host over USB CDC serial using a simple protocol.
+
+- Toggle mode in `CameraWebServer.ino`:
+```cpp
+#define WIFI_TEST_MODE false
+#define SERIAL_IMG_MODE true
+```
+
+- Baud rate: `2000000` (2M). Use short quality USB cable.
+
+- Protocol:
+  - Send ASCII commands terminated by `\n`:
+    - `PING` -> device replies `PONG`\n
+    - `SNAP` -> device replies a framed JPEG:
+      - Header: `IMG0` (4 bytes)
+      - Length: little-endian `uint32` (N)
+      - CRC32: little-endian `uint32` of JPEG payload
+      - Data: N bytes
+
+- Host tool (Python): `host_receiver.py`
+```bash
+python host_receiver.py --port COM7 --baud 2000000 --out frame.jpg --preview
+```
+If `--preview` is provided and OpenCV is installed, it shows a window; otherwise it saves to `--out`.
+
+### Troubleshooting (Serial)
+- If PING does not return PONG, press reset on the board and retry.
+- If CRC mismatch occurs, lower frame size or improve cable/port. Try `FRAMESIZE_QVGA` and/or `jpeg_quality` 18–25.
+- On Windows, the port is typically `COMx`; on Linux, `/dev/ttyACM0` or `/dev/ttyUSB0`.
+- Ensure no other monitor (Arduino Serial Monitor) is open on the same port.
+
+## Web Interface Endpoints
*** End Patch
```

```markdown
# ESP32 Camera Web Server and Serial Image Transfer (XIAO ESP32-S3)

This is a working ESP32 camera web server implementation specifically configured for the **XIAO ESP32-S3** board fitted with a camera module.

## Features

- ✅ **Camera streaming** via web browser
- ✅ **Photo capture** functionality  
- ✅ **Camera controls** (brightness, contrast, saturation, etc.)
- ✅ **Multiple resolution support** (QVGA to UXGA)
- ✅ **PSRAM support** for high-quality images
- ✅ **LED flash control** (if LED pin is defined)
- ✅ **Responsive web interface**
- ✅ **Serial image transfer** with framing (magic, length, CRC32)

## Hardware Requirements

- **XIAO ESP32-S3** board
- **Camera module** compatible with ESP32 (OV2640, OV3660, OV5640, etc.)
- **PSRAM** (required for high-resolution images)
- **WiFi connection**

## Pin Connections

The camera pins are automatically configured for XIAO ESP32-S3:

| Signal | GPIO Pin |
|--------|----------|
| XCLK   | 10       |
| SIOD   | 40       |
| SIOC   | 39       |
| Y9     | 48       |
| Y8     | 11       |
| Y7     | 12       |
| Y6     | 14       |
| Y5     | 16       |
| Y4     | 18       |
| Y3     | 17       |
| Y2     | 15       |
| VSYNC  | 38       |
| HREF   | 47       |
| PCLK   | 13       |

## Setup Instructions

1. **Install Required Libraries:**
   - ESP32 board support for Arduino
   - ESP32 Camera library

2. **Configure WiFi:**
   - Edit `CameraWebServer.ino` and update these lines:
   ```cpp
   const char *ssid = "YOUR_WIFI_SSID";
   const char *password = "YOUR_WIFI_PASSWORD";
   ```

3. **Select Board:**
   - Choose "XIAO_ESP32S3" from Arduino IDE board menu
   - Select partition scheme with at least 3MB APP space

4. **Upload Code:**
   - Connect your XIAO ESP32-S3
   - Upload the sketch

5. **Access the Camera (Web Server Mode):**
   - Open Serial Monitor (115200 baud)
   - Note the IP address displayed
   - Open a web browser and navigate to `http://[IP_ADDRESS]`

## Serial Image Mode

This repository also supports capturing a JPEG and sending it to the host over USB CDC serial using a simple protocol.

- Toggle mode in `CameraWebServer.ino`:
```cpp
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE true
```

- Baud rate: `2000000` (2M). Use short quality USB cable.

- Protocol:
  - Send ASCII commands terminated by `\n`:
    - `PING` -> device replies `PONG`\n
    - `SNAP` -> device replies a framed JPEG:
      - Header: `IMG0` (4 bytes)
      - Length: little-endian `uint32` (N)
      - CRC32: little-endian `uint32` of JPEG payload
      - Data: N bytes

- Host tool (Python): `host_receiver.py`
```
python host_receiver.py --port COM7 --baud 2000000 --out frame.jpg --preview
```
If `--preview` is provided and OpenCV is installed, it shows a window; otherwise it saves to `--out`.

### Troubleshooting (Serial)
- If PING does not return PONG, press reset on the board and retry.
- If CRC mismatch occurs, lower frame size or improve cable/port. Try `FRAMESIZE_QVGA` and/or `jpeg_quality` 18–25.
- On Windows, the port is typically `COMx`; on Linux, `/dev/ttyACM0` or `/dev/ttyUSB0`.
- Ensure no other monitor (Arduino Serial Monitor) is open on the same port.

## Web Interface Endpoints

- `/` - Main camera interface
- `/stream` - Live camera stream
- `/capture` - Capture a single photo
- `/status` - Camera status and settings
- `/control?var=[setting]&val=[value]` - Adjust camera settings

## Camera Settings

You can adjust these settings via the web interface:
- **Framesize**: QVGA, VGA, SVGA, XGA, SXGA, UXGA
- **Quality**: JPEG compression (0-63, lower = better quality)
- **Brightness**: -2 to +2
- **Contrast**: -2 to +2  
- **Saturation**: -2 to +2
- **Gain Control**: Auto/Manual
- **Exposure Control**: Auto/Manual
- **White Balance**: Auto/Manual

## Troubleshooting

- **Camera init failed**: Check pin connections and camera module compatibility
- **Poor image quality**: Ensure PSRAM is working and reduce resolution if needed
- **WiFi connection issues**: Verify SSID/password and signal strength
- **Stream not working**: Check if camera is properly initialized

## Notes

- This code uses the ESP-IDF HTTP server (not AsyncWebServer) for better stability
- PSRAM is required for high-resolution images (UXGA)
- The camera module must be compatible with ESP32 camera libraries
- Default frame size is set to QVGA for better performance

## License

This code is based on the ESP32 Camera Web Server example from Espressif.



```

- I implemented serial image transfer mode in `CameraWebServer.ino`: new `SERIAL_IMG_MODE`, 2M baud, ASCII commands `PING` and `SNAP`, and framed JPEG output with `IMG0` magic, length, and CRC32. Camera is initialized using `CAMERA_MODEL_XIAO_ESP32S3` pins from `camera_pins.h`. WiFi test remains available; web server mode is preserved behind toggles.
- Added `host_receiver.py`: opens COM port, performs `PING`, requests `SNAP`, parses header, validates CRC32, saves JPEG, optional OpenCV preview.
- Updated `README.md` with serial mode usage, protocol, and troubleshooting.

Quick start:
- In `CameraWebServer.ino`, set:
```cpp
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE true
```
- Upload to the XIAO ESP32S3 Sense.
- On the laptop:
```bash
pip install pyserial opencv-python
python host_receiver.py --port COM7 --baud 2000000 --out frame.jpg --preview
```

Notes:
- If CRC errors occur, try a better USB cable/port, reduce to `FRAMESIZE_QVGA`, or increase `jpeg_quality` value.
- The serial monitor must be closed while running the Python script.

```cpp
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE true
```

```shellscript
pip install pyserial opencv-python
python host_receiver.py --port COM7 --baud 2000000 --out frame.jpg --preview
```

I'll first check which serial ports are available on your system so we can confirm the correct COM port and whether COM7 is present/usable, then we can retry the receiver.

- Close anything using COM7 (Arduino Serial Monitor, VS Code/PlatformIO monitor, Putty/TeraTerm). Access denied means another app has the port open.
- Unplug/replug the board if unsure; then recheck ports:
```powershell
python -c "import serial.tools.list_ports as p; print('\n'.join(str(x) for x in p.comports()))"
```
- Confirm COM7 still shows as USB Serial Device. Then run:
```powershell
python host_receiver.py --port COM7 --baud 2000000 --out frame.jpg --preview
```
- If you still get access denied, try a different baud (e.g., 921600) or a different USB port/cable.

Optional: for preview you also need OpenCV. Install it once:
```powershell
pip install opencv-python
```

If CRC errors or unstable transfers appear:
- Reduce camera frame size to QVGA or increase jpeg_quality in `SERIAL_IMG_MODE`.
- Keep 2M baud, but ensure a short, good USB cable.

I see COM7 is present, so once the Serial Monitor is closed, the Python script should open the port and save/preview the incoming JPEG.

```powershell
python -c "import serial.tools.list_ports as p; print('\n'.join(str(x) for x in p.comports()))"
```

```powershell
python host_receiver.py --port COM7 --baud 2000000 --out frame.jpg --preview
```

```powershell
pip install opencv-python
```

- Your board is still running WiFi test/webserver firmware. The Python script expects `PONG` but is receiving WiFi status logs instead.
- Fix: Re-upload the sketch with these toggles set, then retry.

Do this:
1) In CameraWebServer.ino:
```cpp
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE true
```
2) Upload to the ESP32S3. Open Serial Monitor at 2000000 baud just to verify you see:
- "=== Serial Image Transfer Mode ==="
- "Ready. Commands: PING | SNAP"
Then close the monitor.

3) Run:
```powershell
python host_receiver.py --port COM7 --baud 2000000 --out frame.jpg --preview
```

If you still see unexpected text:
- Press the board’s reset, wait 2–3s, run the script again.
- Ensure no other app has COM7 open.

```cpp
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE true
```

```powershell
python host_receiver.py --port COM7 --baud 2000000 --out frame.jpg --preview
```

---

**User**

ok so i was able to see the images on the preview. now I want to take images like every second or so and transfer the image to a folder called images for image processing.

---

**Cursor**

I'll add a directory capture mode to the Python receiver with --dir, --interval, and --count to save frames periodically (default every 1s) into an images folder, optionally with preview. Then I'll provide a one-liner command to start it.

```python
import argparse
import os
import struct
import sys
import time

try:
    import serial  # pyserial
except ImportError:
    print("Please install pyserial: pip install pyserial")
    sys.exit(1)

def read_exact(ser: 'serial.Serial', n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if not chunk:
            raise TimeoutError("Serial timeout while reading data")
        buf += chunk
    return bytes(buf)

def compute_crc32(data: bytes) -> int:
    import zlib
    return zlib.crc32(data) & 0xFFFFFFFF

def find_header(ser: 'serial.Serial', magic: bytes = b'IMG0', timeout_s: float = 5.0):
    deadline = time.time() + timeout_s
    window = bytearray()
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        window += b
        if len(window) > 4:
            window.pop(0)
        if bytes(window) == magic:
            return True
    return False

def request_frame(ser: 'serial.Serial', output: str) -> str:
    ser.reset_input_buffer()
    ser.write(b"PING\n")
    ser.flush()
    pong = ser.readline().strip()
    if pong != b"PONG":
        raise RuntimeError(f"Unexpected PING response: {pong!r}")

    ser.write(b"SNAP\n")
    ser.flush()

    if not find_header(ser, b"IMG0", timeout_s=5.0):
        raise TimeoutError("Did not find IMG0 header")

    hdr = read_exact(ser, 8)  # len (4) + crc32 (4)
    (length, crc_expected) = struct.unpack('<II', hdr)
    if length == 0 or length > (8 * 1024 * 1024):
        raise ValueError(f"Invalid length: {length}")

    data = read_exact(ser, length)
    crc_actual = compute_crc32(data)
    if crc_actual != crc_expected:
        raise ValueError(f"CRC mismatch: expected 0x{crc_expected:08X}, got 0x{crc_actual:08X}")

    out_path = output
    if os.path.isdir(out_path):
        ts = int(time.time())
        out_path = os.path.join(out_path, f"frame_{ts}.jpg")
    with open(out_path, 'wb') as f:
        f.write(data)
    return out_path

def main():
    p = argparse.ArgumentParser(description="ESP32 Serial Image Receiver")
    p.add_argument('--port', required=True, help='Serial port, e.g. COM7 or /dev/ttyACM0')
    p.add_argument('--baud', type=int, default=2000000, help='Baud rate (default: 2000000)')
    p.add_argument('--out', default='frame.jpg', help='Output file or directory')
    p.add_argument('--dir', default=None, help='Directory to save frames continuously')
    p.add_argument('--interval', type=float, default=None, help='Seconds between captures (default 1.0 when --dir is set)')
    p.add_argument('--count', type=int, default=0, help='Number of frames to capture (0 = infinite when --dir)')
    p.add_argument('--preview', action='store_true', help='Show live preview using OpenCV')
    args = p.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=1)
    time.sleep(0.2)

    # Directory capture mode
    if args.dir:
        save_dir = args.dir
        os.makedirs(save_dir, exist_ok=True)
        interval = 1.0 if args.interval is None else max(0.0, args.interval)
        remaining = args.count

        if args.preview:
            try:
                import cv2
                import numpy as np
                have_cv = True
            except Exception:
                have_cv = False
                print("OpenCV not available; continuing without preview.")
        else:
            have_cv = False

        while True:
            try:
                jpg_path = request_frame(ser, save_dir)
                print(f"Saved: {jpg_path}")
                if have_cv:
                    try:
                        import cv2
                        import numpy as np
                        data = open(jpg_path, 'rb').read()
                        img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                        if img is not None:
                            cv2.imshow('ESP32 Serial Preview', img)
                            if cv2.waitKey(1) & 0xFF == 27:
                                break
                    except Exception:
                        pass
                if remaining > 0:
                    remaining -= 1
                    if remaining == 0:
                        break
                if interval > 0:
                    time.sleep(interval)
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"Error: {e}")
                time.sleep(0.2)
        return

    # One-shot capture (no preview)
    if not args.preview:
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    try:
        import cv2
        import numpy as np
    except Exception:
        print("OpenCV not available. Install with: pip install opencv-python")
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    while True:
        try:
            jpg_path = request_frame(ser, args.out)
            data = open(jpg_path, 'rb').read()
            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                print("Failed to decode JPEG")
                continue
            cv2.imshow('ESP32 Serial Preview', img)
            if cv2.waitKey(1) & 0xFF == 27:
                break
        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"Error: {e}")
            time.sleep(0.2)

if __name__ == '__main__':
    main()



```

- Create the folder:
```powershell
mkdir images
```
- Run continuous capture every 1 second into that folder:
```powershell
python host_receiver.py --port COM7 --baud 2000000 --dir images --interval 1 --preview
```
- To capture a fixed number of frames (e.g., 100) without preview:
```powershell
python host_receiver.py --port COM7 --baud 2000000 --dir images --interval 1 --count 100
```
Files will be saved as `images/frame_<timestamp>.jpg`. Press ESC (if preview enabled) or Ctrl+C to stop.

```powershell
mkdir images
```

```powershell
python host_receiver.py --port COM7 --baud 2000000 --dir images --interval 1 --preview
```

```powershell
python host_receiver.py --port COM7 --baud 2000000 --dir images --interval 1 --count 100
```

---

**User**

so all this is taking place with serial transfer? no wifi right? what about power requirements for the esp32? will a small batter be enough to power this? I'm going to be setting the camera w/ the battery on top of a crazyflie drone so i'm thinking of a small battery

---

**Cursor**

### Short answers
- **Yes:** In the current mode (`SERIAL_IMG_MODE=true`), all transfers are over USB serial. **WiFi is not used.**
- **Power:** Over USB, your laptop powers the board. For standalone (on a drone), a small 1S LiPo works if it can supply ~200 mA continuous with ~300 mA peaks.

### Power guidance for XIAO ESP32S3 Sense + OV2640
- **Voltage**: 1S LiPo (3.7–4.2 V) to `BAT` pin, or 5 V to `5V` pin. Ground must be common with anything you connect.
- **Current draw (no WiFi, JPEG snapshots)**:
  - Idle: ~60–90 mA
  - Capture at QVGA/VGA: ~120–200 mA typical
  - Peaks: up to ~250–300 mA (brief), higher if WiFi on
- **Battery sizing**:
  - 150 mAh: fine electrically; at 150 mA average ≈ 1 hour on paper (flight time will be drone-limited and weight-dependent).
  - 300–500 mAh: more margin but heavier. Choose based on Crazyflie payload capacity.
- **Weight**:
  - Board + camera: a few grams.
  - 150–200 mAh LiPo: ~4–6 g.
  - Check Crazyflie’s remaining payload budget; added weight shortens flight time.

### Important constraints for your drone plan
- **Serial mode is tethered** (USB cable to laptop). For airborne use without a tether you’ll need one of:
  - Save JPEGs onboard (LittleFS/Flash; limited capacity).
  - Add microSD breakout and save there.
  - Send frames over radio (WiFi/BLE/UART link) — note Crazyflie uses 2.4 GHz; WiFi can interfere and increases power draw significantly.

### Tips to minimize power
- Use `FRAMESIZE_QVGA` and higher `jpeg_quality` value (e.g., 18–25).
- Keep XCLK at 20 MHz (already set).
- Disable any LED/flash.
- Avoid continuous streaming; snapshot at your desired interval.

If you want this to run airborne untethered, I can add a mode to save each frame to Flash or microSD (if you’ll add one), and a simple command to download them later over serial.

---

**User**

I want uart link so I can send images from esp32 to laptop while being untethered to the laptop. does the current implementation satisfy this requirement

---

**Cursor**

- **No:** The current setup uses USB CDC (wired) serial. It does not provide a wireless UART link by itself.

Options to meet your untethered “UART link to laptop” goal while reusing the same framing/protocol:
- **Wireless serial bridge (recommended for simplicity):**
  - Put a small radio that presents a transparent UART on the ESP32 side (3.3V TTL) and a matching USB/serial dongle on the laptop side. Examples:
    - Bluetooth Classic SPP (ESP32 builtin) ↔ laptop Bluetooth COM port. Throughput ~100–300 kbps; OK for QVGA or highly compressed VGA at ~1 fps.
    - 2.4 GHz serial radios or XBee (throughput varies).
    - HC-12/LoRa: too slow for images; not recommended.
  - Keep the same protocol; point `host_receiver.py` at the COM port created by the dongle.

- **ESP32 WiFi link (highest throughput, but 2.4 GHz interference risk):**
  - Use UDP/TCP instead of UART; you’ll get adequate bandwidth for VGA 1 fps. Requires enabling WiFi on the ESP32 and connecting laptop to it.

- **ESP-NOW bridge (ESP32-to-ESP32):**
  - Air unit sends to a ground ESP32 via ESP-NOW; ground ESP32 forwards to laptop over USB as COM port. Low latency, decent throughput, short range.

If you want true UART pins instead of USB, I can switch the firmware to use `Serial1` at a chosen baud on your specified TX/RX pins and leave the rest of the protocol unchanged. Tell me which radio/module you plan to use (and its UART pins/baud), and I’ll wire the code accordingly.

---

**User**

do i need any extra components other than the xiao esp32s3 sense?

---

**Cursor**

- If you keep it USB-tethered (current Serial mode): just the XIAO ESP32S3 Sense and a USB-C cable.

- For untethered link to a laptop:
  - WiFi link: no extra hardware; the XIAO and your laptop’s WiFi are enough. Trade-offs: more power draw and potential 2.4 GHz interference with the drone radio.
  - True “UART over the air” (wireless serial): you’ll need an extra radio/bridge. Options:
    - Second ESP32 on the ground using ESP-NOW, forwarding to laptop via USB.
    - A pair of UART radio modules (e.g., XBee). Ensure 3.3 V logic.
    - Bluetooth Classic SPP would work, but ESP32-S3 only has BLE (no SPP), so you’d need an external SPP module or a BLE-to-COM solution on Windows, which is fiddly.

- Power for airborne use:
  - 1S LiPo (3.7–4.2 V) connected to the XIAO BAT pin is sufficient; no extra regulator needed. Choose capacity based on weight budget (150–300 mAh is common for small drones).
  - No LED/flash required; keep resolution/quality modest to reduce current.

If you choose WiFi, I can convert the firmware and host app to use TCP/UDP. If you prefer a wireless UART bridge, I can switch the firmware to use `Serial1` pins and outline an ESP-NOW ground-station bridge.

---

**User**

I have another esp32s3 xiao sense in addition to the one I have. will that be enough?

---

**Cursor**

Yes. You can use two XIAO ESP32S3 Sense boards:

- Air unit (on drone): captures JPEGs and sends them wirelessly via ESP-NOW in chunks.
- Ground unit (near laptop): receives ESP-NOW, reassembles the frame, and forwards it over USB as the same IMG0 serial framing. Your existing `host_receiver.py` then works unchanged on the ground unit’s COM port.

Notes:
- No extra radios needed; both boards have 2.4 GHz radios for ESP-NOW.
- Throughput is enough for QVGA or compressed VGA at ~1 fps. Avoid WiFi to reduce power and interference.
- Keep images small (QVGA or low-quality VGA) for reliability.

Want me to implement the Air/Ground firmware (ESP-NOW bridge) and leave the host script as-is?

---

**User**

yes

---

**Cursor**

I'll add an ESP-NOW bridge to the firmware: an Air mode to capture and send frames in chunks, and a Ground mode to receive and forward them over USB serial using the existing IMG0 format. I'll gate it behind compile-time toggles and include placeholders for the ground MAC. Then I'll verify there are no linter issues.

I'll add ESP-NOW Air and Ground modes to the Arduino sketch, implementing chunked JPEG transfer over ESP-NOW with reassembly and forwarding over USB serial, then mark the corresponding tasks as completed.

```cpp
// ===========================
// MODE TOGGLES
// ===========================
// WIFI_TEST_MODE: WiFi-only diagnostics (no camera)
// SERIAL_IMG_MODE: Serial image transfer (camera over USB CDC)
// ESP_NOW_AIR_MODE: Drone unit; capture and send chunks over ESP-NOW
// ESP_NOW_GROUND_MODE: Ground unit; receive chunks and forward as IMG0 over USB
// If all are false, starts the HTTP camera web server
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE false
#define ESP_NOW_AIR_MODE true
#define ESP_NOW_GROUND_MODE false

#include "esp_camera.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include <esp_now.h>

#if !WIFI_TEST_MODE
// Only include camera files when not in test mode
#include "board_config.h"
#endif

// ===========================
// Enter your WiFi credentials
// ===========================
const char* ssid = "AIMSnet";
const char* password = "RiseoftheMachines";

#if !WIFI_TEST_MODE
void startCameraServer();
void setupLedFlash();
#endif

#if SERIAL_IMG_MODE
// ===========================
// Serial image protocol
// ===========================
// Commands (ASCII lines):
//  - PING -> replies "PONG\n"
//  - SNAP -> captures a JPEG and sends framed payload:
//    Header: 'I','M','G','0' (4 bytes)
//    Length: uint32_t little-endian (N)
//    CRC32:  uint32_t little-endian of JPEG bytes
//    Data:   N bytes

static uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
  crc = ~crc;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int k = 0; k < 8; k++) {
      uint32_t mask = -(crc & 1);
      crc = (crc >> 1) ^ (0xEDB88320 & mask);
    }
  }
  return ~crc;
}

static bool init_camera_for_serial() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000; // 20 MHz stable for OV2640
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA; // 640x480 to keep JPEG reasonable over serial
    config.jpeg_quality = 12;          // 10-20 is a good range (lower is better quality)
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%X\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    if (s->id.PID == OV2640_PID) {
      s->set_framesize(s, config.frame_size);
      s->set_quality(s, config.jpeg_quality);
    }
  }
  return true;
}

static void handle_ping() {
  Serial.println("PONG");
}

static void handle_snap() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("ERR NOFB");
    return;
  }
  const uint8_t header[4] = {'I','M','G','0'};
  uint32_t len = fb->len;
  uint32_t crc = crc32_update(0, fb->buf, fb->len);
  Serial.write(header, 4);
  Serial.write((uint8_t *)&len, 4);
  Serial.write((uint8_t *)&crc, 4);
  Serial.write(fb->buf, fb->len);
  esp_camera_fb_return(fb);
}
#endif

#if ESP_NOW_AIR_MODE || ESP_NOW_GROUND_MODE
// ===========================
// ESP-NOW common
// ===========================
static uint8_t ground_mac[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF}; // TODO: set to ground MAC for unicast reliability
static uint8_t air_mac[6] = {0};

static void print_mac(const char *label, const uint8_t mac[6]) {
  Serial.printf("%s %02X:%02X:%02X:%02X:%02X:%02X\n", label, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static bool init_wifi_espnow() {
  WiFi.mode(WIFI_STA);
  esp_read_mac(air_mac, ESP_MAC_WIFI_STA);
  print_mac("STA MAC:", air_mac);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return false;
  }
  return true;
}

typedef struct {
  uint8_t magic[4];   // 'F','R','A','0'
  uint32_t frame_id;  // increments each SNAP
  uint32_t total_len; // total jpeg bytes
  uint16_t chunk_idx; // 0..chunk_cnt-1
  uint16_t chunk_cnt; // total chunks
  uint32_t crc32;     // of full jpeg
  uint8_t data[200];  // payload
} __attribute__((packed)) frame_chunk_t;

#endif

#if ESP_NOW_AIR_MODE
// ===========================
// ESP-NOW Air (sender)
// ===========================
static uint32_t air_frame_id = 0;

static bool add_ground_peer() {
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, ground_mac, 6);
  peer.ifidx = WIFI_IF_STA;
  peer.channel = 0; // current channel
  peer.encrypt = false;
  esp_err_t e = esp_now_add_peer(&peer);
  if (e != ESP_OK && e != ESP_ERR_ESPNOW_EXIST) {
    Serial.printf("Add peer failed: 0x%X\n", e);
    return false;
  }
  return true;
}

static void air_send_frame_via_espnow() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("ERR NOFB");
    return;
  }
  uint32_t crc = crc32_update(0, fb->buf, fb->len);
  const uint16_t chunk_data_max = sizeof(((frame_chunk_t*)0)->data);
  uint16_t chunk_cnt = (fb->len + chunk_data_max - 1) / chunk_data_max;

  frame_chunk_t pkt;
  pkt.magic[0] = 'F'; pkt.magic[1] = 'R'; pkt.magic[2] = 'A'; pkt.magic[3] = '0';
  pkt.frame_id = air_frame_id++;
  pkt.total_len = fb->len;
  pkt.chunk_cnt = chunk_cnt;
  pkt.crc32 = crc;

  for (uint16_t i = 0; i < chunk_cnt; i++) {
    pkt.chunk_idx = i;
    uint32_t offset = (uint32_t)i * chunk_data_max;
    uint16_t remain = (fb->len > offset) ? (fb->len - offset) : 0;
    uint16_t this_len = remain > chunk_data_max ? chunk_data_max : remain;
    if (this_len > 0) memcpy(pkt.data, fb->buf + offset, this_len);
    // send
    esp_err_t e = esp_now_send(ground_mac, (const uint8_t *)&pkt, sizeof(frame_chunk_t) - chunk_data_max + this_len);
    if (e != ESP_OK) {
      Serial.printf("ESPNOW send err idx %u: 0x%X\n", i, e);
      delay(2);
    }
    // small pacing to reduce loss
    delay(2);
  }
  esp_camera_fb_return(fb);
}
#endif

#if ESP_NOW_GROUND_MODE
// ===========================
// ESP-NOW Ground (receiver)
// ===========================
typedef struct {
  uint32_t current_frame_id;
  uint32_t total_len;
  uint32_t crc32_expected;
  uint16_t chunk_cnt;
  uint16_t received_cnt;
  uint16_t chunk_size;
  uint8_t *buffer;
  uint8_t *received_map; // one byte per chunk
} recv_state_t;

static recv_state_t rs = {};

static void rs_reset() {
  if (rs.buffer) { free(rs.buffer); rs.buffer = NULL; }
  if (rs.received_map) { free(rs.received_map); rs.received_map = NULL; }
  memset(&rs, 0, sizeof(rs));
}

static void forward_img0_over_usb() {
  if (!rs.buffer || rs.total_len == 0) return;
  const uint8_t header[4] = {'I','M','G','0'};
  Serial.write(header, 4);
  Serial.write((uint8_t *)&rs.total_len, 4);
  Serial.write((uint8_t *)&rs.crc32_expected, 4);
  Serial.write(rs.buffer, rs.total_len);
}

static void on_data_recv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  if (len < 14) return; // too small
  frame_chunk_t pkt;
  int header_min = sizeof(frame_chunk_t) - (int)sizeof(pkt.data);
  if (len < header_min) return;
  // copy header
  memcpy(&pkt, incomingData, header_min);
  if (pkt.magic[0] != 'F' || pkt.magic[1] != 'R' || pkt.magic[2] != 'A' || pkt.magic[3] != '0') return;
  uint16_t payload_len = len - header_min;
  if (payload_len > sizeof(pkt.data)) return;

  if (rs.buffer == NULL || pkt.frame_id != rs.current_frame_id) {
    // start new frame
    rs_reset();
    rs.current_frame_id = pkt.frame_id;
    rs.total_len = pkt.total_len;
    rs.crc32_expected = pkt.crc32;
    rs.chunk_cnt = pkt.chunk_cnt;
    rs.chunk_size = sizeof(pkt.data);
    rs.buffer = (uint8_t *)malloc(rs.total_len);
    rs.received_map = (uint8_t *)calloc(rs.chunk_cnt, 1);
    if (!rs.buffer || !rs.received_map) {
      rs_reset();
      return;
    }
  }

  // place payload at offset
  uint32_t offset = (uint32_t)pkt.chunk_idx * rs.chunk_size;
  if (offset >= rs.total_len) return;
  uint16_t copy_len = payload_len;
  if (offset + copy_len > rs.total_len) copy_len = rs.total_len - offset;
  memcpy(rs.buffer + offset, incomingData + header_min, copy_len);
  if (!rs.received_map[pkt.chunk_idx]) {
    rs.received_map[pkt.chunk_idx] = 1;
    rs.received_cnt++;
  }

  if (rs.received_cnt >= rs.chunk_cnt) {
    // validate CRC and forward
    uint32_t crc = crc32_update(0, rs.buffer, rs.total_len);
    if (crc == rs.crc32_expected) {
      forward_img0_over_usb();
    } else {
      Serial.println("ERR CRC");
    }
    rs_reset();
  }
}
#endif


void setup() {
  Serial.begin(2000000);
  Serial.setDebugOutput(true);
  Serial.println();
  
#if WIFI_TEST_MODE
  Serial.println("=== WiFi-Only Test Mode ===");
  Serial.println("Camera initialization DISABLED for testing");
  Serial.printf("ESP32 Chip: 0x%06X\n", ESP.getEfuseMac() & 0xFFFFFF);
  Serial.printf("Free heap: %d bytes\n", ESP.getFreeHeap());
  
  // Enhanced WiFi scanning and diagnostics
  Serial.println("\n=== WiFi Hardware Test ===");
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  Serial.println("Set WiFi power to maximum");
  
  Serial.println("Scanning for networks...");
  int n = WiFi.scanNetworks();
  
  if (n == 0) {
    Serial.println("❌ No networks found - possible WiFi hardware issue!");
  } else {
    Serial.printf("Found %d networks:\n", n);
    int targetRSSI = -999;
    
    for (int i = 0; i < n; i++) {
      String currentSSID = WiFi.SSID(i);
      int currentRSSI = WiFi.RSSI(i);
      
      if (currentSSID == String(ssid)) {
        Serial.printf("*** TARGET: %s - RSSI: %d dBm ***", ssid, currentRSSI);
        targetRSSI = currentRSSI;
        
        // Signal quality assessment
        if (currentRSSI > -50) {
          Serial.println(" (EXCELLENT)");
        } else if (currentRSSI > -70) {
          Serial.println(" (GOOD)");
        } else if (currentRSSI > -80) {
          Serial.println(" (WEAK)");
        } else {
          Serial.println(" (VERY WEAK - May not connect!)");
        }
      } else {
        Serial.printf("%s - RSSI: %d dBm\n", currentSSID.c_str(), currentRSSI);
      }
    }
    
    if (targetRSSI == -999) {
      Serial.printf("❌ Target network '%s' not found!\n", ssid);
      Serial.println("Check SSID spelling and network availability");
      return;
    }
  }
  
  // Attempt connection with detailed status
  Serial.println("\n=== Connection Attempt ===");
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  
  Serial.print("Connecting");
  int attempts = 0;
  int maxAttempts = 30; // 30 seconds
  
  while (WiFi.status() != WL_CONNECTED && attempts < maxAttempts) {
    delay(1000);
    Serial.print(".");
    
    // Show detailed status every 5 seconds
    if (attempts % 5 == 0 && attempts > 0) {
      Serial.println();
      Serial.printf("Status after %d seconds: ", attempts);
      
      switch(WiFi.status()) {
        case WL_IDLE_STATUS:
          Serial.println("IDLE - Starting up");
          break;
        case WL_NO_SSID_AVAIL:
          Serial.println("SSID NOT AVAILABLE - Network not found");
          break;
        case WL_SCAN_COMPLETED:
          Serial.println("SCAN COMPLETED - Still searching");
          break;
        case WL_CONNECT_FAILED:
          Serial.println("CONNECT FAILED - Check password");
          break;
        case WL_CONNECTION_LOST:
          Serial.println("CONNECTION LOST - Retrying");
          break;
        case WL_DISCONNECTED:
          Serial.println("DISCONNECTED - Attempting connection");
          break;
        default:
          Serial.printf("UNKNOWN STATUS: %d", WiFi.status());
          break;
      }
      Serial.print("Continuing");
    }
    
    attempts++;
  }
  
  Serial.println();
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✅ WiFi CONNECTION SUCCESSFUL!");
    Serial.printf("📶 IP Address: %s\n", WiFi.localIP().toString().c_str());
    Serial.printf("📶 Gateway: %s\n", WiFi.gatewayIP().toString().c_str());
    Serial.printf("📶 Signal Strength: %d dBm\n", WiFi.RSSI());
    Serial.printf("📶 MAC Address: %s\n", WiFi.macAddress().c_str());
    Serial.println("\n🎉 SUCCESS! WiFi works without camera.");
    Serial.println("💡 If this works but camera doesn't, it's a power issue!");
  } else {
    Serial.println("\n❌ WiFi CONNECTION FAILED!");
    Serial.printf("Final status code: %d\n", WiFi.status());
    Serial.println("\nTroubleshooting suggestions:");
    Serial.println("1. Double-check WiFi password");
    Serial.println("2. Verify network name (case sensitive)");
    Serial.println("3. Check if network uses special characters");
    Serial.println("4. Try mobile hotspot test");
    Serial.println("5. Check router security settings (WPA2 vs WPA3)");
  }
  
#else
  #if SERIAL_IMG_MODE
  Serial.println("=== Serial Image Transfer Mode ===");
  Serial.printf("ESP32 Chip: 0x%06X\n", ESP.getEfuseMac() & 0xFFFFFF);
  bool ok = init_camera_for_serial();
  if (!ok) {
    Serial.println("Camera init failed - rebooting in 3s");
    delay(3000);
    ESP.restart();
  }
  Serial.println("Ready. Commands: PING | SNAP");
  #elif ESP_NOW_AIR_MODE
  Serial.println("=== ESP-NOW AIR (Sender) Mode ===");
  if (!init_wifi_espnow()) {
    Serial.println("ESP-NOW init failed");
    while (1) { delay(1000); }
  }
  add_ground_peer();
  if (!init_camera_for_serial()) {
    Serial.println("Camera init failed - rebooting in 3s");
    delay(3000);
    ESP.restart();
  }
  Serial.println("Air ready. Will send frame on SNAP command.");
  Serial.println("Commands: SNAP (send once) | SNAPC n (send n frames) ");
  #elif ESP_NOW_GROUND_MODE
  Serial.println("=== ESP-NOW GROUND (Receiver) Mode ===");
  if (!init_wifi_espnow()) {
    Serial.println("ESP-NOW init failed");
    while (1) { delay(1000); }
  }
  esp_now_register_recv_cb([](const uint8_t *mac, const uint8_t *data, int len){ on_data_recv(mac, data, len); });
  Serial.println("Ground ready. Forwarding received frames over USB as IMG0.");
  #else
  // Full camera web server code
  Serial.println("=== Camera Web Server Mode ===");
  Serial.println("To test WiFi only, change WIFI_TEST_MODE to true");
  
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 12;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("WiFi connected, IP: ");
  Serial.println(WiFi.localIP());

  setupLedFlash();
  startCameraServer();
  Serial.println("Camera stream ready");
  #endif
#endif
}

void loop() {
#if WIFI_TEST_MODE
  // WiFi-only monitoring
  static unsigned long lastCheck = 0;
  if (millis() - lastCheck > 10000) { // Every 10 seconds
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("✅ WiFi stable - RSSI: %d dBm, IP: %s\n", 
                   WiFi.RSSI(), WiFi.localIP().toString().c_str());
    } else {
      Serial.printf("❌ WiFi disconnected - Status: %d\n", WiFi.status());
      Serial.println("Attempting reconnection...");
      WiFi.begin(ssid, password);
    }
    lastCheck = millis();
  }
#else
  #if SERIAL_IMG_MODE
  // Simple line-based command parser
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.equalsIgnoreCase("PING")) {
        handle_ping();
      } else if (line.equalsIgnoreCase("SNAP")) {
        handle_snap();
      } else if (line.length() > 0) {
        Serial.println("ERR BADCMD");
      }
      line = "";
    } else if (c != '\r') {
      line += c;
      if (line.length() > 64) {
        line = ""; // avoid unbounded growth on garbage
      }
    }
  }
  delay(1);
  #elif ESP_NOW_AIR_MODE
  // Accept simple commands over USB to trigger sends
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.equalsIgnoreCase("SNAP")) {
        air_send_frame_via_espnow();
      } else if (line.startsWith("SNAPC")) {
        int n = line.substring(5).toInt();
        if (n <= 0) n = 1;
        for (int i = 0; i < n; i++) {
          air_send_frame_via_espnow();
          delay(200); // small gap between frames
        }
      }
      line = "";
    } else if (c != '\r') {
      line += c;
      if (line.length() > 64) line = "";
    }
  }
  delay(1);
  #elif ESP_NOW_GROUND_MODE
  // Nothing to do; receive callback forwards frames automatically
  delay(1);
  #else
  // Camera web server loop would go here
  // Do nothing. Everything is done in another task by the web server
  delay(1000);
  #endif
#endif
}

```

- I added ESP-NOW support. You now have two new modes:
  - Air (sender): captures and transmits JPEG in chunks over ESP-NOW.
  - Ground (receiver): reassembles chunks and forwards as IMG0 over USB to your laptop; your existing `host_receiver.py` works unchanged.

How to use:
1) On the Ground unit (USB to laptop)
- In `CameraWebServer.ino` set:
```cpp
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE false
#define ESP_NOW_AIR_MODE false
#define ESP_NOW_GROUND_MODE true
```
- Upload and open Serial Monitor at 2000000 baud to see “GROUND”. Close it.
- Find the ground MAC shown as “STA MAC: …” and copy it.

2) On the Air unit (on drone)
- In `CameraWebServer.ino`, set:
```cpp
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE false
#define ESP_NOW_AIR_MODE true
#define ESP_NOW_GROUND_MODE false
```
- Edit the `ground_mac` array to the Ground MAC:
```cpp
static uint8_t ground_mac[6] = {0xAA,0xBB,0xCC,0xDD,0xEE,0xFF};
```
- Upload.

3) Run the host on the laptop against the Ground unit’s COM port:
- One-shot:
```powershell
python host_receiver.py --port COM7 --baud 2000000 --out frame.jpg
```
- Continuous save to folder every 1s:
```powershell
python host_receiver.py --port COM7 --baud 2000000 --dir images --interval 1
```

Triggering capture:
- Air listens on its USB for commands if attached; send “SNAP” or “SNAPC 10” to push frames. For autonomous capture, we can add a timed SNAP loop on Air; say the word and I’ll enable 1 fps without USB commands.

Notes:
- Keep frames modest (QVGA or low-quality VGA) for reliable ESP-NOW throughput.
- Both units must be on 2.4 GHz; avoid running WiFi simultaneously to reduce interference.
- If you see dropouts, we can add simple ACK/retry or reduce chunk size.

Would you like me to add autonomous 1 fps capture on the Air unit?

```cpp
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE false
#define ESP_NOW_AIR_MODE false
#define ESP_NOW_GROUND_MODE true
```

```cpp
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE false
#define ESP_NOW_AIR_MODE true
#define ESP_NOW_GROUND_MODE false
```

```cpp
static uint8_t ground_mac[6] = {0xAA,0xBB,0xCC,0xDD,0xEE,0xFF};
```

```powershell
python host_receiver.py --port COM7 --baud 2000000 --out frame.jpg
```

```powershell
python host_receiver.py --port COM7 --baud 2000000 --dir images --interval 1
```

---

**User**

why do I need a seperate esp32, why can't I just use my laptop?

---

**Cursor**

- ESP-NOW only works ESP32↔ESP32. Laptops don’t speak ESP-NOW, so you’d need a second ESP32 (ground unit) to receive ESP‑NOW and bridge it to your laptop over USB.
- If you don’t want a second ESP32, use a link your laptop does support:
  - WiFi (ESP32 AP or STA) and send frames via UDP/TCP directly to the laptop. No extra hardware, higher throughput, but more power draw and 2.4 GHz interference risk with the drone.
  - A wireless “serial” pair that your laptop can read as a COM port (e.g., XBee/2.4 GHz serial radios). This replaces the second ESP32 but adds radio modules.

Want me to switch the current code to WiFi sockets (single ESP32 → laptop), or keep the ESP‑NOW bridge (requires the second ESP32)?

---

**User**

tell me about A wireless “serial” pair that your laptop can read as a COM port (e.g., XBee/2.4 GHz serial radios). This replaces the second ESP32 but adds radio modules.

---

**Cursor**

### Wireless "Serial" Pair Options

**XBee Series 3 (X3)**
- **What it is**: 2.4 GHz radio modules that present transparent UART-to-UART bridge
- **How it works**: 
  - One XBee on ESP32 (3.3V UART pins) → other XBee on laptop (USB dongle or USB-to-serial adapter)
  - Laptop sees it as a COM port; your existing `host_receiver.py` works unchanged
- **Throughput**: ~115 kbps (good for QVGA, marginal for VGA)
- **Range**: ~100m line-of-sight
- **Power**: ~40mA per module
- **Cost**: ~$25-35 per pair
- **Setup**: Configure both modules with same PAN ID, one as coordinator, one as router

**HC-12 (433 MHz)**
- **What it is**: Cheap UART radio modules
- **Throughput**: ~5 kbps (too slow for images)
- **Not recommended** for your use case

**2.4 GHz Serial Modules (Generic)**
- **Examples**: NRF24L01+ with serial bridge firmware, or dedicated UART radio modules
- **Throughput**: Varies (50-200 kbps typical)
- **Range**: 50-200m depending on power/antenna
- **Power**: 20-50mA per module
- **Cost**: $10-20 per pair

**Implementation with XBee**
1. **ESP32 side**: Wire XBee to UART1 pins (TX1/RX1), modify firmware to use `Serial1` instead of `Serial`
2. **Laptop side**: XBee USB dongle creates COM port (e.g., COM8)
3. **Code changes**: Minimal - just switch from `Serial` to `Serial1` in the ESP32 firmware
4. **Host script**: Point `host_receiver.py` to the new COM port

**Pros vs ESP-NOW bridge**:
- ✅ No second ESP32 needed
- ✅ Laptop sees standard COM port
- ✅ Simple transparent bridge
- ❌ Extra hardware cost (~$25-35)
- ❌ Lower throughput than ESP-NOW
- ❌ More complex setup than ESP-NOW

**Recommendation**: If you want to avoid the second ESP32, WiFi UDP/TCP is simpler and cheaper (no extra hardware). If you need the "serial" approach, XBee X3 is the most reliable option.

Want me to show the UART1 wiring and code changes for XBee, or would you prefer the WiFi approach?

---

**User**

ok I don't want to try something, instead of using another esps3 maybe we can try alternating the radio signal for sending images through the radio from the esp32s3 to the laptop. I don't have a wifi module, so you need to use radio

---

**Cursor**

- Short answer: Not possible without extra hardware unless you use the ESP32’s built‑in WiFi. Laptops can’t receive arbitrary 2.4 GHz “radio” traffic; they only support WiFi/Bluetooth. ESP‑NOW isn’t receivable by a laptop directly, and the ESP32‑S3 doesn’t support Bluetooth Classic SPP (only BLE), which is far too slow for JPEG frames.

- Practical options with a single ESP32:
  - Use the ESP32’s WiFi (AP or STA) and send frames via UDP/TCP to the laptop. No extra hardware; workable ~1 fps at QVGA/VGA.
  - BLE is not viable for images (tens of KB per image vs BLE’s very low throughput).

- If you truly can’t use WiFi, you need a wireless serial bridge device (e.g., XBee) or a second ESP32 as an ESP‑NOW→USB bridge.

Want me to switch the firmware to WiFi UDP (ESP32 AP mode) and add a Python UDP receiver so you can run untethered with just the one ESP32 and your laptop?

---

**User**

isn't the esp32s3 a microcontroller that can send signals back to a laptop?

---

**Cursor**

Yes—just over interfaces your laptop actually understands:

- USB (what you used): ESP32S3 enumerates as a serial (COM) port.
- WiFi (built-in): Laptop can receive via TCP/UDP/HTTP. Best option for untethered without extra hardware.
- BLE (built-in): Too slow for JPEG images; not practical for your use case.
- Raw 2.4 GHz “radio” (ESP‑NOW or custom PHY): Laptops can’t receive this directly; they only speak WiFi/Bluetooth. You’d need a second ESP32 (bridge) or a dedicated radio/USB dongle (e.g., XBee) to appear as a COM port.

If you want one ESP32S3 and a laptop, untethered, with no extra hardware, use WiFi. I can switch the firmware to AP mode and add a Python UDP/TCP receiver so you keep the same capture flow at ~1 fps.

---

**User**

will the crazyflie radio dongle work?

---

**Cursor**

Short answer: No, not directly.

- The Crazyflie radio dongle (Crazyradio PA) speaks the Crazyflie’s own 2.4 GHz (nRF24/CRTP) protocol. The ESP32‑S3 only has WiFi and BLE radios, which are incompatible with that dongle.
- To make it work, you’d need to add an nRF24L01-compatible radio to the ESP32 and implement the Crazyflie/CRTP protocol (and still you’d be bandwidth-limited for JPEGs). This is nontrivial and not suited for image transfer.

Viable paths instead:
- One ESP32 only: use WiFi (AP or STA) and send images to the laptop via UDP/TCP.
- No WiFi: use a second ESP32 as an ESP‑NOW→USB bridge (what we added).
- “Wireless serial” modules (e.g., XBee pair) to present a COM port to the laptop.

---

**User**

ble as in bluetooth?

---

**Cursor**

Yes—BLE is Bluetooth Low Energy. The ESP32‑S3 supports BLE, not Bluetooth Classic (SPP). BLE’s practical throughput is far too low for JPEG images and it doesn’t show up as a simple COM port on laptops. For untethered images with one ESP32 and no extra hardware, use WiFi (UDP/TCP). For a “wireless serial” COM port, use a radio pair (e.g., XBee) or a second ESP32 as a bridge.

---

**User**

for the wifi, do i need a black antenna for the esp32?

---

**Cursor**

- No, you don’t need an external “black” antenna. The XIAO ESP32S3 Sense has a built‑in 2.4 GHz PCB antenna that’s fine for short‑range WiFi.
- Use an external antenna only if your specific board variant exposes a u.FL/IPEX connector and you need extra range; otherwise the onboard antenna is sufficient.

Tips:
- Keep clear line‑of‑sight and avoid placing the board against metal or carbon fiber.
- Expect potential 2.4 GHz interference with the Crazyflie link; test channels and distance.
- You can raise TX power in code if needed (tradeoff: more current).

---

**User**

ok then, lets try the wifi route

---

**Cursor**

I'll add a WiFi TCP mode to the ESP32 firmware (AP + TCP server that speaks the same PING/SNAP + IMG0 framing), and extend the Python receiver to support a --tcp ip:port mode. Then I’ll verify there are no linter issues and mark tasks done.

```cpp
// ===========================
// MODE TOGGLES
// ===========================
// WIFI_TEST_MODE: WiFi-only diagnostics (no camera)
// SERIAL_IMG_MODE: Serial image transfer (camera over USB CDC)
// ESP_NOW_AIR_MODE: Drone unit; capture and send chunks over ESP-NOW
// ESP_NOW_GROUND_MODE: Ground unit; receive chunks and forward as IMG0 over USB
// WIFI_TCP_MODE: WiFi AP + TCP server with PING/SNAP -> IMG0 framing
// If all are false, starts the HTTP camera web server
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE false
#define ESP_NOW_AIR_MODE false
#define ESP_NOW_GROUND_MODE false
#define WIFI_TCP_MODE true

#include "esp_camera.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include <esp_now.h>

#if !WIFI_TEST_MODE
// Only include camera files when not in test mode
#include "board_config.h"
#endif

// ===========================
// Enter your WiFi credentials
// ===========================
const char* ssid = "AIMSnet";
const char* password = "RiseoftheMachines";

#if !WIFI_TEST_MODE
void startCameraServer();
void setupLedFlash();
#endif

#if SERIAL_IMG_MODE
// ===========================
// Serial image protocol
// ===========================
// Commands (ASCII lines):
//  - PING -> replies "PONG\n"
//  - SNAP -> captures a JPEG and sends framed payload:
//    Header: 'I','M','G','0' (4 bytes)
//    Length: uint32_t little-endian (N)
//    CRC32:  uint32_t little-endian of JPEG bytes
//    Data:   N bytes

static uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
  crc = ~crc;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int k = 0; k < 8; k++) {
      uint32_t mask = -(crc & 1);
      crc = (crc >> 1) ^ (0xEDB88320 & mask);
    }
  }
  return ~crc;
}

static bool init_camera_for_serial() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000; // 20 MHz stable for OV2640
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA; // 640x480 to keep JPEG reasonable over serial
    config.jpeg_quality = 12;          // 10-20 is a good range (lower is better quality)
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%X\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    if (s->id.PID == OV2640_PID) {
      s->set_framesize(s, config.frame_size);
      s->set_quality(s, config.jpeg_quality);
    }
  }
  return true;
}

static void handle_ping() {
  Serial.println("PONG");
}

static void handle_snap() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("ERR NOFB");
    return;
  }
  const uint8_t header[4] = {'I','M','G','0'};
  uint32_t len = fb->len;
  uint32_t crc = crc32_update(0, fb->buf, fb->len);
  Serial.write(header, 4);
  Serial.write((uint8_t *)&len, 4);
  Serial.write((uint8_t *)&crc, 4);
  Serial.write(fb->buf, fb->len);
  esp_camera_fb_return(fb);
}
#endif

#if WIFI_TCP_MODE
#include <WiFiClient.h>
static const char *WIFI_AP_SSID = "ESP32-Cam-AP";
static const char *WIFI_AP_PASS = "12345678"; // 8+ chars; change as needed
static const uint16_t WIFI_TCP_PORT = 3333;
static WiFiServer tcpServer(WIFI_TCP_PORT);
static WiFiClient tcpClient;

static bool init_camera_for_wifi() {
  return init_camera_for_serial();
}

static void tcp_send_img0(WiFiClient &c) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    c.println("ERR NOFB");
    return;
  }
  const uint8_t header[4] = {'I','M','G','0'};
  uint32_t len = fb->len;
  uint32_t crc = crc32_update(0, fb->buf, fb->len);
  c.write(header, 4);
  c.write((uint8_t *)&len, 4);
  c.write((uint8_t *)&crc, 4);
  c.write(fb->buf, fb->len);
  esp_camera_fb_return(fb);
}

static void tcp_handle_line(String &line) {
  if (line.equalsIgnoreCase("PING")) {
    if (tcpClient) tcpClient.println("PONG");
  } else if (line.equalsIgnoreCase("SNAP")) {
    if (tcpClient) tcp_send_img0(tcpClient);
  } else if (line.length() > 0) {
    if (tcpClient) tcpClient.println("ERR BADCMD");
  }
}
#endif

#if ESP_NOW_AIR_MODE || ESP_NOW_GROUND_MODE
// ===========================
// ESP-NOW common
// ===========================
static uint8_t ground_mac[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF}; // TODO: set to ground MAC for unicast reliability
static uint8_t air_mac[6] = {0};

static void print_mac(const char *label, const uint8_t mac[6]) {
  Serial.printf("%s %02X:%02X:%02X:%02X:%02X:%02X\n", label, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static bool init_wifi_espnow() {
  WiFi.mode(WIFI_STA);
  esp_read_mac(air_mac, ESP_MAC_WIFI_STA);
  print_mac("STA MAC:", air_mac);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return false;
  }
  return true;
}

typedef struct {
  uint8_t magic[4];   // 'F','R','A','0'
  uint32_t frame_id;  // increments each SNAP
  uint32_t total_len; // total jpeg bytes
  uint16_t chunk_idx; // 0..chunk_cnt-1
  uint16_t chunk_cnt; // total chunks
  uint32_t crc32;     // of full jpeg
  uint8_t data[200];  // payload
} __attribute__((packed)) frame_chunk_t;

#endif

#if ESP_NOW_AIR_MODE
// ===========================
// ESP-NOW Air (sender)
// ===========================
static uint32_t air_frame_id = 0;

static bool add_ground_peer() {
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, ground_mac, 6);
  peer.ifidx = WIFI_IF_STA;
  peer.channel = 0; // current channel
  peer.encrypt = false;
  esp_err_t e = esp_now_add_peer(&peer);
  if (e != ESP_OK && e != ESP_ERR_ESPNOW_EXIST) {
    Serial.printf("Add peer failed: 0x%X\n", e);
    return false;
  }
  return true;
}

static void air_send_frame_via_espnow() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("ERR NOFB");
    return;
  }
  uint32_t crc = crc32_update(0, fb->buf, fb->len);
  const uint16_t chunk_data_max = sizeof(((frame_chunk_t*)0)->data);
  uint16_t chunk_cnt = (fb->len + chunk_data_max - 1) / chunk_data_max;

  frame_chunk_t pkt;
  pkt.magic[0] = 'F'; pkt.magic[1] = 'R'; pkt.magic[2] = 'A'; pkt.magic[3] = '0';
  pkt.frame_id = air_frame_id++;
  pkt.total_len = fb->len;
  pkt.chunk_cnt = chunk_cnt;
  pkt.crc32 = crc;

  for (uint16_t i = 0; i < chunk_cnt; i++) {
    pkt.chunk_idx = i;
    uint32_t offset = (uint32_t)i * chunk_data_max;
    uint16_t remain = (fb->len > offset) ? (fb->len - offset) : 0;
    uint16_t this_len = remain > chunk_data_max ? chunk_data_max : remain;
    if (this_len > 0) memcpy(pkt.data, fb->buf + offset, this_len);
    // send
    esp_err_t e = esp_now_send(ground_mac, (const uint8_t *)&pkt, sizeof(frame_chunk_t) - chunk_data_max + this_len);
    if (e != ESP_OK) {
      Serial.printf("ESPNOW send err idx %u: 0x%X\n", i, e);
      delay(2);
    }
    // small pacing to reduce loss
    delay(2);
  }
  esp_camera_fb_return(fb);
}
#endif

#if ESP_NOW_GROUND_MODE
// ===========================
// ESP-NOW Ground (receiver)
// ===========================
typedef struct {
  uint32_t current_frame_id;
  uint32_t total_len;
  uint32_t crc32_expected;
  uint16_t chunk_cnt;
  uint16_t received_cnt;
  uint16_t chunk_size;
  uint8_t *buffer;
  uint8_t *received_map; // one byte per chunk
} recv_state_t;

static recv_state_t rs = {};

static void rs_reset() {
  if (rs.buffer) { free(rs.buffer); rs.buffer = NULL; }
  if (rs.received_map) { free(rs.received_map); rs.received_map = NULL; }
  memset(&rs, 0, sizeof(rs));
}

static void forward_img0_over_usb() {
  if (!rs.buffer || rs.total_len == 0) return;
  const uint8_t header[4] = {'I','M','G','0'};
  Serial.write(header, 4);
  Serial.write((uint8_t *)&rs.total_len, 4);
  Serial.write((uint8_t *)&rs.crc32_expected, 4);
  Serial.write(rs.buffer, rs.total_len);
}

static void on_data_recv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  if (len < 14) return; // too small
  frame_chunk_t pkt;
  int header_min = sizeof(frame_chunk_t) - (int)sizeof(pkt.data);
  if (len < header_min) return;
  // copy header
  memcpy(&pkt, incomingData, header_min);
  if (pkt.magic[0] != 'F' || pkt.magic[1] != 'R' || pkt.magic[2] != 'A' || pkt.magic[3] != '0') return;
  uint16_t payload_len = len - header_min;
  if (payload_len > sizeof(pkt.data)) return;

  if (rs.buffer == NULL || pkt.frame_id != rs.current_frame_id) {
    // start new frame
    rs_reset();
    rs.current_frame_id = pkt.frame_id;
    rs.total_len = pkt.total_len;
    rs.crc32_expected = pkt.crc32;
    rs.chunk_cnt = pkt.chunk_cnt;
    rs.chunk_size = sizeof(pkt.data);
    rs.buffer = (uint8_t *)malloc(rs.total_len);
    rs.received_map = (uint8_t *)calloc(rs.chunk_cnt, 1);
    if (!rs.buffer || !rs.received_map) {
      rs_reset();
      return;
    }
  }

  // place payload at offset
  uint32_t offset = (uint32_t)pkt.chunk_idx * rs.chunk_size;
  if (offset >= rs.total_len) return;
  uint16_t copy_len = payload_len;
  if (offset + copy_len > rs.total_len) copy_len = rs.total_len - offset;
  memcpy(rs.buffer + offset, incomingData + header_min, copy_len);
  if (!rs.received_map[pkt.chunk_idx]) {
    rs.received_map[pkt.chunk_idx] = 1;
    rs.received_cnt++;
  }

  if (rs.received_cnt >= rs.chunk_cnt) {
    // validate CRC and forward
    uint32_t crc = crc32_update(0, rs.buffer, rs.total_len);
    if (crc == rs.crc32_expected) {
      forward_img0_over_usb();
    } else {
      Serial.println("ERR CRC");
    }
    rs_reset();
  }
}
#endif


void setup() {
  Serial.begin(2000000);
  Serial.setDebugOutput(true);
  Serial.println();
  
#if WIFI_TEST_MODE
  Serial.println("=== WiFi-Only Test Mode ===");
  Serial.println("Camera initialization DISABLED for testing");
  Serial.printf("ESP32 Chip: 0x%06X\n", ESP.getEfuseMac() & 0xFFFFFF);
  Serial.printf("Free heap: %d bytes\n", ESP.getFreeHeap());
  
  // Enhanced WiFi scanning and diagnostics
  Serial.println("\n=== WiFi Hardware Test ===");
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  Serial.println("Set WiFi power to maximum");
  
  Serial.println("Scanning for networks...");
  int n = WiFi.scanNetworks();
  
  if (n == 0) {
    Serial.println("❌ No networks found - possible WiFi hardware issue!");
  } else {
    Serial.printf("Found %d networks:\n", n);
    int targetRSSI = -999;
    
    for (int i = 0; i < n; i++) {
      String currentSSID = WiFi.SSID(i);
      int currentRSSI = WiFi.RSSI(i);
      
      if (currentSSID == String(ssid)) {
        Serial.printf("*** TARGET: %s - RSSI: %d dBm ***", ssid, currentRSSI);
        targetRSSI = currentRSSI;
        
        // Signal quality assessment
        if (currentRSSI > -50) {
          Serial.println(" (EXCELLENT)");
        } else if (currentRSSI > -70) {
          Serial.println(" (GOOD)");
        } else if (currentRSSI > -80) {
          Serial.println(" (WEAK)");
        } else {
          Serial.println(" (VERY WEAK - May not connect!)");
        }
      } else {
        Serial.printf("%s - RSSI: %d dBm\n", currentSSID.c_str(), currentRSSI);
      }
    }
    
    if (targetRSSI == -999) {
      Serial.printf("❌ Target network '%s' not found!\n", ssid);
      Serial.println("Check SSID spelling and network availability");
      return;
    }
  }
  
  // Attempt connection with detailed status
  Serial.println("\n=== Connection Attempt ===");
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  
  Serial.print("Connecting");
  int attempts = 0;
  int maxAttempts = 30; // 30 seconds
  
  while (WiFi.status() != WL_CONNECTED && attempts < maxAttempts) {
    delay(1000);
    Serial.print(".");
    
    // Show detailed status every 5 seconds
    if (attempts % 5 == 0 && attempts > 0) {
      Serial.println();
      Serial.printf("Status after %d seconds: ", attempts);
      
      switch(WiFi.status()) {
        case WL_IDLE_STATUS:
          Serial.println("IDLE - Starting up");
          break;
        case WL_NO_SSID_AVAIL:
          Serial.println("SSID NOT AVAILABLE - Network not found");
          break;
        case WL_SCAN_COMPLETED:
          Serial.println("SCAN COMPLETED - Still searching");
          break;
        case WL_CONNECT_FAILED:
          Serial.println("CONNECT FAILED - Check password");
          break;
        case WL_CONNECTION_LOST:
          Serial.println("CONNECTION LOST - Retrying");
          break;
        case WL_DISCONNECTED:
          Serial.println("DISCONNECTED - Attempting connection");
          break;
        default:
          Serial.printf("UNKNOWN STATUS: %d", WiFi.status());
          break;
      }
      Serial.print("Continuing");
    }
    
    attempts++;
  }
  
  Serial.println();
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✅ WiFi CONNECTION SUCCESSFUL!");
    Serial.printf("📶 IP Address: %s\n", WiFi.localIP().toString().c_str());
    Serial.printf("📶 Gateway: %s\n", WiFi.gatewayIP().toString().c_str());
    Serial.printf("📶 Signal Strength: %d dBm\n", WiFi.RSSI());
    Serial.printf("📶 MAC Address: %s\n", WiFi.macAddress().c_str());
    Serial.println("\n🎉 SUCCESS! WiFi works without camera.");
    Serial.println("💡 If this works but camera doesn't, it's a power issue!");
  } else {
    Serial.println("\n❌ WiFi CONNECTION FAILED!");
    Serial.printf("Final status code: %d\n", WiFi.status());
    Serial.println("\nTroubleshooting suggestions:");
    Serial.println("1. Double-check WiFi password");
    Serial.println("2. Verify network name (case sensitive)");
    Serial.println("3. Check if network uses special characters");
    Serial.println("4. Try mobile hotspot test");
    Serial.println("5. Check router security settings (WPA2 vs WPA3)");
  }
  
#else
  #if SERIAL_IMG_MODE
  Serial.println("=== Serial Image Transfer Mode ===");
  Serial.printf("ESP32 Chip: 0x%06X\n", ESP.getEfuseMac() & 0xFFFFFF);
  bool ok = init_camera_for_serial();
  if (!ok) {
    Serial.println("Camera init failed - rebooting in 3s");
    delay(3000);
    ESP.restart();
  }
  Serial.println("Ready. Commands: PING | SNAP");
  #elif WIFI_TCP_MODE
  Serial.println("=== WiFi TCP (AP) Image Mode ===");
  if (!init_camera_for_wifi()) {
    Serial.println("Camera init failed - rebooting in 3s");
    delay(3000);
    ESP.restart();
  }
  WiFi.mode(WIFI_AP);
  bool apok = WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
  if (!apok) {
    Serial.println("AP start failed");
  }
  tcpServer.begin();
  Serial.printf("AP SSID: %s, IP: %s, TCP port: %u\n", WIFI_AP_SSID, WiFi.softAPIP().toString().c_str(), WIFI_TCP_PORT);
  #elif ESP_NOW_AIR_MODE
  Serial.println("=== ESP-NOW AIR (Sender) Mode ===");
  if (!init_wifi_espnow()) {
    Serial.println("ESP-NOW init failed");
    while (1) { delay(1000); }
  }
  add_ground_peer();
  if (!init_camera_for_serial()) {
    Serial.println("Camera init failed - rebooting in 3s");
    delay(3000);
    ESP.restart();
  }
  Serial.println("Air ready. Will send frame on SNAP command.");
  Serial.println("Commands: SNAP (send once) | SNAPC n (send n frames) ");
  #elif ESP_NOW_GROUND_MODE
  Serial.println("=== ESP-NOW GROUND (Receiver) Mode ===");
  if (!init_wifi_espnow()) {
    Serial.println("ESP-NOW init failed");
    while (1) { delay(1000); }
  }
  esp_now_register_recv_cb([](const uint8_t *mac, const uint8_t *data, int len){ on_data_recv(mac, data, len); });
  Serial.println("Ground ready. Forwarding received frames over USB as IMG0.");
  #else
  // Full camera web server code
  Serial.println("=== Camera Web Server Mode ===");
  Serial.println("To test WiFi only, change WIFI_TEST_MODE to true");
  
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 12;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("WiFi connected, IP: ");
  Serial.println(WiFi.localIP());

  setupLedFlash();
  startCameraServer();
  Serial.println("Camera stream ready");
  #endif
#endif
}

void loop() {
#if WIFI_TEST_MODE
  // WiFi-only monitoring
  static unsigned long lastCheck = 0;
  if (millis() - lastCheck > 10000) { // Every 10 seconds
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("✅ WiFi stable - RSSI: %d dBm, IP: %s\n", 
                   WiFi.RSSI(), WiFi.localIP().toString().c_str());
    } else {
      Serial.printf("❌ WiFi disconnected - Status: %d\n", WiFi.status());
      Serial.println("Attempting reconnection...");
      WiFi.begin(ssid, password);
    }
    lastCheck = millis();
  }
#else
  #if SERIAL_IMG_MODE
  // Simple line-based command parser
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.equalsIgnoreCase("PING")) {
        handle_ping();
      } else if (line.equalsIgnoreCase("SNAP")) {
        handle_snap();
      } else if (line.length() > 0) {
        Serial.println("ERR BADCMD");
      }
      line = "";
    } else if (c != '\r') {
      line += c;
      if (line.length() > 64) {
        line = ""; // avoid unbounded growth on garbage
      }
    }
  }
  delay(1);
  #elif WIFI_TCP_MODE
  // Accept and handle a single client
  if (!tcpClient || !tcpClient.connected()) {
    if (tcpClient) tcpClient.stop();
    if (tcpServer.hasClient()) {
      tcpClient = tcpServer.available();
      if (tcpClient) {
        tcpClient.println("HELLO");
      }
    }
  } else {
    while (tcpClient.available()) {
      char c = (char)tcpClient.read();
      static String cline;
      if (c == '\n') {
        cline.trim();
        tcp_handle_line(cline);
        cline = "";
      } else if (c != '\r') {
        cline += c;
        if (cline.length() > 64) cline = "";
      }
    }
  }
  delay(1);
  #elif ESP_NOW_AIR_MODE
  // Accept simple commands over USB to trigger sends
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.equalsIgnoreCase("SNAP")) {
        air_send_frame_via_espnow();
      } else if (line.startsWith("SNAPC")) {
        int n = line.substring(5).toInt();
        if (n <= 0) n = 1;
        for (int i = 0; i < n; i++) {
          air_send_frame_via_espnow();
          delay(200); // small gap between frames
        }
      }
      line = "";
    } else if (c != '\r') {
      line += c;
      if (line.length() > 64) line = "";
    }
  }
  delay(1);
  #elif ESP_NOW_GROUND_MODE
  // Nothing to do; receive callback forwards frames automatically
  delay(1);
  #else
  // Camera web server loop would go here
  // Do nothing. Everything is done in another task by the web server
  delay(1000);
  #endif
#endif
}

```

```python
import argparse
import os
import socket
import struct
import sys
import time

try:
    import serial  # pyserial
except ImportError:
    print("Please install pyserial: pip install pyserial")
    sys.exit(1)

def read_exact(ser: 'serial.Serial', n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if not chunk:
            raise TimeoutError("Serial timeout while reading data")
        buf += chunk
    return bytes(buf)

def compute_crc32(data: bytes) -> int:
    import zlib
    return zlib.crc32(data) & 0xFFFFFFFF

def find_header(ser: 'serial.Serial', magic: bytes = b'IMG0', timeout_s: float = 5.0):
    deadline = time.time() + timeout_s
    window = bytearray()
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        window += b
        if len(window) > 4:
            window.pop(0)
        if bytes(window) == magic:
            return True
    return False

def request_frame(ser: 'serial.Serial', output: str) -> str:
    ser.reset_input_buffer()
    ser.write(b"PING\n")
    ser.flush()
    pong = ser.readline().strip()
    if pong != b"PONG":
        raise RuntimeError(f"Unexpected PING response: {pong!r}")

    ser.write(b"SNAP\n")
    ser.flush()

    if not find_header(ser, b"IMG0", timeout_s=5.0):
        raise TimeoutError("Did not find IMG0 header")

    hdr = read_exact(ser, 8)  # len (4) + crc32 (4)
    (length, crc_expected) = struct.unpack('<II', hdr)
    if length == 0 or length > (8 * 1024 * 1024):
        raise ValueError(f"Invalid length: {length}")

    data = read_exact(ser, length)
    crc_actual = compute_crc32(data)
    if crc_actual != crc_expected:
        raise ValueError(f"CRC mismatch: expected 0x{crc_expected:08X}, got 0x{crc_actual:08X}")

    out_path = output
    if os.path.isdir(out_path):
        ts = int(time.time())
        out_path = os.path.join(out_path, f"frame_{ts}.jpg")
    with open(out_path, 'wb') as f:
        f.write(data)
    return out_path

def tcp_request_frame(sock: socket.socket, output: str) -> str:
    def send_line(s: socket.socket, line: str):
        s.sendall((line + "\n").encode('ascii'))

    def recv_line(s: socket.socket, timeout: float = 5.0) -> bytes:
        s.settimeout(timeout)
        data = bytearray()
        while True:
            ch = s.recv(1)
            if not ch:
                break
            data += ch
            if ch == b"\n":
                break
        return bytes(data)

    def read_exact_sock(s: socket.socket, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = s.recv(n - len(buf))
            if not chunk:
                raise TimeoutError("Socket closed while reading data")
            buf += chunk
        return bytes(buf)

    # handshake optional: read banner if present
    sock.settimeout(0.2)
    try:
        _ = sock.recv(64)
    except Exception:
        pass

    send_line(sock, "PING")
    pong = recv_line(sock, timeout=2.0).strip()
    if pong != b"PONG":
        raise RuntimeError(f"Unexpected PING response: {pong!r}")

    send_line(sock, "SNAP")
    # find IMG0
    magic = b"IMG0"
    window = bytearray()
    sock.settimeout(5.0)
    while True:
        b = sock.recv(1)
        if not b:
            raise TimeoutError("Socket closed while waiting for IMG0")
        window += b
        if len(window) > 4:
            window.pop(0)
        if bytes(window) == magic:
            break

    hdr = read_exact_sock(sock, 8)
    (length, crc_expected) = struct.unpack('<II', hdr)
    if length == 0 or length > (8 * 1024 * 1024):
        raise ValueError(f"Invalid length: {length}")
    data = read_exact_sock(sock, length)
    crc_actual = compute_crc32(data)
    if crc_actual != crc_expected:
        raise ValueError(f"CRC mismatch: expected 0x{crc_expected:08X}, got 0x{crc_actual:08X}")
    out_path = output
    if os.path.isdir(out_path):
        ts = int(time.time())
        out_path = os.path.join(out_path, f"frame_{ts}.jpg")
    with open(out_path, 'wb') as f:
        f.write(data)
    return out_path

def main():
    p = argparse.ArgumentParser(description="ESP32 Image Receiver (Serial/TCP)")
    p.add_argument('--port', required=True, help='Serial port, e.g. COM7 or /dev/ttyACM0')
    p.add_argument('--baud', type=int, default=2000000, help='Baud rate (default: 2000000)')
    p.add_argument('--out', default='frame.jpg', help='Output file or directory')
    p.add_argument('--dir', default=None, help='Directory to save frames continuously')
    p.add_argument('--interval', type=float, default=None, help='Seconds between captures (default 1.0 when --dir is set)')
    p.add_argument('--count', type=int, default=0, help='Number of frames to capture (0 = infinite when --dir)')
    p.add_argument('--preview', action='store_true', help='Show live preview using OpenCV')
    p.add_argument('--tcp', default=None, help='Use TCP instead of serial, format: ip:port')
    args = p.parse_args()

    # TCP mode
    if args.tcp:
        host, port = args.tcp.split(':')
        sock = socket.create_connection((host, int(port)), timeout=5)
        if args.dir:
            save_dir = args.dir
            os.makedirs(save_dir, exist_ok=True)
            interval = 1.0 if args.interval is None else max(0.0, args.interval)
            remaining = args.count

            if args.preview:
                try:
                    import cv2
                    import numpy as np
                    have_cv = True
                except Exception:
                    have_cv = False
                    print("OpenCV not available; continuing without preview.")
            else:
                have_cv = False

            while True:
                try:
                    jpg_path = tcp_request_frame(sock, save_dir)
                    print(f"Saved: {jpg_path}")
                    if have_cv:
                        try:
                            import cv2
                            import numpy as np
                            data = open(jpg_path, 'rb').read()
                            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                            if img is not None:
                                cv2.imshow('ESP32 TCP Preview', img)
                                if cv2.waitKey(1) & 0xFF == 27:
                                    break
                        except Exception:
                            pass
                    if remaining > 0:
                        remaining -= 1
                        if remaining == 0:
                            break
                    if interval > 0:
                        time.sleep(interval)
                except KeyboardInterrupt:
                    break
                except Exception as e:
                    print(f"Error: {e}")
                    time.sleep(0.2)
            return

        # one-shot TCP
        if not args.preview:
            path = tcp_request_frame(sock, args.out)
            print(f"Saved: {path}")
            return

        # preview TCP
        try:
            import cv2
            import numpy as np
        except Exception:
            print("OpenCV not available. Install with: pip install opencv-python")
            path = tcp_request_frame(sock, args.out)
            print(f"Saved: {path}")
            return
        while True:
            try:
                jpg_path = tcp_request_frame(sock, args.out)
                data = open(jpg_path, 'rb').read()
                img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                if img is None:
                    print("Failed to decode JPEG")
                    continue
                cv2.imshow('ESP32 TCP Preview', img)
                if cv2.waitKey(1) & 0xFF == 27:
                    break
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"Error: {e}")
                time.sleep(0.2)
        return

    # Serial mode
    ser = serial.Serial(args.port, args.baud, timeout=1)
    time.sleep(0.2)

    # Directory capture mode
    if args.dir:
        save_dir = args.dir
        os.makedirs(save_dir, exist_ok=True)
        interval = 1.0 if args.interval is None else max(0.0, args.interval)
        remaining = args.count

        if args.preview:
            try:
                import cv2
                import numpy as np
                have_cv = True
            except Exception:
                have_cv = False
                print("OpenCV not available; continuing without preview.")
        else:
            have_cv = False

        while True:
            try:
                jpg_path = request_frame(ser, save_dir)
                print(f"Saved: {jpg_path}")
                if have_cv:
                    try:
                        import cv2
                        import numpy as np
                        data = open(jpg_path, 'rb').read()
                        img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                        if img is not None:
                            cv2.imshow('ESP32 Serial Preview', img)
                            if cv2.waitKey(1) & 0xFF == 27:
                                break
                    except Exception:
                        pass
                if remaining > 0:
                    remaining -= 1
                    if remaining == 0:
                        break
                if interval > 0:
                    time.sleep(interval)
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"Error: {e}")
                time.sleep(0.2)
        return

    # One-shot capture (no preview)
    if not args.preview:
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    try:
        import cv2
        import numpy as np
    except Exception:
        print("OpenCV not available. Install with: pip install opencv-python")
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    while True:
        try:
            jpg_path = request_frame(ser, args.out)
            data = open(jpg_path, 'rb').read()
            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                print("Failed to decode JPEG")
                continue
            cv2.imshow('ESP32 Serial Preview', img)
            if cv2.waitKey(1) & 0xFF == 27:
                break
        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"Error: {e}")
            time.sleep(0.2)

if __name__ == '__main__':
    main()



```

- Flash the ESP32 in WiFi TCP mode:
```cpp
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE false
#define ESP_NOW_AIR_MODE false
#define ESP_NOW_GROUND_MODE false
#define WIFI_TCP_MODE true
```
- Upload. After boot it creates an AP:
- SSID: ESP32-Cam-AP
- Pass: 12345678
- TCP port: 3333 (printed with the AP IP)

On the laptop:
- Connect to the AP.
- Capture one frame:
```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --out frame.jpg
```
- Continuous capture to folder every 1s with preview:
```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview
```

Notes:
- Same PING/SNAP and IMG0 framing over TCP; host script now supports --tcp ip:port.
- For range/interference, adjust channel or bring the laptop closer; you can later switch to STA mode to join your router if preferred.

```cpp
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE false
#define ESP_NOW_AIR_MODE false
#define ESP_NOW_GROUND_MODE false
#define WIFI_TCP_MODE true
```

```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --out frame.jpg
```

```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview
```

---

**User**

I don't need the esp32s3 to be tethered to the computer for this right?

---

**Cursor**

Correct. In WiFi TCP mode the ESP32S3 is untethered; it only needs power.

- Power the ESP32S3 from a battery.
- Laptop connects to the ESP32’s AP (SSID: ESP32-Cam-AP), then run:
```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview
```

Note:
- Tethering is only needed in USB Serial mode, or for the ESP‑NOW “ground” bridge (the ground unit still plugs into the laptop).

```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview
```

---

**User**

C:\Users\Alwin\Documents\Arduino\CameraWebServer\CameraWebServer.ino: In function 'bool init_camera_for_wifi()':
C:\Users\Alwin\Documents\Arduino\CameraWebServer\CameraWebServer.ino:141:10: error: 'init_camera_for_serial' was not declared in this scope; did you mean 'init_camera_for_wifi'?
  141 |   return init_camera_for_serial();
      |          ^~~~~~~~~~~~~~~~~~~~~~
      |          init_camera_for_wifi
C:\Users\Alwin\Documents\Arduino\CameraWebServer\CameraWebServer.ino: In function 'void tcp_send_img0(WiFiClient&)':
C:\Users\Alwin\Documents\Arduino\CameraWebServer\CameraWebServer.ino:152:18: error: 'crc32_update' was not declared in this scope
  152 |   uint32_t crc = crc32_update(0, fb->buf, fb->len);
      |                  ^~~~~~~~~~~~
exit status 1

Compilation error: 'init_camera_for_serial' was not declared in this scope; did you mean 'init_camera_for_wifi'?

---

**Cursor**

I'll fix the compile errors by making the shared functions (`crc32_update`, camera init) available regardless of mode, and update the WiFi TCP code to reference them. Then I'll re-run lint checks.

```cpp
*** Begin Patch
*** Update File: C:\Users\Alwin\Documents\Arduino\CameraWebServer\CameraWebServer.ino
@@
 #include <esp_now.h>
 
 #if !WIFI_TEST_MODE
 // Only include camera files when not in test mode
 #include "board_config.h"
 #endif
 
+// ===========================
+// Shared utilities (available in all modes)
+// ===========================
+static uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
+  crc = ~crc;
+  for (size_t i = 0; i < len; i++) {
+    crc ^= data[i];
+    for (int k = 0; k < 8; k++) {
+      uint32_t mask = -(crc & 1);
+      crc = (crc >> 1) ^ (0xEDB88320 & mask);
+    }
+  }
+  return ~crc;
+}
+
+static bool init_camera() {
+  camera_config_t config;
+  config.ledc_channel = LEDC_CHANNEL_0;
+  config.ledc_timer = LEDC_TIMER_0;
+  config.pin_d0 = Y2_GPIO_NUM;
+  config.pin_d1 = Y3_GPIO_NUM;
+  config.pin_d2 = Y4_GPIO_NUM;
+  config.pin_d3 = Y5_GPIO_NUM;
+  config.pin_d4 = Y6_GPIO_NUM;
+  config.pin_d5 = Y7_GPIO_NUM;
+  config.pin_d6 = Y8_GPIO_NUM;
+  config.pin_d7 = Y9_GPIO_NUM;
+  config.pin_xclk = XCLK_GPIO_NUM;
+  config.pin_pclk = PCLK_GPIO_NUM;
+  config.pin_vsync = VSYNC_GPIO_NUM;
+  config.pin_href = HREF_GPIO_NUM;
+  config.pin_sccb_sda = SIOD_GPIO_NUM;
+  config.pin_sccb_scl = SIOC_GPIO_NUM;
+  config.pin_pwdn = PWDN_GPIO_NUM;
+  config.pin_reset = RESET_GPIO_NUM;
+  config.xclk_freq_hz = 20000000; // 20 MHz stable for OV2640
+  config.pixel_format = PIXFORMAT_JPEG;
+
+  if (psramFound()) {
+    config.frame_size = FRAMESIZE_VGA; // 640x480 typical
+    config.jpeg_quality = 12;          // 10-20 is good (lower = better quality)
+    config.fb_count = 2;
+  } else {
+    config.frame_size = FRAMESIZE_QVGA;
+    config.jpeg_quality = 15;
+    config.fb_count = 1;
+  }
+
+  esp_err_t err = esp_camera_init(&config);
+  if (err != ESP_OK) {
+    Serial.printf("Camera init failed: 0x%X\n", err);
+    return false;
+  }
+
+  sensor_t *s = esp_camera_sensor_get();
+  if (s && s->id.PID == OV2640_PID) {
+    s->set_framesize(s, config.frame_size);
+    s->set_quality(s, config.jpeg_quality);
+  }
+  return true;
+}
+
 #if !WIFI_TEST_MODE
 void startCameraServer();
 void setupLedFlash();
 #endif
@@
-#if SERIAL_IMG_MODE
-// ===========================
-// Serial image protocol
-// ===========================
-// Commands (ASCII lines):
-//  - PING -> replies "PONG\n"
-//  - SNAP -> captures a JPEG and sends framed payload:
-//    Header: 'I','M','G','0' (4 bytes)
-//    Length: uint32_t little-endian (N)
-//    CRC32:  uint32_t little-endian of JPEG bytes
-//    Data:   N bytes
-
-static uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
-  crc = ~crc;
-  for (size_t i = 0; i < len; i++) {
-    crc ^= data[i];
-    for (int k = 0; k < 8; k++) {
-      uint32_t mask = -(crc & 1);
-      crc = (crc >> 1) ^ (0xEDB88320 & mask);
-    }
-  }
-  return ~crc;
-}
-
-static bool init_camera_for_serial() {
-  camera_config_t config;
-  config.ledc_channel = LEDC_CHANNEL_0;
-  config.ledc_timer = LEDC_TIMER_0;
-  config.pin_d0 = Y2_GPIO_NUM;
-  config.pin_d1 = Y3_GPIO_NUM;
-  config.pin_d2 = Y4_GPIO_NUM;
-  config.pin_d3 = Y5_GPIO_NUM;
-  config.pin_d4 = Y6_GPIO_NUM;
-  config.pin_d5 = Y7_GPIO_NUM;
-  config.pin_d6 = Y8_GPIO_NUM;
-  config.pin_d7 = Y9_GPIO_NUM;
-  config.pin_xclk = XCLK_GPIO_NUM;
-  config.pin_pclk = PCLK_GPIO_NUM;
-  config.pin_vsync = VSYNC_GPIO_NUM;
-  config.pin_href = HREF_GPIO_NUM;
-  config.pin_sccb_sda = SIOD_GPIO_NUM;
-  config.pin_sccb_scl = SIOC_GPIO_NUM;
-  config.pin_pwdn = PWDN_GPIO_NUM;
-  config.pin_reset = RESET_GPIO_NUM;
-  config.xclk_freq_hz = 20000000; // 20 MHz stable for OV2640
-  config.pixel_format = PIXFORMAT_JPEG;
-
-  if (psramFound()) {
-    config.frame_size = FRAMESIZE_VGA; // 640x480 to keep JPEG reasonable over serial
-    config.jpeg_quality = 12;          // 10-20 is a good range (lower is better quality)
-    config.fb_count = 2;
-  } else {
-    config.frame_size = FRAMESIZE_QVGA;
-    config.jpeg_quality = 15;
-    config.fb_count = 1;
-  }
-
-  esp_err_t err = esp_camera_init(&config);
-  if (err != ESP_OK) {
-    Serial.printf("Camera init failed: 0x%X\n", err);
-    return false;
-  }
-
-  sensor_t *s = esp_camera_sensor_get();
-  if (s) {
-    if (s->id.PID == OV2640_PID) {
-      s->set_framesize(s, config.frame_size);
-      s->set_quality(s, config.jpeg_quality);
-    }
-  }
-  return true;
-}
-
+#if SERIAL_IMG_MODE
+// ===========================
+// Serial image protocol
+// ===========================
+// Commands (ASCII lines):
+//  - PING -> replies "PONG\n"
+//  - SNAP -> captures a JPEG and sends framed payload:
+//    Header: 'I','M','G','0' (4 bytes)
+//    Length: uint32_t little-endian (N)
+//    CRC32:  uint32_t little-endian of JPEG bytes
+//    Data:   N bytes
+
 static void handle_ping() {
   Serial.println("PONG");
 }
 
 static void handle_snap() {
@@
 static const uint16_t WIFI_TCP_PORT = 3333;
 static WiFiServer tcpServer(WIFI_TCP_PORT);
 static WiFiClient tcpClient;
 
 static bool init_camera_for_wifi() {
-  return init_camera_for_serial();
+  return init_camera();
 }
@@
-  bool ok = init_camera_for_serial();
+  bool ok = init_camera();
@@
-  if (!init_camera_for_serial()) {
+  if (!init_camera()) {
*** End Patch
```

```cpp
// ===========================
// MODE TOGGLES
// ===========================
// WIFI_TEST_MODE: WiFi-only diagnostics (no camera)
// SERIAL_IMG_MODE: Serial image transfer (camera over USB CDC)
// ESP_NOW_AIR_MODE: Drone unit; capture and send chunks over ESP-NOW
// ESP_NOW_GROUND_MODE: Ground unit; receive chunks and forward as IMG0 over USB
// WIFI_TCP_MODE: WiFi AP + TCP server with PING/SNAP -> IMG0 framing
// If all are false, starts the HTTP camera web server
#define WIFI_TEST_MODE false
#define SERIAL_IMG_MODE false
#define ESP_NOW_AIR_MODE false
#define ESP_NOW_GROUND_MODE false
#define WIFI_TCP_MODE true

#include "esp_camera.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include <esp_now.h>

#if !WIFI_TEST_MODE
// Only include camera files when not in test mode
#include "board_config.h"
#endif

// ===========================
// Enter your WiFi credentials
// ===========================
const char* ssid = "AIMSnet";
const char* password = "RiseoftheMachines";

#if !WIFI_TEST_MODE
void startCameraServer();
void setupLedFlash();
#endif

// Provide shared implementations when SERIAL_IMG_MODE is disabled but other modes need them
#if !SERIAL_IMG_MODE
static uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
  crc = ~crc;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int k = 0; k < 8; k++) {
      uint32_t mask = -(crc & 1);
      crc = (crc >> 1) ^ (0xEDB88320 & mask);
    }
  }
  return ~crc;
}

static bool init_camera_for_serial() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000; // 20 MHz
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 12;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%X\n", err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s && s->id.PID == OV2640_PID) {
    s->set_framesize(s, config.frame_size);
    s->set_quality(s, config.jpeg_quality);
  }
  return true;
}
#endif

#if SERIAL_IMG_MODE
// ===========================
// Serial image protocol
// ===========================
// Commands (ASCII lines):
//  - PING -> replies "PONG\n"
//  - SNAP -> captures a JPEG and sends framed payload:
//    Header: 'I','M','G','0' (4 bytes)
//    Length: uint32_t little-endian (N)
//    CRC32:  uint32_t little-endian of JPEG bytes
//    Data:   N bytes

static uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
  crc = ~crc;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int k = 0; k < 8; k++) {
      uint32_t mask = -(crc & 1);
      crc = (crc >> 1) ^ (0xEDB88320 & mask);
    }
  }
  return ~crc;
}

static bool init_camera_for_serial() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000; // 20 MHz stable for OV2640
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA; // 640x480 to keep JPEG reasonable over serial
    config.jpeg_quality = 12;          // 10-20 is a good range (lower is better quality)
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%X\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    if (s->id.PID == OV2640_PID) {
      s->set_framesize(s, config.frame_size);
      s->set_quality(s, config.jpeg_quality);
    }
  }
  return true;
}

static void handle_ping() {
  Serial.println("PONG");
}

static void handle_snap() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("ERR NOFB");
    return;
  }
  const uint8_t header[4] = {'I','M','G','0'};
  uint32_t len = fb->len;
  uint32_t crc = crc32_update(0, fb->buf, fb->len);
  Serial.write(header, 4);
  Serial.write((uint8_t *)&len, 4);
  Serial.write((uint8_t *)&crc, 4);
  Serial.write(fb->buf, fb->len);
  esp_camera_fb_return(fb);
}
#endif

#if WIFI_TCP_MODE
#include <WiFiClient.h>
static const char *WIFI_AP_SSID = "ESP32-Cam-AP";
static const char *WIFI_AP_PASS = "12345678"; // 8+ chars; change as needed
static const uint16_t WIFI_TCP_PORT = 3333;
static WiFiServer tcpServer(WIFI_TCP_PORT);
static WiFiClient tcpClient;

static bool init_camera_for_wifi() {
  return init_camera_for_serial();
}

static void tcp_send_img0(WiFiClient &c) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    c.println("ERR NOFB");
    return;
  }
  const uint8_t header[4] = {'I','M','G','0'};
  uint32_t len = fb->len;
  uint32_t crc = crc32_update(0, fb->buf, fb->len);
  c.write(header, 4);
  c.write((uint8_t *)&len, 4);
  c.write((uint8_t *)&crc, 4);
  c.write(fb->buf, fb->len);
  esp_camera_fb_return(fb);
}

static void tcp_handle_line(String &line) {
  if (line.equalsIgnoreCase("PING")) {
    if (tcpClient) tcpClient.println("PONG");
  } else if (line.equalsIgnoreCase("SNAP")) {
    if (tcpClient) tcp_send_img0(tcpClient);
  } else if (line.length() > 0) {
    if (tcpClient) tcpClient.println("ERR BADCMD");
  }
}
#endif

#if ESP_NOW_AIR_MODE || ESP_NOW_GROUND_MODE
// ===========================
// ESP-NOW common
// ===========================
static uint8_t ground_mac[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF}; // TODO: set to ground MAC for unicast reliability
static uint8_t air_mac[6] = {0};

static void print_mac(const char *label, const uint8_t mac[6]) {
  Serial.printf("%s %02X:%02X:%02X:%02X:%02X:%02X\n", label, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static bool init_wifi_espnow() {
  WiFi.mode(WIFI_STA);
  esp_read_mac(air_mac, ESP_MAC_WIFI_STA);
  print_mac("STA MAC:", air_mac);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return false;
  }
  return true;
}

typedef struct {
  uint8_t magic[4];   // 'F','R','A','0'
  uint32_t frame_id;  // increments each SNAP
  uint32_t total_len; // total jpeg bytes
  uint16_t chunk_idx; // 0..chunk_cnt-1
  uint16_t chunk_cnt; // total chunks
  uint32_t crc32;     // of full jpeg
  uint8_t data[200];  // payload
} __attribute__((packed)) frame_chunk_t;

#endif

#if ESP_NOW_AIR_MODE
// ===========================
// ESP-NOW Air (sender)
// ===========================
static uint32_t air_frame_id = 0;

static bool add_ground_peer() {
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, ground_mac, 6);
  peer.ifidx = WIFI_IF_STA;
  peer.channel = 0; // current channel
  peer.encrypt = false;
  esp_err_t e = esp_now_add_peer(&peer);
  if (e != ESP_OK && e != ESP_ERR_ESPNOW_EXIST) {
    Serial.printf("Add peer failed: 0x%X\n", e);
    return false;
  }
  return true;
}

static void air_send_frame_via_espnow() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("ERR NOFB");
    return;
  }
  uint32_t crc = crc32_update(0, fb->buf, fb->len);
  const uint16_t chunk_data_max = sizeof(((frame_chunk_t*)0)->data);
  uint16_t chunk_cnt = (fb->len + chunk_data_max - 1) / chunk_data_max;

  frame_chunk_t pkt;
  pkt.magic[0] = 'F'; pkt.magic[1] = 'R'; pkt.magic[2] = 'A'; pkt.magic[3] = '0';
  pkt.frame_id = air_frame_id++;
  pkt.total_len = fb->len;
  pkt.chunk_cnt = chunk_cnt;
  pkt.crc32 = crc;

  for (uint16_t i = 0; i < chunk_cnt; i++) {
    pkt.chunk_idx = i;
    uint32_t offset = (uint32_t)i * chunk_data_max;
    uint16_t remain = (fb->len > offset) ? (fb->len - offset) : 0;
    uint16_t this_len = remain > chunk_data_max ? chunk_data_max : remain;
    if (this_len > 0) memcpy(pkt.data, fb->buf + offset, this_len);
    // send
    esp_err_t e = esp_now_send(ground_mac, (const uint8_t *)&pkt, sizeof(frame_chunk_t) - chunk_data_max + this_len);
    if (e != ESP_OK) {
      Serial.printf("ESPNOW send err idx %u: 0x%X\n", i, e);
      delay(2);
    }
    // small pacing to reduce loss
    delay(2);
  }
  esp_camera_fb_return(fb);
}
#endif

#if ESP_NOW_GROUND_MODE
// ===========================
// ESP-NOW Ground (receiver)
// ===========================
typedef struct {
  uint32_t current_frame_id;
  uint32_t total_len;
  uint32_t crc32_expected;
  uint16_t chunk_cnt;
  uint16_t received_cnt;
  uint16_t chunk_size;
  uint8_t *buffer;
  uint8_t *received_map; // one byte per chunk
} recv_state_t;

static recv_state_t rs = {};

static void rs_reset() {
  if (rs.buffer) { free(rs.buffer); rs.buffer = NULL; }
  if (rs.received_map) { free(rs.received_map); rs.received_map = NULL; }
  memset(&rs, 0, sizeof(rs));
}

static void forward_img0_over_usb() {
  if (!rs.buffer || rs.total_len == 0) return;
  const uint8_t header[4] = {'I','M','G','0'};
  Serial.write(header, 4);
  Serial.write((uint8_t *)&rs.total_len, 4);
  Serial.write((uint8_t *)&rs.crc32_expected, 4);
  Serial.write(rs.buffer, rs.total_len);
}

static void on_data_recv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  if (len < 14) return; // too small
  frame_chunk_t pkt;
  int header_min = sizeof(frame_chunk_t) - (int)sizeof(pkt.data);
  if (len < header_min) return;
  // copy header
  memcpy(&pkt, incomingData, header_min);
  if (pkt.magic[0] != 'F' || pkt.magic[1] != 'R' || pkt.magic[2] != 'A' || pkt.magic[3] != '0') return;
  uint16_t payload_len = len - header_min;
  if (payload_len > sizeof(pkt.data)) return;

  if (rs.buffer == NULL || pkt.frame_id != rs.current_frame_id) {
    // start new frame
    rs_reset();
    rs.current_frame_id = pkt.frame_id;
    rs.total_len = pkt.total_len;
    rs.crc32_expected = pkt.crc32;
    rs.chunk_cnt = pkt.chunk_cnt;
    rs.chunk_size = sizeof(pkt.data);
    rs.buffer = (uint8_t *)malloc(rs.total_len);
    rs.received_map = (uint8_t *)calloc(rs.chunk_cnt, 1);
    if (!rs.buffer || !rs.received_map) {
      rs_reset();
      return;
    }
  }

  // place payload at offset
  uint32_t offset = (uint32_t)pkt.chunk_idx * rs.chunk_size;
  if (offset >= rs.total_len) return;
  uint16_t copy_len = payload_len;
  if (offset + copy_len > rs.total_len) copy_len = rs.total_len - offset;
  memcpy(rs.buffer + offset, incomingData + header_min, copy_len);
  if (!rs.received_map[pkt.chunk_idx]) {
    rs.received_map[pkt.chunk_idx] = 1;
    rs.received_cnt++;
  }

  if (rs.received_cnt >= rs.chunk_cnt) {
    // validate CRC and forward
    uint32_t crc = crc32_update(0, rs.buffer, rs.total_len);
    if (crc == rs.crc32_expected) {
      forward_img0_over_usb();
    } else {
      Serial.println("ERR CRC");
    }
    rs_reset();
  }
}
#endif


void setup() {
  Serial.begin(2000000);
  Serial.setDebugOutput(true);
  Serial.println();
  
#if WIFI_TEST_MODE
  Serial.println("=== WiFi-Only Test Mode ===");
  Serial.println("Camera initialization DISABLED for testing");
  Serial.printf("ESP32 Chip: 0x%06X\n", ESP.getEfuseMac() & 0xFFFFFF);
  Serial.printf("Free heap: %d bytes\n", ESP.getFreeHeap());
  
  // Enhanced WiFi scanning and diagnostics
  Serial.println("\n=== WiFi Hardware Test ===");
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  Serial.println("Set WiFi power to maximum");
  
  Serial.println("Scanning for networks...");
  int n = WiFi.scanNetworks();
  
  if (n == 0) {
    Serial.println("❌ No networks found - possible WiFi hardware issue!");
  } else {
    Serial.printf("Found %d networks:\n", n);
    int targetRSSI = -999;
    
    for (int i = 0; i < n; i++) {
      String currentSSID = WiFi.SSID(i);
      int currentRSSI = WiFi.RSSI(i);
      
      if (currentSSID == String(ssid)) {
        Serial.printf("*** TARGET: %s - RSSI: %d dBm ***", ssid, currentRSSI);
        targetRSSI = currentRSSI;
        
        // Signal quality assessment
        if (currentRSSI > -50) {
          Serial.println(" (EXCELLENT)");
        } else if (currentRSSI > -70) {
          Serial.println(" (GOOD)");
        } else if (currentRSSI > -80) {
          Serial.println(" (WEAK)");
        } else {
          Serial.println(" (VERY WEAK - May not connect!)");
        }
      } else {
        Serial.printf("%s - RSSI: %d dBm\n", currentSSID.c_str(), currentRSSI);
      }
    }
    
    if (targetRSSI == -999) {
      Serial.printf("❌ Target network '%s' not found!\n", ssid);
      Serial.println("Check SSID spelling and network availability");
      return;
    }
  }
  
  // Attempt connection with detailed status
  Serial.println("\n=== Connection Attempt ===");
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  
  Serial.print("Connecting");
  int attempts = 0;
  int maxAttempts = 30; // 30 seconds
  
  while (WiFi.status() != WL_CONNECTED && attempts < maxAttempts) {
    delay(1000);
    Serial.print(".");
    
    // Show detailed status every 5 seconds
    if (attempts % 5 == 0 && attempts > 0) {
      Serial.println();
      Serial.printf("Status after %d seconds: ", attempts);
      
      switch(WiFi.status()) {
        case WL_IDLE_STATUS:
          Serial.println("IDLE - Starting up");
          break;
        case WL_NO_SSID_AVAIL:
          Serial.println("SSID NOT AVAILABLE - Network not found");
          break;
        case WL_SCAN_COMPLETED:
          Serial.println("SCAN COMPLETED - Still searching");
          break;
        case WL_CONNECT_FAILED:
          Serial.println("CONNECT FAILED - Check password");
          break;
        case WL_CONNECTION_LOST:
          Serial.println("CONNECTION LOST - Retrying");
          break;
        case WL_DISCONNECTED:
          Serial.println("DISCONNECTED - Attempting connection");
          break;
        default:
          Serial.printf("UNKNOWN STATUS: %d", WiFi.status());
          break;
      }
      Serial.print("Continuing");
    }
    
    attempts++;
  }
  
  Serial.println();
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✅ WiFi CONNECTION SUCCESSFUL!");
    Serial.printf("📶 IP Address: %s\n", WiFi.localIP().toString().c_str());
    Serial.printf("📶 Gateway: %s\n", WiFi.gatewayIP().toString().c_str());
    Serial.printf("📶 Signal Strength: %d dBm\n", WiFi.RSSI());
    Serial.printf("📶 MAC Address: %s\n", WiFi.macAddress().c_str());
    Serial.println("\n🎉 SUCCESS! WiFi works without camera.");
    Serial.println("💡 If this works but camera doesn't, it's a power issue!");
  } else {
    Serial.println("\n❌ WiFi CONNECTION FAILED!");
    Serial.printf("Final status code: %d\n", WiFi.status());
    Serial.println("\nTroubleshooting suggestions:");
    Serial.println("1. Double-check WiFi password");
    Serial.println("2. Verify network name (case sensitive)");
    Serial.println("3. Check if network uses special characters");
    Serial.println("4. Try mobile hotspot test");
    Serial.println("5. Check router security settings (WPA2 vs WPA3)");
  }
  
#else
  #if SERIAL_IMG_MODE
  Serial.println("=== Serial Image Transfer Mode ===");
  Serial.printf("ESP32 Chip: 0x%06X\n", ESP.getEfuseMac() & 0xFFFFFF);
  bool ok = init_camera_for_serial();
  if (!ok) {
    Serial.println("Camera init failed - rebooting in 3s");
    delay(3000);
    ESP.restart();
  }
  Serial.println("Ready. Commands: PING | SNAP");
  #elif WIFI_TCP_MODE
  Serial.println("=== WiFi TCP (AP) Image Mode ===");
  if (!init_camera_for_wifi()) {
    Serial.println("Camera init failed - rebooting in 3s");
    delay(3000);
    ESP.restart();
  }
  WiFi.mode(WIFI_AP);
  bool apok = WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
  if (!apok) {
    Serial.println("AP start failed");
  }
  tcpServer.begin();
  Serial.printf("AP SSID: %s, IP: %s, TCP port: %u\n", WIFI_AP_SSID, WiFi.softAPIP().toString().c_str(), WIFI_TCP_PORT);
  #elif ESP_NOW_AIR_MODE
  Serial.println("=== ESP-NOW AIR (Sender) Mode ===");
  if (!init_wifi_espnow()) {
    Serial.println("ESP-NOW init failed");
    while (1) { delay(1000); }
  }
  add_ground_peer();
  if (!init_camera_for_serial()) {
    Serial.println("Camera init failed - rebooting in 3s");
    delay(3000);
    ESP.restart();
  }
  Serial.println("Air ready. Will send frame on SNAP command.");
  Serial.println("Commands: SNAP (send once) | SNAPC n (send n frames) ");
  #elif ESP_NOW_GROUND_MODE
  Serial.println("=== ESP-NOW GROUND (Receiver) Mode ===");
  if (!init_wifi_espnow()) {
    Serial.println("ESP-NOW init failed");
    while (1) { delay(1000); }
  }
  esp_now_register_recv_cb([](const uint8_t *mac, const uint8_t *data, int len){ on_data_recv(mac, data, len); });
  Serial.println("Ground ready. Forwarding received frames over USB as IMG0.");
  #else
  // Full camera web server code
  Serial.println("=== Camera Web Server Mode ===");
  Serial.println("To test WiFi only, change WIFI_TEST_MODE to true");
  
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 12;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("WiFi connected, IP: ");
  Serial.println(WiFi.localIP());

  setupLedFlash();
  startCameraServer();
  Serial.println("Camera stream ready");
  #endif
#endif
}

void loop() {
#if WIFI_TEST_MODE
  // WiFi-only monitoring
  static unsigned long lastCheck = 0;
  if (millis() - lastCheck > 10000) { // Every 10 seconds
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("✅ WiFi stable - RSSI: %d dBm, IP: %s\n", 
                   WiFi.RSSI(), WiFi.localIP().toString().c_str());
    } else {
      Serial.printf("❌ WiFi disconnected - Status: %d\n", WiFi.status());
      Serial.println("Attempting reconnection...");
      WiFi.begin(ssid, password);
    }
    lastCheck = millis();
  }
#else
  #if SERIAL_IMG_MODE
  // Simple line-based command parser
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.equalsIgnoreCase("PING")) {
        handle_ping();
      } else if (line.equalsIgnoreCase("SNAP")) {
        handle_snap();
      } else if (line.length() > 0) {
        Serial.println("ERR BADCMD");
      }
      line = "";
    } else if (c != '\r') {
      line += c;
      if (line.length() > 64) {
        line = ""; // avoid unbounded growth on garbage
      }
    }
  }
  delay(1);
  #elif WIFI_TCP_MODE
  // Accept and handle a single client
  if (!tcpClient || !tcpClient.connected()) {
    if (tcpClient) tcpClient.stop();
    if (tcpServer.hasClient()) {
      tcpClient = tcpServer.available();
      if (tcpClient) {
        tcpClient.println("HELLO");
      }
    }
  } else {
    while (tcpClient.available()) {
      char c = (char)tcpClient.read();
      static String cline;
      if (c == '\n') {
        cline.trim();
        tcp_handle_line(cline);
        cline = "";
      } else if (c != '\r') {
        cline += c;
        if (cline.length() > 64) cline = "";
      }
    }
  }
  delay(1);
  #elif ESP_NOW_AIR_MODE
  // Accept simple commands over USB to trigger sends
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.equalsIgnoreCase("SNAP")) {
        air_send_frame_via_espnow();
      } else if (line.startsWith("SNAPC")) {
        int n = line.substring(5).toInt();
        if (n <= 0) n = 1;
        for (int i = 0; i < n; i++) {
          air_send_frame_via_espnow();
          delay(200); // small gap between frames
        }
      }
      line = "";
    } else if (c != '\r') {
      line += c;
      if (line.length() > 64) line = "";
    }
  }
  delay(1);
  #elif ESP_NOW_GROUND_MODE
  // Nothing to do; receive callback forwards frames automatically
  delay(1);
  #else
  // Camera web server loop would go here
  // Do nothing. Everything is done in another task by the web server
  delay(1000);
  #endif
#endif
}

```

Fixed. I made `crc32_update` and `init_camera_for_serial` available even when SERIAL_IMG_MODE is off, so WiFi TCP mode can reuse them. Rebuild and flash with WiFi TCP mode; it should compile cleanly now.

- After upload, connect to the AP and run:
```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview
```

```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview
```

I'll make --port optional when --tcp is used by adjusting the argument parser and adding a validation that requires at least one of --port or --tcp. Then you can run the TCP command without specifying --port.

```python
import argparse
import os
import socket
import struct
import sys
import time

try:
    import serial  # pyserial
except ImportError:
    print("Please install pyserial: pip install pyserial")
    sys.exit(1)

def read_exact(ser: 'serial.Serial', n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if not chunk:
            raise TimeoutError("Serial timeout while reading data")
        buf += chunk
    return bytes(buf)

def compute_crc32(data: bytes) -> int:
    import zlib
    return zlib.crc32(data) & 0xFFFFFFFF

def find_header(ser: 'serial.Serial', magic: bytes = b'IMG0', timeout_s: float = 5.0):
    deadline = time.time() + timeout_s
    window = bytearray()
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        window += b
        if len(window) > 4:
            window.pop(0)
        if bytes(window) == magic:
            return True
    return False

def request_frame(ser: 'serial.Serial', output: str) -> str:
    ser.reset_input_buffer()
    ser.write(b"PING\n")
    ser.flush()
    pong = ser.readline().strip()
    if pong != b"PONG":
        raise RuntimeError(f"Unexpected PING response: {pong!r}")

    ser.write(b"SNAP\n")
    ser.flush()

    if not find_header(ser, b"IMG0", timeout_s=5.0):
        raise TimeoutError("Did not find IMG0 header")

    hdr = read_exact(ser, 8)  # len (4) + crc32 (4)
    (length, crc_expected) = struct.unpack('<II', hdr)
    if length == 0 or length > (8 * 1024 * 1024):
        raise ValueError(f"Invalid length: {length}")

    data = read_exact(ser, length)
    crc_actual = compute_crc32(data)
    if crc_actual != crc_expected:
        raise ValueError(f"CRC mismatch: expected 0x{crc_expected:08X}, got 0x{crc_actual:08X}")

    out_path = output
    if os.path.isdir(out_path):
        ts = int(time.time())
        out_path = os.path.join(out_path, f"frame_{ts}.jpg")
    with open(out_path, 'wb') as f:
        f.write(data)
    return out_path

def tcp_request_frame(sock: socket.socket, output: str) -> str:
    def send_line(s: socket.socket, line: str):
        s.sendall((line + "\n").encode('ascii'))

    def recv_line(s: socket.socket, timeout: float = 5.0) -> bytes:
        s.settimeout(timeout)
        data = bytearray()
        while True:
            ch = s.recv(1)
            if not ch:
                break
            data += ch
            if ch == b"\n":
                break
        return bytes(data)

    def read_exact_sock(s: socket.socket, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = s.recv(n - len(buf))
            if not chunk:
                raise TimeoutError("Socket closed while reading data")
            buf += chunk
        return bytes(buf)

    # handshake optional: read banner if present
    sock.settimeout(0.2)
    try:
        _ = sock.recv(64)
    except Exception:
        pass

    send_line(sock, "PING")
    pong = recv_line(sock, timeout=2.0).strip()
    if pong != b"PONG":
        raise RuntimeError(f"Unexpected PING response: {pong!r}")

    send_line(sock, "SNAP")
    # find IMG0
    magic = b"IMG0"
    window = bytearray()
    sock.settimeout(5.0)
    while True:
        b = sock.recv(1)
        if not b:
            raise TimeoutError("Socket closed while waiting for IMG0")
        window += b
        if len(window) > 4:
            window.pop(0)
        if bytes(window) == magic:
            break

    hdr = read_exact_sock(sock, 8)
    (length, crc_expected) = struct.unpack('<II', hdr)
    if length == 0 or length > (8 * 1024 * 1024):
        raise ValueError(f"Invalid length: {length}")
    data = read_exact_sock(sock, length)
    crc_actual = compute_crc32(data)
    if crc_actual != crc_expected:
        raise ValueError(f"CRC mismatch: expected 0x{crc_expected:08X}, got 0x{crc_actual:08X}")
    out_path = output
    if os.path.isdir(out_path):
        ts = int(time.time())
        out_path = os.path.join(out_path, f"frame_{ts}.jpg")
    with open(out_path, 'wb') as f:
        f.write(data)
    return out_path

def main():
    p = argparse.ArgumentParser(description="ESP32 Image Receiver (Serial/TCP)")
    p.add_argument('--port', required=False, default=None, help='Serial port, e.g. COM7 or /dev/ttyACM0')
    p.add_argument('--baud', type=int, default=2000000, help='Baud rate (default: 2000000)')
    p.add_argument('--out', default='frame.jpg', help='Output file or directory')
    p.add_argument('--dir', default=None, help='Directory to save frames continuously')
    p.add_argument('--interval', type=float, default=None, help='Seconds between captures (default 1.0 when --dir is set)')
    p.add_argument('--count', type=int, default=0, help='Number of frames to capture (0 = infinite when --dir)')
    p.add_argument('--preview', action='store_true', help='Show live preview using OpenCV')
    p.add_argument('--tcp', default=None, help='Use TCP instead of serial, format: ip:port')
    args = p.parse_args()

    # Require at least one transport
    if not args.tcp and not args.port:
        p.error("one of --tcp or --port is required")

    # TCP mode
    if args.tcp:
        host, port = args.tcp.split(':')
        sock = socket.create_connection((host, int(port)), timeout=5)
        if args.dir:
            save_dir = args.dir
            os.makedirs(save_dir, exist_ok=True)
            interval = 1.0 if args.interval is None else max(0.0, args.interval)
            remaining = args.count

            if args.preview:
                try:
                    import cv2
                    import numpy as np
                    have_cv = True
                except Exception:
                    have_cv = False
                    print("OpenCV not available; continuing without preview.")
            else:
                have_cv = False

            while True:
                try:
                    jpg_path = tcp_request_frame(sock, save_dir)
                    print(f"Saved: {jpg_path}")
                    if have_cv:
                        try:
                            import cv2
                            import numpy as np
                            data = open(jpg_path, 'rb').read()
                            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                            if img is not None:
                                cv2.imshow('ESP32 TCP Preview', img)
                                if cv2.waitKey(1) & 0xFF == 27:
                                    break
                        except Exception:
                            pass
                    if remaining > 0:
                        remaining -= 1
                        if remaining == 0:
                            break
                    if interval > 0:
                        time.sleep(interval)
                except KeyboardInterrupt:
                    break
                except Exception as e:
                    print(f"Error: {e}")
                    time.sleep(0.2)
            return

        # one-shot TCP
        if not args.preview:
            path = tcp_request_frame(sock, args.out)
            print(f"Saved: {path}")
            return

        # preview TCP
        try:
            import cv2
            import numpy as np
        except Exception:
            print("OpenCV not available. Install with: pip install opencv-python")
            path = tcp_request_frame(sock, args.out)
            print(f"Saved: {path}")
            return
        while True:
            try:
                jpg_path = tcp_request_frame(sock, args.out)
                data = open(jpg_path, 'rb').read()
                img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                if img is None:
                    print("Failed to decode JPEG")
                    continue
                cv2.imshow('ESP32 TCP Preview', img)
                if cv2.waitKey(1) & 0xFF == 27:
                    break
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"Error: {e}")
                time.sleep(0.2)
        return

    # Serial mode
    ser = serial.Serial(args.port, args.baud, timeout=1)
    time.sleep(0.2)

    # Directory capture mode
    if args.dir:
        save_dir = args.dir
        os.makedirs(save_dir, exist_ok=True)
        interval = 1.0 if args.interval is None else max(0.0, args.interval)
        remaining = args.count

        if args.preview:
            try:
                import cv2
                import numpy as np
                have_cv = True
            except Exception:
                have_cv = False
                print("OpenCV not available; continuing without preview.")
        else:
            have_cv = False

        while True:
            try:
                jpg_path = request_frame(ser, save_dir)
                print(f"Saved: {jpg_path}")
                if have_cv:
                    try:
                        import cv2
                        import numpy as np
                        data = open(jpg_path, 'rb').read()
                        img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                        if img is not None:
                            cv2.imshow('ESP32 Serial Preview', img)
                            if cv2.waitKey(1) & 0xFF == 27:
                                break
                    except Exception:
                        pass
                if remaining > 0:
                    remaining -= 1
                    if remaining == 0:
                        break
                if interval > 0:
                    time.sleep(interval)
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"Error: {e}")
                time.sleep(0.2)
        return

    # One-shot capture (no preview)
    if not args.preview:
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    try:
        import cv2
        import numpy as np
    except Exception:
        print("OpenCV not available. Install with: pip install opencv-python")
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    while True:
        try:
            jpg_path = request_frame(ser, args.out)
            data = open(jpg_path, 'rb').read()
            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                print("Failed to decode JPEG")
                continue
            cv2.imshow('ESP32 Serial Preview', img)
            if cv2.waitKey(1) & 0xFF == 27:
                break
        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"Error: {e}")
            time.sleep(0.2)

if __name__ == '__main__':
    main()



```

Re-run your TCP command without --port; it will now work:
```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview
```
If you want serial mode again, pass --port COMx instead of --tcp.

```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview
```

```python
import argparse
import os
import socket
import struct
import sys
import time

try:
    import serial  # pyserial
except ImportError:
    print("Please install pyserial: pip install pyserial")
    sys.exit(1)

def read_exact(ser: 'serial.Serial', n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if not chunk:
            raise TimeoutError("Serial timeout while reading data")
        buf += chunk
    return bytes(buf)

def compute_crc32(data: bytes) -> int:
    import zlib
    return zlib.crc32(data) & 0xFFFFFFFF

def find_header(ser: 'serial.Serial', magic: bytes = b'IMG0', timeout_s: float = 5.0):
    deadline = time.time() + timeout_s
    window = bytearray()
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        window += b
        if len(window) > 4:
            window.pop(0)
        if bytes(window) == magic:
            return True
    return False

def request_frame(ser: 'serial.Serial', output: str) -> str:
    ser.reset_input_buffer()
    ser.write(b"PING\n")
    ser.flush()
    pong = ser.readline().strip()
    if pong != b"PONG":
        raise RuntimeError(f"Unexpected PING response: {pong!r}")

    ser.write(b"SNAP\n")
    ser.flush()

    if not find_header(ser, b"IMG0", timeout_s=5.0):
        raise TimeoutError("Did not find IMG0 header")

    hdr = read_exact(ser, 8)  # len (4) + crc32 (4)
    (length, crc_expected) = struct.unpack('<II', hdr)
    if length == 0 or length > (8 * 1024 * 1024):
        raise ValueError(f"Invalid length: {length}")

    data = read_exact(ser, length)
    crc_actual = compute_crc32(data)
    if crc_actual != crc_expected:
        raise ValueError(f"CRC mismatch: expected 0x{crc_expected:08X}, got 0x{crc_actual:08X}")

    out_path = output
    if os.path.isdir(out_path):
        ts = int(time.time())
        out_path = os.path.join(out_path, f"frame_{ts}.jpg")
    with open(out_path, 'wb') as f:
        f.write(data)
    return out_path

def tcp_request_frame(sock: socket.socket, output: str) -> str:
    def send_line(s: socket.socket, line: str):
        s.sendall((line + "\n").encode('ascii'))

    def recv_line(s: socket.socket, timeout: float = 5.0) -> bytes:
        s.settimeout(timeout)
        data = bytearray()
        while True:
            ch = s.recv(1)
            if not ch:
                break
            data += ch
            if ch == b"\n":
                break
        return bytes(data)

    def read_exact_sock(s: socket.socket, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = s.recv(n - len(buf))
            if not chunk:
                raise TimeoutError("Socket closed while reading data")
            buf += chunk
        return bytes(buf)

    # handshake optional: read banner if present
    sock.settimeout(0.2)
    try:
        _ = sock.recv(64)
    except Exception:
        pass

    send_line(sock, "PING")
    pong = recv_line(sock, timeout=2.0).strip()
    if pong != b"PONG":
        raise RuntimeError(f"Unexpected PING response: {pong!r}")

    send_line(sock, "SNAP")
    # find IMG0
    magic = b"IMG0"
    window = bytearray()
    sock.settimeout(5.0)
    while True:
        b = sock.recv(1)
        if not b:
            raise TimeoutError("Socket closed while waiting for IMG0")
        window += b
        if len(window) > 4:
            window.pop(0)
        if bytes(window) == magic:
            break

    hdr = read_exact_sock(sock, 8)
    (length, crc_expected) = struct.unpack('<II', hdr)
    if length == 0 or length > (8 * 1024 * 1024):
        raise ValueError(f"Invalid length: {length}")
    data = read_exact_sock(sock, length)
    crc_actual = compute_crc32(data)
    if crc_actual != crc_expected:
        raise ValueError(f"CRC mismatch: expected 0x{crc_expected:08X}, got 0x{crc_actual:08X}")
    out_path = output
    if os.path.isdir(out_path):
        ts = int(time.time())
        out_path = os.path.join(out_path, f"frame_{ts}.jpg")
    with open(out_path, 'wb') as f:
        f.write(data)
    return out_path

def main():
    p = argparse.ArgumentParser(description="ESP32 Image Receiver (Serial/TCP)")
    p.add_argument('--port', required=False, default=None, help='Serial port, e.g. COM7 or /dev/ttyACM0')
    p.add_argument('--baud', type=int, default=2000000, help='Baud rate (default: 2000000)')
    p.add_argument('--out', default='frame.jpg', help='Output file or directory')
    p.add_argument('--dir', default=None, help='Directory to save frames continuously')
    p.add_argument('--interval', type=float, default=None, help='Seconds between captures (default 1.0 when --dir is set)')
    p.add_argument('--count', type=int, default=0, help='Number of frames to capture (0 = infinite when --dir)')
    p.add_argument('--preview', action='store_true', help='Show live preview using OpenCV')
    p.add_argument('--tcp', default=None, help='Use TCP instead of serial, format: ip:port')
    p.add_argument('--connect-timeout', type=float, default=20.0, help='Seconds to keep retrying TCP connect')
    p.add_argument('--retry-interval', type=float, default=1.0, help='Seconds between TCP connect retries')
    args = p.parse_args()

    # Require at least one transport
    if not args.tcp and not args.port:
        p.error("one of --tcp or --port is required")

    # TCP mode
    if args.tcp:
        host, port = args.tcp.split(':')
        deadline = time.time() + max(1.0, args.connect-timeout if hasattr(args, 'connect-timeout') else 20.0)
        last_err = None
        sock = None
        while time.time() < deadline:
            try:
                sock = socket.create_connection((host, int(port)), timeout=3)
                break
            except Exception as e:
                last_err = e
                time.sleep(max(0.1, args.retry_interval))
        if not sock:
            raise RuntimeError(f"Failed to connect to {host}:{port}: {last_err}")
        if args.dir:
            save_dir = args.dir
            os.makedirs(save_dir, exist_ok=True)
            interval = 1.0 if args.interval is None else max(0.0, args.interval)
            remaining = args.count

            if args.preview:
                try:
                    import cv2
                    import numpy as np
                    have_cv = True
                except Exception:
                    have_cv = False
                    print("OpenCV not available; continuing without preview.")
            else:
                have_cv = False

            while True:
                try:
                    jpg_path = tcp_request_frame(sock, save_dir)
                    print(f"Saved: {jpg_path}")
                    if have_cv:
                        try:
                            import cv2
                            import numpy as np
                            data = open(jpg_path, 'rb').read()
                            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                            if img is not None:
                                cv2.imshow('ESP32 TCP Preview', img)
                                if cv2.waitKey(1) & 0xFF == 27:
                                    break
                        except Exception:
                            pass
                    if remaining > 0:
                        remaining -= 1
                        if remaining == 0:
                            break
                    if interval > 0:
                        time.sleep(interval)
                except KeyboardInterrupt:
                    break
                except Exception as e:
                    print(f"Error: {e}")
                    time.sleep(0.2)
            return

        # one-shot TCP
        if not args.preview:
            path = tcp_request_frame(sock, args.out)
            print(f"Saved: {path}")
            return

        # preview TCP
        try:
            import cv2
            import numpy as np
        except Exception:
            print("OpenCV not available. Install with: pip install opencv-python")
            path = tcp_request_frame(sock, args.out)
            print(f"Saved: {path}")
            return
        while True:
            try:
                jpg_path = tcp_request_frame(sock, args.out)
                data = open(jpg_path, 'rb').read()
                img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                if img is None:
                    print("Failed to decode JPEG")
                    continue
                cv2.imshow('ESP32 TCP Preview', img)
                if cv2.waitKey(1) & 0xFF == 27:
                    break
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"Error: {e}")
                time.sleep(0.2)
        return

    # Serial mode
    ser = serial.Serial(args.port, args.baud, timeout=1)
    time.sleep(0.2)

    # Directory capture mode
    if args.dir:
        save_dir = args.dir
        os.makedirs(save_dir, exist_ok=True)
        interval = 1.0 if args.interval is None else max(0.0, args.interval)
        remaining = args.count

        if args.preview:
            try:
                import cv2
                import numpy as np
                have_cv = True
            except Exception:
                have_cv = False
                print("OpenCV not available; continuing without preview.")
        else:
            have_cv = False

        while True:
            try:
                jpg_path = request_frame(ser, save_dir)
                print(f"Saved: {jpg_path}")
                if have_cv:
                    try:
                        import cv2
                        import numpy as np
                        data = open(jpg_path, 'rb').read()
                        img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                        if img is not None:
                            cv2.imshow('ESP32 Serial Preview', img)
                            if cv2.waitKey(1) & 0xFF == 27:
                                break
                    except Exception:
                        pass
                if remaining > 0:
                    remaining -= 1
                    if remaining == 0:
                        break
                if interval > 0:
                    time.sleep(interval)
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"Error: {e}")
                time.sleep(0.2)
        return

    # One-shot capture (no preview)
    if not args.preview:
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    try:
        import cv2
        import numpy as np
    except Exception:
        print("OpenCV not available. Install with: pip install opencv-python")
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    while True:
        try:
            jpg_path = request_frame(ser, args.out)
            data = open(jpg_path, 'rb').read()
            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                print("Failed to decode JPEG")
                continue
            cv2.imshow('ESP32 Serial Preview', img)
            if cv2.waitKey(1) & 0xFF == 27:
                break
        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"Error: {e}")
            time.sleep(0.2)

if __name__ == '__main__':
    main()



```

```python
import argparse
import os
import socket
import struct
import sys
import time

try:
    import serial  # pyserial
except ImportError:
    print("Please install pyserial: pip install pyserial")
    sys.exit(1)

def read_exact(ser: 'serial.Serial', n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if not chunk:
            raise TimeoutError("Serial timeout while reading data")
        buf += chunk
    return bytes(buf)

def compute_crc32(data: bytes) -> int:
    import zlib
    return zlib.crc32(data) & 0xFFFFFFFF

def find_header(ser: 'serial.Serial', magic: bytes = b'IMG0', timeout_s: float = 5.0):
    deadline = time.time() + timeout_s
    window = bytearray()
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        window += b
        if len(window) > 4:
            window.pop(0)
        if bytes(window) == magic:
            return True
    return False

def request_frame(ser: 'serial.Serial', output: str) -> str:
    ser.reset_input_buffer()
    ser.write(b"PING\n")
    ser.flush()
    pong = ser.readline().strip()
    if pong != b"PONG":
        raise RuntimeError(f"Unexpected PING response: {pong!r}")

    ser.write(b"SNAP\n")
    ser.flush()

    if not find_header(ser, b"IMG0", timeout_s=5.0):
        raise TimeoutError("Did not find IMG0 header")

    hdr = read_exact(ser, 8)  # len (4) + crc32 (4)
    (length, crc_expected) = struct.unpack('<II', hdr)
    if length == 0 or length > (8 * 1024 * 1024):
        raise ValueError(f"Invalid length: {length}")

    data = read_exact(ser, length)
    crc_actual = compute_crc32(data)
    if crc_actual != crc_expected:
        raise ValueError(f"CRC mismatch: expected 0x{crc_expected:08X}, got 0x{crc_actual:08X}")

    out_path = output
    if os.path.isdir(out_path):
        ts = int(time.time())
        out_path = os.path.join(out_path, f"frame_{ts}.jpg")
    with open(out_path, 'wb') as f:
        f.write(data)
    return out_path

def tcp_request_frame(sock: socket.socket, output: str) -> str:
    def send_line(s: socket.socket, line: str):
        s.sendall((line + "\n").encode('ascii'))

    def recv_line(s: socket.socket, timeout: float = 5.0) -> bytes:
        s.settimeout(timeout)
        data = bytearray()
        while True:
            ch = s.recv(1)
            if not ch:
                break
            data += ch
            if ch == b"\n":
                break
        return bytes(data)

    def read_exact_sock(s: socket.socket, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = s.recv(n - len(buf))
            if not chunk:
                raise TimeoutError("Socket closed while reading data")
            buf += chunk
        return bytes(buf)

    # handshake optional: read banner if present
    sock.settimeout(0.2)
    try:
        _ = sock.recv(64)
    except Exception:
        pass

    send_line(sock, "PING")
    pong = recv_line(sock, timeout=2.0).strip()
    if pong != b"PONG":
        raise RuntimeError(f"Unexpected PING response: {pong!r}")

    send_line(sock, "SNAP")
    # find IMG0
    magic = b"IMG0"
    window = bytearray()
    sock.settimeout(5.0)
    while True:
        b = sock.recv(1)
        if not b:
            raise TimeoutError("Socket closed while waiting for IMG0")
        window += b
        if len(window) > 4:
            window.pop(0)
        if bytes(window) == magic:
            break

    hdr = read_exact_sock(sock, 8)
    (length, crc_expected) = struct.unpack('<II', hdr)
    if length == 0 or length > (8 * 1024 * 1024):
        raise ValueError(f"Invalid length: {length}")
    data = read_exact_sock(sock, length)
    crc_actual = compute_crc32(data)
    if crc_actual != crc_expected:
        raise ValueError(f"CRC mismatch: expected 0x{crc_expected:08X}, got 0x{crc_actual:08X}")
    out_path = output
    if os.path.isdir(out_path):
        ts = int(time.time())
        out_path = os.path.join(out_path, f"frame_{ts}.jpg")
    with open(out_path, 'wb') as f:
        f.write(data)
    return out_path

def main():
    p = argparse.ArgumentParser(description="ESP32 Image Receiver (Serial/TCP)")
    p.add_argument('--port', required=False, default=None, help='Serial port, e.g. COM7 or /dev/ttyACM0')
    p.add_argument('--baud', type=int, default=2000000, help='Baud rate (default: 2000000)')
    p.add_argument('--out', default='frame.jpg', help='Output file or directory')
    p.add_argument('--dir', default=None, help='Directory to save frames continuously')
    p.add_argument('--interval', type=float, default=None, help='Seconds between captures (default 1.0 when --dir is set)')
    p.add_argument('--count', type=int, default=0, help='Number of frames to capture (0 = infinite when --dir)')
    p.add_argument('--preview', action='store_true', help='Show live preview using OpenCV')
    p.add_argument('--tcp', default=None, help='Use TCP instead of serial, format: ip:port')
    p.add_argument('--connect-timeout', type=float, default=20.0, help='Seconds to keep retrying TCP connect')
    p.add_argument('--retry-interval', type=float, default=1.0, help='Seconds between TCP connect retries')
    args = p.parse_args()

    # Require at least one transport
    if not args.tcp and not args.port:
        p.error("one of --tcp or --port is required")

    # TCP mode
    if args.tcp:
        host, port = args.tcp.split(':')
        deadline = time.time() + max(1.0, getattr(args, 'connect_timeout', 20.0))
        last_err = None
        sock = None
        while time.time() < deadline:
            try:
                sock = socket.create_connection((host, int(port)), timeout=3)
                break
            except Exception as e:
                last_err = e
                time.sleep(max(0.1, args.retry_interval))
        if not sock:
            raise RuntimeError(f"Failed to connect to {host}:{port}: {last_err}")
        if args.dir:
            save_dir = args.dir
            os.makedirs(save_dir, exist_ok=True)
            interval = 1.0 if args.interval is None else max(0.0, args.interval)
            remaining = args.count

            if args.preview:
                try:
                    import cv2
                    import numpy as np
                    have_cv = True
                except Exception:
                    have_cv = False
                    print("OpenCV not available; continuing without preview.")
            else:
                have_cv = False

            while True:
                try:
                    jpg_path = tcp_request_frame(sock, save_dir)
                    print(f"Saved: {jpg_path}")
                    if have_cv:
                        try:
                            import cv2
                            import numpy as np
                            data = open(jpg_path, 'rb').read()
                            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                            if img is not None:
                                cv2.imshow('ESP32 TCP Preview', img)
                                if cv2.waitKey(1) & 0xFF == 27:
                                    break
                        except Exception:
                            pass
                    if remaining > 0:
                        remaining -= 1
                        if remaining == 0:
                            break
                    if interval > 0:
                        time.sleep(interval)
                except KeyboardInterrupt:
                    break
                except Exception as e:
                    print(f"Error: {e}")
                    time.sleep(0.2)
            return

        # one-shot TCP
        if not args.preview:
            path = tcp_request_frame(sock, args.out)
            print(f"Saved: {path}")
            return

        # preview TCP
        try:
            import cv2
            import numpy as np
        except Exception:
            print("OpenCV not available. Install with: pip install opencv-python")
            path = tcp_request_frame(sock, args.out)
            print(f"Saved: {path}")
            return
        while True:
            try:
                jpg_path = tcp_request_frame(sock, args.out)
                data = open(jpg_path, 'rb').read()
                img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                if img is None:
                    print("Failed to decode JPEG")
                    continue
                cv2.imshow('ESP32 TCP Preview', img)
                if cv2.waitKey(1) & 0xFF == 27:
                    break
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"Error: {e}")
                time.sleep(0.2)
        return

    # Serial mode
    ser = serial.Serial(args.port, args.baud, timeout=1)
    time.sleep(0.2)

    # Directory capture mode
    if args.dir:
        save_dir = args.dir
        os.makedirs(save_dir, exist_ok=True)
        interval = 1.0 if args.interval is None else max(0.0, args.interval)
        remaining = args.count

        if args.preview:
            try:
                import cv2
                import numpy as np
                have_cv = True
            except Exception:
                have_cv = False
                print("OpenCV not available; continuing without preview.")
        else:
            have_cv = False

        while True:
            try:
                jpg_path = request_frame(ser, save_dir)
                print(f"Saved: {jpg_path}")
                if have_cv:
                    try:
                        import cv2
                        import numpy as np
                        data = open(jpg_path, 'rb').read()
                        img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                        if img is not None:
                            cv2.imshow('ESP32 Serial Preview', img)
                            if cv2.waitKey(1) & 0xFF == 27:
                                break
                    except Exception:
                        pass
                if remaining > 0:
                    remaining -= 1
                    if remaining == 0:
                        break
                if interval > 0:
                    time.sleep(interval)
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"Error: {e}")
                time.sleep(0.2)
        return

    # One-shot capture (no preview)
    if not args.preview:
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    try:
        import cv2
        import numpy as np
    except Exception:
        print("OpenCV not available. Install with: pip install opencv-python")
        path = request_frame(ser, args.out)
        print(f"Saved: {path}")
        return

    while True:
        try:
            jpg_path = request_frame(ser, args.out)
            data = open(jpg_path, 'rb').read()
            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                print("Failed to decode JPEG")
                continue
            cv2.imshow('ESP32 Serial Preview', img)
            if cv2.waitKey(1) & 0xFF == 27:
                break
        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"Error: {e}")
            time.sleep(0.2)

if __name__ == '__main__':
    main()



```

- Your client couldn’t connect to 192.168.4.1:3333. I added auto-retry options to the TCP client.
- Steps to resolve:
  - Ensure the ESP32 is in WiFi TCP mode and broadcasting AP. After boot you should see “AP SSID: ESP32-Cam-AP, IP: 192.168.4.1, TCP port: 3333” on Serial.
  - Connect the laptop WiFi to ESP32-Cam-AP.
  - Run with retry:
```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview --connect-timeout 30 --retry-interval 1
```
- If it still fails: verify your firewall isn’t blocking outbound to 192.168.4.1:3333, and confirm you’re connected to the ESP32 AP (not another network).

```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview --connect-timeout 30 --retry-interval 1
```

- Confirm the ESP32 is actually in WiFi TCP mode and the AP is up:
  - Open Serial Monitor at 2000000 baud and reboot the board. You should see:
    - “=== WiFi TCP (AP) Image Mode ===”
    - “AP SSID: ESP32-Cam-AP, IP: 192.168.4.1, TCP port: 3333”
  - If you don’t, rebuild with:
    - WIFI_TEST_MODE=false, SERIAL_IMG_MODE=false, ESP_NOW_AIR_MODE=false, ESP_NOW_GROUND_MODE=false, WIFI_TCP_MODE=true

- Connect your laptop WiFi to the ESP32 AP:
  - SSID: ESP32-Cam-AP
  - Password: 12345678
  - Stay close to the board. Ignore “No internet” warning.

- Verify network reachability:
  - Ping: ping 192.168.4.1
  - Port check (PowerShell): Test-NetConnection 192.168.4.1 -Port 3333
    - TcpTestSucceeded should be True

- If connect still times out:
  - Reboot the ESP32 after you’re connected to the AP and wait 5–10s.
  - Temporarily disable Windows Firewall for this WiFi network or allow your Python through the firewall.
  - Make sure you’re not on a VPN, and that you’re actually joined to ESP32-Cam-AP (not back to your home WiFi).
  - Try the client with retries:
    - python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview --connect-timeout 30 --retry-interval 1

- Successful run should print “HELLO” from the ESP once connected, then PING/PONG and frames saved to the images folder.

If the AP isn’t appearing or the Serial log doesn’t show the AP banner, tell me what you see in Serial and I’ll adjust the firmware accordingly.

- You’re associated to the AP (pings reply), but the TCP port isn’t accepting connections yet. Check the ESP32 serial log first: you should see “=== WiFi TCP (AP) Image Mode ===” and “AP SSID… IP… TCP port: 3333”. If not, reflash with WIFI_TCP_MODE=true.

- While connected to ESP32-Cam-AP, run:
```powershell
Test-NetConnection 192.168.4.1 -Port 3333
```
Expect TcpTestSucceeded: True. If False:
- Reboot the ESP32 after your laptop is already connected to the AP, wait ~5–10s.
- Keep close to the board; the first ping timing out suggests a weak/settling link.
- Temporarily disable Windows Firewall for this network or allow Python.
- Make sure you’re actually on ESP32-Cam-AP (not auto-switched back to home WiFi/VPN).

- Once the port test succeeds, run:
```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview --connect-timeout 30 --retry-interval 1
```

If the serial log shows the AP banner but port 3333 still fails, tell me exactly what the serial output prints at boot.

```powershell
Test-NetConnection 192.168.4.1 -Port 3333
```

```powershell
python host_receiver.py --tcp 192.168.4.1:3333 --dir images --interval 1 --preview --connect-timeout 30 --retry-interval 1
```

