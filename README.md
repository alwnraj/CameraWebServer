# ESP32 Camera Web Server for XIAO ESP32-S3

This is a working ESP32 camera web server implementation specifically configured for the **XIAO ESP32-S3** board fitted with a camera module.

## Features

- ✅ **Camera streaming** via web browser
- ✅ **Photo capture** functionality  
- ✅ **Camera controls** (brightness, contrast, saturation, etc.)
- ✅ **Multiple resolution support** (QVGA to UXGA)
- ✅ **PSRAM support** for high-quality images
- ✅ **LED flash control** (if LED pin is defined)
- ✅ **Responsive web interface**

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

5. **Access the Camera:**
   - Open Serial Monitor (115200 baud)
   - Note the IP address displayed
   - Open a web browser and navigate to `http://[IP_ADDRESS]`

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


