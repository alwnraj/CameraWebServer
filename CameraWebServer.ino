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
