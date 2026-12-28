
#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <string.h>

// =====================================================
// WIFI ACCESS POINT CONFIGURATION
// =====================================================

const char* ssid = "DigiCam-FPV VTX";
const char* password = "12345678";

// =====================================================
// UDP CONFIGURATION
// =====================================================

WiFiUDP udp;
WiFiUDP discoveryUDP;

#define UDP_PORT          1234
#define DISCOVERY_PORT    1235
#define CHUNK_SIZE        1400
#define RX_TIMEOUT        5000

IPAddress receiverIP;

bool receiverConnected = false;

unsigned long lastHeartbeat = 0;

uint16_t frameID = 0;

const char* DISCOVERY_MSG = "DIGIFPV_DISCOVER";
const char* ACK_MSG = "DIGIFPV_ACK";

// Runtime camera settings (RAM only; defaults restored on reboot).
framesize_t currentFrameSize = FRAMESIZE_CIF;
int currentQuality = 5;  // OV2640: 0 = highest quality, 63 = lowest
bool cameraReady = false;

bool initCamera(framesize_t frameSize, int quality);

// =====================================================
// AI THINKER ESP32-CAM PIN CONFIGURATION
// =====================================================

#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5

#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// =====================================================
// UDP DISCOVERY AND CAMERA CONTROL (port 1235)
// =====================================================
// DIGIFPV_DISCOVER                 -> DIGIFPV_ACK (unchanged)
// DIGIFPV_GET                      -> DIGIFPV_OK VGA 5
// DIGIFPV_SET QVGA 15              -> DIGIFPV_OK QVGA 15
// DIGIFPV_SET KEEP 20              -> change JPEG quality only
// DIGIFPV_SET VGA KEEP             -> change resolution only
// DIGIFPV_ERR <reason>             -> rejected/failed command
//
// ASCII datagrams, case-sensitive. Replies go to the sender's UDP port.
// Only the currently discovered receiver IP may GET or SET settings.
// This is not cryptographic authentication; use a trusted WiFi network.
// Reconfiguration happens between frames, not in the video send loop.

struct ResolutionOption {
  const char* name;
  framesize_t size;
};

const ResolutionOption resolutions[] = {
  {"QQVGA", FRAMESIZE_QQVGA},
  {"QVGA",  FRAMESIZE_QVGA},
  {"CIF",   FRAMESIZE_CIF},
  {"HVGA",  FRAMESIZE_HVGA},
  {"VGA",   FRAMESIZE_VGA},
  {"SVGA",  FRAMESIZE_SVGA},
  {"XGA",   FRAMESIZE_XGA},
  {"SXGA",  FRAMESIZE_SXGA},
  {"UXGA",  FRAMESIZE_UXGA}
};

const char* resolutionName(framesize_t size) {
  for (const auto& item : resolutions) {
    if (item.size == size) return item.name;
  }
  return "UNKNOWN";
}

bool parseResolution(const char* token, framesize_t& size) {
  if (strcmp(token, "KEEP") == 0) return true;
  for (const auto& item : resolutions) {
    if (strcmp(token, item.name) == 0) {
      size = item.size;
      return true;
    }
  }
  return false;
}

bool parseQuality(const char* token, int& quality) {
  if (strcmp(token, "KEEP") == 0) return true;
  size_t n = strlen(token);
  if (n == 0 || n > 2) return false;
  int value = 0;
  for (size_t i = 0; i < n; ++i) {
    if (token[i] < '0' || token[i] > '9') return false;
    value = value * 10 + token[i] - '0';
  }
  if (value > 63) return false;
  quality = value;
  return true;
}

void sendControlReply(IPAddress ip, uint16_t port, const char* reply) {
  if (discoveryUDP.beginPacket(ip, port)) {
    discoveryUDP.print(reply);
    discoveryUDP.endPacket();
  }
}

void sendCameraStatus(IPAddress ip, uint16_t port) {
  if (!cameraReady) {
    sendControlReply(ip, port, "DIGIFPV_ERR CAMERA_UNAVAILABLE");
    return;
  }
  char reply[48];
  snprintf(reply, sizeof(reply), "DIGIFPV_OK %s %d",
           resolutionName(currentFrameSize), currentQuality);
  sendControlReply(ip, port, reply);
}

void expireReceiver() {
  if (receiverConnected && millis() - lastHeartbeat > RX_TIMEOUT) {
    receiverConnected = false;
    Serial.println("RX disconnected. Waiting for receiver...");
  }
}

void applyCameraSettings(framesize_t requestedSize, int requestedQuality,
                         IPAddress ip, uint16_t port) {
  // Idempotent: retrying a successfully applied UDP command is cheap.
  if (cameraReady && requestedSize == currentFrameSize &&
      requestedQuality == currentQuality) {
    sendCameraStatus(ip, port);
    return;
  }

  // Reallocate driver/DMA buffers for the requested settings, rather
  // than increasing resolution with buffers sized for the old mode.
  // No frame buffer is held by this sketch while changing settings.
  if (cameraReady) {
    esp_err_t err = esp_camera_deinit();
    cameraReady = false;
    if (err != ESP_OK) {
      Serial.printf("Camera deinit returned: 0x%x\n", (unsigned int)err);
    }
  }

  if (initCamera(requestedSize, requestedQuality)) {
    currentFrameSize = requestedSize;
    currentQuality = requestedQuality;
    cameraReady = true;
    lastHeartbeat = millis();
    Serial.printf("Camera settings: %s, JPEG quality %d\n",
                  resolutionName(currentFrameSize), currentQuality);
    sendCameraStatus(ip, port);
    return;
  }

  // Recover the last successful settings if the requested mode fails.
  cameraReady = initCamera(currentFrameSize, currentQuality);
  lastHeartbeat = millis();
  if (cameraReady) {
    char reply[64];
    snprintf(reply, sizeof(reply), "DIGIFPV_ERR APPLY_FAILED %s %d",
             resolutionName(currentFrameSize), currentQuality);
    sendControlReply(ip, port, reply);
  } else {
    sendControlReply(ip, port, "DIGIFPV_ERR CAMERA_UNAVAILABLE");
  }
}

void detectReceiver() {
  expireReceiver();

  // Bound work per iteration so control traffic cannot starve video.
  for (int count = 0; count < 8; ++count) {
    int packetSize = discoveryUDP.parsePacket();
    if (packetSize <= 0) break;

    char buffer[64];
    IPAddress senderIP = discoveryUDP.remoteIP();
    uint16_t senderPort = discoveryUDP.remotePort();
    int len = discoveryUDP.read(buffer, sizeof(buffer) - 1);
    // Drain oversized packets and reject partial or embedded-NUL input.
    while (discoveryUDP.available() > 0) {
      if (discoveryUDP.read() < 0) break;
    }
    if (len <= 0 || len != packetSize || memchr(buffer, '\0', len)) {
      sendControlReply(senderIP, senderPort, "DIGIFPV_ERR BAD_COMMAND");
      continue;
    }
    buffer[len] = '\0';

    if (strcmp(buffer, DISCOVERY_MSG) == 0) {
      if (!receiverConnected || receiverIP != senderIP) {
        receiverIP = senderIP;
        Serial.print("RX detected: ");
        Serial.println(receiverIP);
      }
      receiverConnected = true;
      lastHeartbeat = millis();
      sendControlReply(senderIP, senderPort, ACK_MSG);
      continue;
    }

    expireReceiver();
    if (!receiverConnected || receiverIP != senderIP) {
      sendControlReply(senderIP, senderPort, "DIGIFPV_ERR NOT_RECEIVER");
      continue;
    }

    if (strcmp(buffer, "DIGIFPV_GET") == 0) {
      lastHeartbeat = millis();
      sendCameraStatus(senderIP, senderPort);
      continue;
    }

    char* save = nullptr;
    const char* command = strtok_r(buffer, " \t\r\n", &save);
    const char* sizeToken = strtok_r(nullptr, " \t\r\n", &save);
    const char* qualityToken = strtok_r(nullptr, " \t\r\n", &save);
    const char* extra = strtok_r(nullptr, " \t\r\n", &save);

    if (!command || strcmp(command, "DIGIFPV_SET") != 0 ||
        !sizeToken || !qualityToken || extra) {
      sendControlReply(senderIP, senderPort, "DIGIFPV_ERR BAD_COMMAND");
      continue;
    }

    framesize_t requestedSize = currentFrameSize;
    int requestedQuality = currentQuality;
    if (!parseResolution(sizeToken, requestedSize)) {
      sendControlReply(senderIP, senderPort, "DIGIFPV_ERR BAD_RESOLUTION");
      continue;
    }
    if (!parseQuality(qualityToken, requestedQuality)) {
      sendControlReply(senderIP, senderPort, "DIGIFPV_ERR BAD_QUALITY");
      continue;
    }

    lastHeartbeat = millis();
    applyCameraSettings(requestedSize, requestedQuality, senderIP, senderPort);
  }
  expireReceiver();
}

// =====================================================
// CAMERA INITIALIZATION
// =====================================================

bool initCamera(framesize_t frameSize, int quality) {

  camera_config_t config = {};

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk  = XCLK_GPIO_NUM;
  config.pin_pclk  = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href  = HREF_GPIO_NUM;

  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn  = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  // Original high-performance configuration
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  config.frame_size   = frameSize;
  config.jpeg_quality = quality;
  config.fb_count     = 2;

  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_location = CAMERA_FB_IN_PSRAM;

  esp_err_t err = esp_camera_init(&config);

  if (err != ESP_OK) {

    Serial.printf(
      "Camera initialization failed: 0x%x\n",
      err
    );

    return false;
  }

  // Confirm the sensor accepted the requested size and quality.
  sensor_t* sensor = esp_camera_sensor_get();
  if (!sensor || sensor->status.framesize != frameSize ||
      sensor->set_quality(sensor, quality) != 0) {
    Serial.println("Camera settings verification failed.");
    esp_camera_deinit();
    return false;
  }

  Serial.println("Camera initialized.");
  return true;
}

// =====================================================
// TRANSMIT JPEG FRAME
// =====================================================

void transmitFrame() {

  camera_fb_t* fb = esp_camera_fb_get();

  if (!fb) {
    return;
  }

  frameID++;

  uint16_t totalPackets =
    (fb->len + CHUNK_SIZE - 1) / CHUNK_SIZE;

  for (uint16_t i = 0; i < totalPackets; i++) {

    size_t offset = i * CHUNK_SIZE;

    size_t size =
      (i == totalPackets - 1)
      ? fb->len - offset
      : CHUNK_SIZE;

    // Automatically detected receiver IP
    udp.beginPacket(receiverIP, UDP_PORT);

    // Original 6-byte UDP header
    udp.write(
      (uint8_t*)&frameID,
      sizeof(frameID)
    );

    udp.write(
      (uint8_t*)&i,
      sizeof(i)
    );

    udp.write(
      (uint8_t*)&totalPackets,
      sizeof(totalPackets)
    );

    // JPEG payload
    udp.write(
      fb->buf + offset,
      size
    );

    udp.endPacket();
  }

  esp_camera_fb_return(fb);
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  Serial.println();
  Serial.println("=========================");
  Serial.println("DigiCam-FPV ESP32 VTX");
  Serial.println("=========================");

  WiFi.mode(WIFI_AP);

  WiFi.setSleep(false);

  if (!WiFi.softAP(ssid, password)) {

    Serial.println("WiFi AP failed.");

    while (true) {
      delay(1000);
    }
  }

  Serial.print("WiFi SSID: ");
  Serial.println(ssid);

  Serial.print("VTX IP: ");
  Serial.println(WiFi.softAPIP());

  // Start video UDP socket
  udp.begin(UDP_PORT);

  // Start discovery UDP socket
  discoveryUDP.begin(DISCOVERY_PORT);

  cameraReady = initCamera(currentFrameSize, currentQuality);
  if (!cameraReady) {
    Serial.println("Camera unavailable; send DIGIFPV_SET to retry.");
  }

  Serial.print("Video port: ");
  Serial.println(UDP_PORT);

  Serial.print("Discovery/control port: ");
  Serial.println(DISCOVERY_PORT);

  Serial.println("Waiting for DIGI-FPV RX...");
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  // Check for receiver discovery and heartbeat
  detectReceiver();

  // Do not transmit until receiver is detected
  if (!receiverConnected || !cameraReady) {

    delay(5);
    return;
  }

  // Transmit video at maximum available speed
  transmitFrame();
}
