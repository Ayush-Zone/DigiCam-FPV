
#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiUdp.h>

// =====================================================
// WIFI ACCESS POINT CONFIGURATION
// =====================================================

const char* ssid = "DIGI-FPV VTX";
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
// AUTOMATIC RECEIVER DISCOVERY
// =====================================================

void detectReceiver() {

  int packetSize = discoveryUDP.parsePacket();

  while (packetSize > 0) {

    char buffer[64];

    IPAddress senderIP = discoveryUDP.remoteIP();
    uint16_t senderPort = discoveryUDP.remotePort();

    int len = discoveryUDP.read(
      buffer,
      sizeof(buffer) - 1
    );

    if (len > 0) {

      buffer[len] = '\0';

      if (strcmp(buffer, DISCOVERY_MSG) == 0) {

        // New receiver or receiver IP changed
        if (!receiverConnected ||
            receiverIP != senderIP) {

          receiverIP = senderIP;

          Serial.print("RX detected: ");
          Serial.println(receiverIP);
        }

        receiverConnected = true;
        lastHeartbeat = millis();

        // Send acknowledgement
        discoveryUDP.beginPacket(
          senderIP,
          senderPort
        );

        discoveryUDP.print(ACK_MSG);
        discoveryUDP.endPacket();
      }
    }

    packetSize = discoveryUDP.parsePacket();
  }

  // Check receiver heartbeat timeout
  if (receiverConnected &&
      millis() - lastHeartbeat > RX_TIMEOUT) {

    receiverConnected = false;

    Serial.println("RX disconnected.");
    Serial.println("Waiting for receiver...");
  }
}

// =====================================================
// CAMERA INITIALIZATION
// =====================================================

void initCamera() {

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

  config.frame_size   = FRAMESIZE_VGA;
  config.jpeg_quality = 5;
  config.fb_count     = 2;

  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_location = CAMERA_FB_IN_PSRAM;

  esp_err_t err = esp_camera_init(&config);

  if (err != ESP_OK) {

    Serial.printf(
      "Camera initialization failed: 0x%x\n",
      err
    );

    while (true) {
      delay(1000);
    }
  }

  Serial.println("Camera initialized.");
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
  Serial.println("DIGI-FPV ESP32 VTX");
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

  initCamera();

  Serial.print("Video port: ");
  Serial.println(UDP_PORT);

  Serial.print("Discovery port: ");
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
  if (!receiverConnected) {

    delay(5);
    return;
  }

  // Transmit video at maximum available speed
  transmitFrame();
}
