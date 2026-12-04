#define ARUCO_DB ARUCO_DB_4X4_1000
#define ARUCO_DB_SIZE 250
#include <ArucoLite.h>
#include "esp_camera.h"
#include "FS.h"
#include "SD.h"
#include "SPI.h"

// Brochage XIAO ESP32S3 Sense
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     10
#define SIOD_GPIO_NUM     40
#define SIOC_GPIO_NUM     39
#define Y9_GPIO_NUM       48
#define Y8_GPIO_NUM       11
#define Y7_GPIO_NUM       12
#define Y6_GPIO_NUM       14
#define Y5_GPIO_NUM       16
#define Y4_GPIO_NUM       18
#define Y3_GPIO_NUM       17
#define Y2_GPIO_NUM       15
#define VSYNC_GPIO_NUM    38
#define HREF_GPIO_NUM     47
#define PCLK_GPIO_NUM     13

#define SD_CS_PIN         21

#define W 320
#define H 240

#define DEBUG_SAVE_PERIOD_MS 6000

typedef ArucoLite<W, H, 16, false> MyAruco_t;
static MyAruco_t Aruco;

bool sd_ok = false;


// ---------- Setup ----------

void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);

  if (!psramFound()) {
    Serial.println("PSRAM non détectée : active 'OPI PSRAM' dans Outils");
    while (true) delay(1000);
  }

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
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_GRAYSCALE;
  config.frame_size   = FRAMESIZE_QVGA;
  config.fb_count     = 2;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&config);
  sensor_t *s = esp_camera_sensor_get();
  s->set_hmirror(s, 1); 
  if (err != ESP_OK) {
    Serial.printf("Erreur init caméra : 0x%x\n", err);
    while (true) delay(1000);
  }
  Serial.println("Caméra OK");

  // Carte SD : non bloquant, la détection marche même sans carte
  if (!SD.begin(SD_CS_PIN)) {
    Serial.println("Carte SD absente ou erreur de montage : pas de sauvegarde debug");
  } else if (SD.cardType() == CARD_NONE) {
    Serial.println("Aucune carte SD insérée : pas de sauvegarde debug");
  } else {
    sd_ok = true;
    Serial.println("Carte SD OK");
  }
}

// ---------- Loop ----------

void loop() {
  unsigned long t0 = micros();

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) { Serial.println("Capture ratée"); delay(100); return; }

  if (fb->format != PIXFORMAT_GRAYSCALE || fb->width != W || fb->height != H) {
    Serial.printf("Mauvais format: %dx%d fmt=%d\n", fb->width, fb->height, fb->format);
    esp_camera_fb_return(fb);
    delay(500);
    return;
  }

  MyAruco_t::Frame *f = reinterpret_cast<MyAruco_t::Frame *>(fb->buf);
  Aruco.process(*f);
  unsigned long t_detect = micros() - t0;


  esp_camera_fb_return(fb);
  Serial.printf("found %d arucos en %.1f ms\n", Aruco.arucos_found, t_detect / 1000.0);

  for (int i = 0; i < Aruco.arucos_found; i++) {
    aruco_t &a = Aruco.result[i];
    Serial.printf("id %d : ", a.aruco_idx);
    for (int p = 0; p < 4; p++)
      Serial.printf("(%g, %g) ", a.pt[p].x, a.pt[p].y);
    Serial.println();
  }
}