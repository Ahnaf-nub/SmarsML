#include <Arduino.h>

#include <Adafruit_NeoPixel.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

#define CAMERA_MODEL_ESP32S3_EYE

#include "esp_camera.h"
#include "camera_pins.h"

#include "esp_system.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "lidar_slam.h"
#include "lidar_config.h"

void ei_edge_impulse(camera_fb_t *fb);

constexpr uint8_t NEOPIXEL_PIN = 48;

constexpr uint8_t TFT_SCK = 2;
constexpr uint8_t TFT_MOSI = 42;
constexpr uint8_t TFT_RST = 1;
constexpr uint8_t TFT_DC = 45;
constexpr uint8_t TFT_CS = 0;

static constexpr int DISPLAY_W = 160;
static constexpr int DISPLAY_H = 80;

constexpr uint8_t RIGHT_SPEED_PIN = 40;   // PWM ENB
constexpr uint8_t RIGHT_IN1_PIN = 38;
constexpr uint8_t RIGHT_IN2_PIN = 39;
constexpr uint8_t LEFT_SPEED_PIN = 41;   // PWM ENA
constexpr uint8_t LEFT_IN1_PIN = 19;
constexpr uint8_t LEFT_IN2_PIN = 47;

constexpr uint8_t RIGHT_PWM_CHANNEL = 6;
constexpr uint8_t LEFT_PWM_CHANNEL = 7;
constexpr uint32_t PWM_FREQUENCY = 20000;
constexpr uint8_t PWM_RESOLUTION = 8; // 0-255

constexpr uint8_t DRIVE_SPEED = 185;
constexpr uint8_t TURN_FAST = 170;
constexpr uint8_t TURN_SLOW = 70;

constexpr int DANGER_DISTANCE_CM = 12;
constexpr uint32_t MIN_PERSON_SIZE = 32;
constexpr int16_t PERSON_X_DEADBAND = 12;

constexpr unsigned long ML_INFERENCE_INTERVAL_MS = 300;

constexpr int CAMERA_FB_GET_RETRIES = 8;
constexpr int CAMERA_FB_GET_RETRY_DELAY_MS = 20;

Adafruit_NeoPixel pixels(1, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);
Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_MOSI, TFT_SCK, TFT_RST);
static GFXcanvas16 *displayCanvas = nullptr;

static bool cameraReady = false;
static bool lidarReady = false;

// ML detection outputs (set in edge_impulse.cpp)
bool mlDetectedPerson = false;
uint32_t mlPersonSize = 0;
int16_t mlPersonXOffset = 0; // -100..100 (% of frame width)

static TaskHandle_t mlTaskHandle = nullptr;
static TaskHandle_t lidarTaskHandle = nullptr;
static TaskHandle_t controlTaskHandle = nullptr;
static volatile bool mlBusy = false;
static unsigned long lastMLInference = 0;
static unsigned long lastInferenceTimeMs = 0;
static unsigned long lastDisplayUpdateMs = 0;

enum DriveState {
  STATE_IDLE,
  STATE_FORWARD,
  STATE_LEFT,
  STATE_RIGHT,
  STATE_BLOCKED
};

static const char *stateToString(DriveState state) {
  switch (state) {
    case STATE_FORWARD: return "FORWARD";
    case STATE_LEFT: return "LEFT";
    case STATE_RIGHT: return "RIGHT";
    case STATE_BLOCKED: return "BLOCKED";
    case STATE_IDLE:
    default: return "IDLE";
  }
}

static void setStatusColor(uint8_t r, uint8_t g, uint8_t b) {
  pixels.setPixelColor(0, pixels.Color(r, g, b));
  pixels.show();
}

static void setMotor(int speed, uint8_t pwmChannel, uint8_t dirPinA, uint8_t dirPinB) {
  int clipped = constrain(speed, -255, 255);
  bool forward = clipped >= 0;
  uint8_t duty = static_cast<uint8_t>(abs(clipped));

  digitalWrite(dirPinA, forward ? HIGH : LOW);
  digitalWrite(dirPinB, forward ? LOW : HIGH);
  ledcWrite(pwmChannel, duty);
}

static void drive(int leftSpeed, int rightSpeed) {
  // Swap left/right motor outputs to match wiring.
  setMotor(leftSpeed, RIGHT_PWM_CHANNEL, RIGHT_IN1_PIN, RIGHT_IN2_PIN);
  setMotor(rightSpeed, LEFT_PWM_CHANNEL, LEFT_IN1_PIN, LEFT_IN2_PIN);
}

static camera_fb_t *cameraFbGetWithRetry(int tries, int delayMs) {
  for (int i = 0; i < tries; i++) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) return fb;
    if (delayMs > 0) delay(delayMs);
  }
  return nullptr;
}

static bool initCamera() {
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
  config.xclk_freq_hz = 10000000;
  config.frame_size = FRAMESIZE_QVGA;
  config.pixel_format = PIXFORMAT_RGB565;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.fb_count = 1;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s && s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1);
    s->set_brightness(s, 1);
    s->set_saturation(s, -2);
  }

  return true;
}

static int getFrontDistanceCm() {
  if (!lidarReady) return 999;
  LidarSteeringDecision d = lidarSlamGetDecision();
  if (d.valid && d.minFrontMm > 0) {
    return (int)(d.minFrontMm / 10);
  }
  LidarStatus ls{};
  if (lidarSlamGetStatus(&ls) && ls.lastGoodRangeMm > 0) {
    return (int)(ls.lastGoodRangeMm / 10);
  }
  return 999;
}

static DriveState decideState(int frontDistanceCm) {
  if (!mlDetectedPerson || mlPersonSize < MIN_PERSON_SIZE) {
    return STATE_IDLE;
  }
  if (frontDistanceCm <= DANGER_DISTANCE_CM) {
    return STATE_BLOCKED;
  }
  if (mlPersonXOffset < -PERSON_X_DEADBAND) {
    return STATE_LEFT;
  }
  if (mlPersonXOffset > PERSON_X_DEADBAND) {
    return STATE_RIGHT;
  }
  return STATE_FORWARD;
}

static void executeMotorControl(DriveState state) {
  switch (state) {
    case STATE_FORWARD:
      setStatusColor(0, 255, 0);
      drive(DRIVE_SPEED, DRIVE_SPEED);
      break;
    case STATE_LEFT:
      setStatusColor(0, 200, 255);
      drive(TURN_SLOW, TURN_FAST);
      break;
    case STATE_RIGHT:
      setStatusColor(0, 200, 255);
      drive(TURN_FAST, TURN_SLOW);
      break;
    case STATE_BLOCKED:
      setStatusColor(255, 0, 0);
      drive(0, 0);
      break;
    case STATE_IDLE:
    default:
      setStatusColor(0, 0, 50);
      drive(0, 0);
      break;
  }
}

static uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

static void drawOccupancyGrid(Adafruit_GFX &gfx, int x0, int y0, int w, int h) {
  if (w <= 2 || h <= 2) return;

  LidarOccupancyView occ{};
  if (!lidarSlamGetOccupancyView(&occ) || !occ.logOdds) {
    gfx.drawRect(x0, y0, w, h, rgb565(40, 40, 40));
    return;
  }

  const uint32_t now = millis();
  static uint32_t lastDrawMs = 0;
  if ((uint32_t)(now - lastDrawMs) < OCC_DRAW_PERIOD_MS) return;
  lastDrawMs = now;

  const uint16_t colBorder = rgb565(40, 40, 40);
  const uint16_t colFree = rgb565(30, 30, 30);
  const uint16_t colOcc = rgb565(0, 200, 0);
  const uint16_t colOccStrong = rgb565(0, 255, 0);
  const uint16_t colRobot = rgb565(0, 200, 255);

  gfx.fillRect(x0, y0, w, h, ST77XX_BLACK);
  gfx.drawRect(x0, y0, w, h, colBorder);

  const int cellPx = (OCC_CELL_PX > 0) ? (int)OCC_CELL_PX : min(w / occ.w, h / occ.h);
  if (cellPx <= 0) return;

  const int gridWpx = occ.w * cellPx;
  const int gridHpx = occ.h * cellPx;
  const int xStart = x0 + (w - gridWpx) / 2;
  const int yStart = y0 + (h - gridHpx);

  for (int cy = 0; cy < occ.h; cy++) {
    for (int cx = 0; cx < occ.w; cx++) {
      const int idx = cy * occ.w + cx;
      const int8_t v = occ.logOdds[idx];
      if (v == 0) continue;
      uint16_t c = (v > 0) ? colOcc : colFree;
      if (v > 20) c = colOccStrong;
      const int px = xStart + cx * cellPx;
      const int py = yStart + (occ.h - 1 - cy) * cellPx;
      gfx.fillRect(px, py, cellPx, cellPx, c);
    }
  }

  const int rx = xStart + occ.robotCx * cellPx + cellPx / 2;
  const int ry = yStart + (occ.h - 1 - occ.robotCy) * cellPx + cellPx / 2;
  gfx.fillCircle(rx, ry, 2, colRobot);
}

static void initDisplay() {
  tft.initR(INITR_MINI160x80);
  tft.setRotation(3);
  tft.invertDisplay(true);
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(0, 0);
  tft.print("Display ready");

  if (!displayCanvas) {
    displayCanvas = new GFXcanvas16(DISPLAY_W, DISPLAY_H);
    if (displayCanvas) {
      displayCanvas->fillScreen(ST77XX_BLACK);
    }
  }
}

static void updateDisplay(DriveState state, int frontDistanceCm) {
  const unsigned long now = millis();
  if (now - lastDisplayUpdateMs < 150) return;
  lastDisplayUpdateMs = now;

  static constexpr int HEADER_H = 18;
  Adafruit_GFX *gfx = displayCanvas ? static_cast<Adafruit_GFX *>(displayCanvas) : static_cast<Adafruit_GFX *>(&tft);

  gfx->fillScreen(ST77XX_BLACK);
  drawOccupancyGrid(*gfx, 0, HEADER_H, DISPLAY_W, DISPLAY_H - HEADER_H);

  gfx->fillRect(0, 0, DISPLAY_W, HEADER_H, ST77XX_BLACK);
  gfx->setCursor(0, 0);
  gfx->setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  gfx->printf("%s %dcm", stateToString(state), frontDistanceCm);

  gfx->setCursor(0, 9);
  if (mlDetectedPerson) {
    gfx->printf("P:%lu X:%d", (unsigned long)mlPersonSize, (int)mlPersonXOffset);
  } else {
    gfx->print("P:NONE");
  }

  if (displayCanvas) {
    tft.drawRGBBitmap(0, 0, displayCanvas->getBuffer(), DISPLAY_W, DISPLAY_H);
  }
}

static void mlInferenceTask(void *param) {
  (void)param;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    mlBusy = true;

    camera_fb_t *fb = cameraFbGetWithRetry(CAMERA_FB_GET_RETRIES, CAMERA_FB_GET_RETRY_DELAY_MS);
    if (fb) {
      unsigned long start = millis();
      ei_edge_impulse(fb);
      lastInferenceTimeMs = millis() - start;
      esp_camera_fb_return(fb);
    }

    mlBusy = false;
    vTaskDelay(1);
  }
}

static void lidarScanTask(void *param) {
  (void)param;
  for (;;) {
    if (lidarReady) {
      lidarSlamUpdate();
    }
    vTaskDelay(1);
  }
}

static void controlTask(void *param) {
  (void)param;
  const TickType_t period = pdMS_TO_TICKS(20);
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    const unsigned long now = millis();
    if (cameraReady && !mlBusy && (now - lastMLInference >= ML_INFERENCE_INTERVAL_MS)) {
      lastMLInference = now;
      if (mlTaskHandle) {
        xTaskNotifyGive(mlTaskHandle);
      }
    }

    const int frontDistanceCm = getFrontDistanceCm();
    const DriveState state = decideState(frontDistanceCm);
    executeMotorControl(state);
    updateDisplay(state, frontDistanceCm);

    vTaskDelayUntil(&lastWake, period);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("\n=== ESP32-S3 Bot (Scratch) ===");

  pixels.begin();
  setStatusColor(0, 0, 50);

  initDisplay();

  pinMode(RIGHT_IN1_PIN, OUTPUT);
  pinMode(RIGHT_IN2_PIN, OUTPUT);
  pinMode(LEFT_IN1_PIN, OUTPUT);
  pinMode(LEFT_IN2_PIN, OUTPUT);

  ledcSetup(RIGHT_PWM_CHANNEL, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcSetup(LEFT_PWM_CHANNEL, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcAttachPin(RIGHT_SPEED_PIN, RIGHT_PWM_CHANNEL);
  ledcAttachPin(LEFT_SPEED_PIN, LEFT_PWM_CHANNEL);

  drive(0, 0);

  lidarReady = lidarSlamInit();
  Serial.printf("Lidar: %s\n", lidarReady ? "OK" : "FAIL");

  cameraReady = initCamera();
  Serial.printf("Camera: %s\n", cameraReady ? "OK" : "FAIL");

  if (cameraReady && !mlTaskHandle) {
    xTaskCreatePinnedToCore(mlInferenceTask, "ml_infer", 65536, nullptr, 1, &mlTaskHandle, 1);
  }

  if (lidarReady && !lidarTaskHandle) {
    xTaskCreatePinnedToCore(lidarScanTask, "lidar_scan", 4096, nullptr, 2, &lidarTaskHandle, 0);
  }

  if (!controlTaskHandle) {
    xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, 1, &controlTaskHandle, 0);
  }
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}