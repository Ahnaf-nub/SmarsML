#include "lidar_slam.h"

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include <VL53L0X.h>
#include <ESP32Servo.h>

#include "lidar_config.h"

namespace {

VL53L0X tof;
Servo scanServo;

static int8_t occLogOdds[OCC_GRID_W * OCC_GRID_H];

static bool lastTofTimeout = false;
static uint16_t lastTofMm = 0;
static uint16_t lastGoodTofMm = 0;
static uint8_t tofFailStreak = 0;
static uint32_t tofLastRecoverMs = 0;
static bool tofContinuous = false;

static int scanAngleDeg = SCAN_MIN_DEG;
static int scanDir = +1;
static uint32_t nextScanAtMs = 0;
static bool waitingForSettle = false;
static uint32_t settleUntilMs = 0;
static int lastServoCmdDeg = 0;
static uint32_t sweepCount = 0;

static bool gLockAngle = false;
static int gLockAngleDeg = 90;

static uint16_t minLeftMm = 0xFFFF;
static uint16_t minFrontMm = 0xFFFF;
static uint16_t minRightMm = 0xFFFF;

static LidarSteeringDecision decision{0, 0, 0, 0, false};

static inline int clampInt8(int v) {
  if (v < -127) return -127;
  if (v > 127) return 127;
  return v;
}

static inline int occIndex(int cx, int cy) {
  return cy * OCC_GRID_W + cx;
}

static inline void occReset() {
  for (int i = 0; i < (OCC_GRID_W * OCC_GRID_H); i++) {
    occLogOdds[i] = 0;
  }
}

static inline void occDecayPerSweep() {
#if OCC_LO_DECAY_PER_SWEEP
  for (int i = 0; i < (OCC_GRID_W * OCC_GRID_H); i++) {
    const int v = occLogOdds[i];
    if (v > 0) {
      occLogOdds[i] = (int8_t)max(0, v - (int)OCC_LO_DECAY_PER_SWEEP);
    } else if (v < 0) {
      occLogOdds[i] = (int8_t)min(0, v + (int)OCC_LO_DECAY_PER_SWEEP);
    }
  }
#endif
}

static bool occWorldToCell(int xMm, int yMm, int *outCx, int *outCy) {
  const int halfWmm = (OCC_GRID_W * OCC_CELL_MM) / 2;
  if (yMm < 0) return false;
  if (yMm >= (OCC_GRID_H * OCC_CELL_MM)) return false;
  if (xMm < -halfWmm) return false;
  if (xMm >= halfWmm) return false;

  const int cx = (xMm + halfWmm) / OCC_CELL_MM;
  const int cy = (yMm) / OCC_CELL_MM;
  if (cx < 0 || cx >= OCC_GRID_W) return false;
  if (cy < 0 || cy >= OCC_GRID_H) return false;
  *outCx = cx;
  *outCy = cy;
  return true;
}

static inline void occUpdateCellFree(int cx, int cy) {
  const int idx = occIndex(cx, cy);
  occLogOdds[idx] = (int8_t)clampInt8((int)occLogOdds[idx] - (int)OCC_LO_FREE);
}

static inline void occUpdateCellOcc(int cx, int cy) {
  const int idx = occIndex(cx, cy);
  occLogOdds[idx] = (int8_t)clampInt8((int)occLogOdds[idx] + (int)OCC_LO_OCC);
}

static void occRaytraceUpdate(int angleDeg, uint16_t mm) {
  if (mm == 0) return;
  if (mm < OCC_MIN_VALID_MM) return;

  const uint16_t clipped = (mm > MAX_DISTANCE_MM) ? MAX_DISTANCE_MM : mm;

  const int fwd = (SERVO_MIN_DEG + SERVO_MAX_DEG) / 2;
  const float bearingDeg = (float)(fwd - angleDeg);
  const float theta = radians(bearingDeg);
  const float c = cosf(theta);
  const float s = sinf(theta);

  const int xMm = (int)(s * (float)clipped);
  const int yMm = (int)(c * (float)clipped);

  int endCx = 0, endCy = 0;
  if (!occWorldToCell(xMm, yMm, &endCx, &endCy)) {
    return;
  }

  const int startCx = OCC_GRID_W / 2;
  const int startCy = 0;

  int x0 = startCx;
  int y0 = startCy;
  const int x1 = endCx;
  const int y1 = endCy;

  const int dx = abs(x1 - x0);
  const int sx = (x0 < x1) ? 1 : -1;
  const int dy = -abs(y1 - y0);
  const int sy = (y0 < y1) ? 1 : -1;
  int err = dx + dy;

  while (true) {
    if (x0 < 0 || x0 >= OCC_GRID_W || y0 < 0 || y0 >= OCC_GRID_H) {
      break;
    }
    if (!(x0 == x1 && y0 == y1)) {
      occUpdateCellFree(x0, y0);
    }
    if (x0 == x1 && y0 == y1) {
      break;
    }
    const int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      x0 += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y0 += sy;
    }
  }

  occUpdateCellOcc(x1, y1);
}

static void resetSweepMins() {
  minLeftMm = 0xFFFF;
  minFrontMm = 0xFFFF;
  minRightMm = 0xFFFF;
}

static uint16_t readTofMm() {
  uint16_t mm = 0;
  if (tofContinuous) {
    mm = tof.readRangeContinuousMillimeters();
  } else {
    mm = tof.readRangeSingleMillimeters();
  }
  lastTofTimeout = tof.timeoutOccurred();
  if (lastTofTimeout) return 0;
  return mm;
}

static uint16_t readTofMmMedian(uint8_t reads) {
  if (reads <= 1) return readTofMm();
  uint16_t buf[5];
  uint8_t n = reads > 5 ? 5 : reads;
  bool anyTimeout = false;
  for (uint8_t i = 0; i < n; i++) {
    buf[i] = readTofMm();
    if (lastTofTimeout) anyTimeout = true;
    delay(1);
  }
  lastTofTimeout = anyTimeout;
  for (uint8_t i = 0; i < n; i++) {
    for (uint8_t j = i + 1; j < n; j++) {
      if (buf[j] < buf[i]) {
        uint16_t t = buf[i];
        buf[i] = buf[j];
        buf[j] = t;
      }
    }
  }
  return buf[n / 2];
}

static bool tofRecover() {
  const uint32_t now = millis();
  if ((uint32_t)(now - tofLastRecoverMs) < 2000) return false;
  tofLastRecoverMs = now;
  if (!tof.init()) {
    return false;
  }
  tof.setTimeout(50);
  tof.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
  tof.startContinuous(0);
  tofContinuous = true;
  return true;
}

static void updateDecision() {
  const uint16_t left = (minLeftMm == 0xFFFF) ? 0 : minLeftMm;
  const uint16_t front = (minFrontMm == 0xFFFF) ? 0 : minFrontMm;
  const uint16_t right = (minRightMm == 0xFFFF) ? 0 : minRightMm;

  decision.minLeftMm = left;
  decision.minFrontMm = front;
  decision.minRightMm = right;
  decision.valid = (left > 0 || front > 0 || right > 0);

  if (!decision.valid) {
    decision.turnBias = 0;
    return;
  }

  const uint16_t frontClearMm = 450;
  if (front >= frontClearMm) {
    decision.turnBias = 0;
    return;
  }
  if (left == 0 && right == 0) {
    decision.turnBias = 0;
    return;
  }
  if (left == 0) {
    decision.turnBias = -1;
    return;
  }
  if (right == 0) {
    decision.turnBias = 1;
    return;
  }
  decision.turnBias = (left >= right) ? 1 : -1;
}

} // namespace

bool lidarSlamInit() {
#if defined(I2C_SDA_PIN) && defined(I2C_SCL_PIN)
  if ((int)I2C_SDA_PIN >= 0 && (int)I2C_SCL_PIN >= 0) {
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  } else {
    Wire.begin();
  }
#else
  Wire.begin();
#endif
  Wire.setClock(I2C_CLOCK_HZ);

  tof.setTimeout(50);
  if (!tof.init()) {
    return false;
  }
  tof.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
  tof.startContinuous(0);
  tofContinuous = true;

  scanServo.setPeriodHertz(50);
  scanServo.attach(SERVO_PIN, 500, 2400);

  scanAngleDeg = constrain(SCAN_MIN_DEG, SERVO_MIN_DEG, SERVO_MAX_DEG);
  scanDir = +1;
  scanServo.write(scanAngleDeg);
  lastServoCmdDeg = scanAngleDeg;

  nextScanAtMs = millis() + 20;
  waitingForSettle = false;
  settleUntilMs = 0;
  sweepCount = 0;
  resetSweepMins();
  occReset();

  return true;
}

void lidarSlamUpdate() {
  const uint32_t now = millis();
  if (now < nextScanAtMs) return;

  const int scanMin = max((int)SERVO_MIN_DEG, (int)SCAN_MIN_DEG);
  const int scanMax = min((int)SERVO_MAX_DEG, (int)SCAN_MAX_DEG);
  const int fwdCenterDeg = (SERVO_MIN_DEG + SERVO_MAX_DEG) / 2;

  if (gLockAngle) {
    scanAngleDeg = constrain(gLockAngleDeg, scanMin, scanMax);
  }

  if (!waitingForSettle) {
    scanServo.write(scanAngleDeg);
    const int delta = abs(scanAngleDeg - lastServoCmdDeg);
    lastServoCmdDeg = scanAngleDeg;
    settleUntilMs = now + (uint32_t)SERVO_BASE_SETTLE_MS + (uint32_t)(delta * SERVO_MS_PER_DEG);
    waitingForSettle = true;
    return;
  }

  if (now < settleUntilMs) {
    return;
  }
  waitingForSettle = false;

  uint16_t mm = readTofMmMedian(READS_PER_POINT);
  lastTofMm = mm;
  if (mm > 0) lastGoodTofMm = mm;

  if (lastTofTimeout) {
    if (++tofFailStreak >= 5) {
      tofFailStreak = 0;
      tofRecover();
    }
  } else {
    tofFailStreak = 0;
  }

  nextScanAtMs = now + (uint32_t)SCAN_DELAY_MS;

  occRaytraceUpdate(scanAngleDeg, mm);

  if (mm > 0 && mm <= MAX_DISTANCE_MM) {
    const int bearing = fwdCenterDeg - scanAngleDeg;
    if (bearing >= 20 && bearing <= 70) {
      if (mm < minLeftMm) minLeftMm = mm;
    } else if (bearing > -20 && bearing < 20) {
      if (mm < minFrontMm) minFrontMm = mm;
    } else if (bearing >= -70 && bearing <= -20) {
      if (mm < minRightMm) minRightMm = mm;
    }
  }

  updateDecision();

  if (gLockAngle) {
    return;
  }

  scanAngleDeg += scanDir * SCAN_STEP_DEG;
  const bool hitEnd = (scanAngleDeg >= scanMax) || (scanAngleDeg <= scanMin);
  if (hitEnd) {
    if (scanAngleDeg >= scanMax) scanAngleDeg = scanMax;
    if (scanAngleDeg <= scanMin) scanAngleDeg = scanMin;
    scanDir = -scanDir;

    static bool wasAtMax = false;
    if (scanAngleDeg == scanMax) {
      wasAtMax = true;
    } else if (scanAngleDeg == scanMin && wasAtMax) {
      wasAtMax = false;
      sweepCount++;
      resetSweepMins();
      occDecayPerSweep();
    }
  }
}

LidarSteeringDecision lidarSlamGetDecision() {
  return decision;
}

bool lidarSlamGetStatus(LidarStatus *out) {
  if (!out) return false;
  out->lastRangeMm = lastTofMm;
  out->lastGoodRangeMm = lastGoodTofMm;
  out->failStreak = tofFailStreak;
  out->lastTimeout = lastTofTimeout;
  return true;
}

uint32_t lidarSlamGetSweepCount() {
  return sweepCount;
}

void lidarSlamLockAngle(int angleDeg) {
  gLockAngle = true;
  gLockAngleDeg = angleDeg;
}

void lidarSlamUnlockAngle() {
  gLockAngle = false;
}

bool lidarSlamGetOccupancyView(LidarOccupancyView *out) {
  if (!out) return false;
  out->logOdds = occLogOdds;
  out->w = OCC_GRID_W;
  out->h = OCC_GRID_H;
  out->cellMm = OCC_CELL_MM;
  out->robotCx = OCC_GRID_W / 2;
  out->robotCy = 0;
  return true;
}