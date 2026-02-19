#pragma once

#include <stdint.h>

struct LidarSteeringDecision {
  int8_t turnBias; // -1 right, 0 forward, +1 left
  uint16_t minLeftMm;
  uint16_t minFrontMm;
  uint16_t minRightMm;
  bool valid;
};

struct LidarStatus {
  uint16_t lastRangeMm;
  uint16_t lastGoodRangeMm;
  uint8_t failStreak;
  bool lastTimeout;
};

struct LidarOccupancyView {
  const int8_t *logOdds;
  int w;
  int h;
  uint16_t cellMm;
  int robotCx;
  int robotCy;
};

bool lidarSlamInit();
void lidarSlamUpdate();
LidarSteeringDecision lidarSlamGetDecision();
bool lidarSlamGetStatus(LidarStatus *out);
uint32_t lidarSlamGetSweepCount();
void lidarSlamLockAngle(int angleDeg);
void lidarSlamUnlockAngle();
bool lidarSlamGetOccupancyView(LidarOccupancyView *out);