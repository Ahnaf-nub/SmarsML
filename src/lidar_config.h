#pragma once

#ifndef I2C_SDA_PIN
#define I2C_SDA_PIN 20
#endif

#ifndef I2C_SCL_PIN
#define I2C_SCL_PIN 21
#endif

#ifndef SERVO_PIN
#define SERVO_PIN 14
#endif

#ifndef SERVO_MIN_DEG
#define SERVO_MIN_DEG 10
#endif

#ifndef SERVO_MAX_DEG
#define SERVO_MAX_DEG 170
#endif

#ifndef SCAN_MIN_DEG
#define SCAN_MIN_DEG 10
#endif

#ifndef SCAN_MAX_DEG
#define SCAN_MAX_DEG 170
#endif

#ifndef SCAN_STEP_DEG
#define SCAN_STEP_DEG 8
#endif

#ifndef SCAN_DELAY_MS
#define SCAN_DELAY_MS 1
#endif

#ifndef SERVO_BASE_SETTLE_MS
#define SERVO_BASE_SETTLE_MS 2
#endif

#ifndef SERVO_MS_PER_DEG
#define SERVO_MS_PER_DEG 1
#endif

#ifndef READS_PER_POINT
#define READS_PER_POINT 1
#endif

#ifndef I2C_CLOCK_HZ
#define I2C_CLOCK_HZ 400000
#endif

#ifndef TOF_TIMING_BUDGET_US
#define TOF_TIMING_BUDGET_US 20000
#endif

#ifndef MAX_DISTANCE_MM
#define MAX_DISTANCE_MM 2000
#endif

// ---------------------------------------------------------------------------
// Occupancy grid settings
// ---------------------------------------------------------------------------

#ifndef OCC_CELL_MM
#define OCC_CELL_MM 80
#endif

#ifndef OCC_GRID_W
#define OCC_GRID_W 53
#endif

#ifndef OCC_GRID_H
#define OCC_GRID_H 22
#endif

#ifndef OCC_LO_FREE
#define OCC_LO_FREE 4
#endif

#ifndef OCC_LO_OCC
#define OCC_LO_OCC 12
#endif

#ifndef OCC_LO_DECAY_PER_SWEEP
#define OCC_LO_DECAY_PER_SWEEP 0
#endif

#ifndef OCC_MIN_VALID_MM
#define OCC_MIN_VALID_MM 60
#endif

#ifndef OCC_CELL_PX
#define OCC_CELL_PX 0
#endif

#ifndef OCC_DRAW_PERIOD_MS
#define OCC_DRAW_PERIOD_MS 60
#endif