#ifndef MOTION_PLANNER_H
#define MOTION_PLANNER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t distance[2];
    uint16_t error[2];
    uint16_t total;
    uint16_t remaining;
    uint32_t rate_q8;
    uint32_t target_rate_q8;
    uint32_t start_rate_q8;
    uint32_t phase_q8;
    uint16_t accel_q8_per_ms;
    uint8_t ticks_to_ramp;
    uint8_t positive_axes;
    bool braking;
} MotionPlan;

/* Positions are in steps, feed in micrometers per second. */
bool motion_plan_init(MotionPlan *plan, int32_t dx, int32_t dy, uint32_t feed_um_s);
uint8_t motion_plan_tick(MotionPlan *plan);

#endif

