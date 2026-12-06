#ifndef GANTRY_H
#define GANTRY_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    GANTRY_OK, GANTRY_BUSY, GANTRY_NOT_HOMED, GANTRY_RANGE,
    GANTRY_FEED, GANTRY_LIMIT, GANTRY_SWITCH_NOT_FOUND,
    GANTRY_SWITCH_NOT_RELEASED, GANTRY_TIMEOUT, GANTRY_STOPPED,
    GANTRY_TEST_LIMIT_STATE, GANTRY_PROBE_DOWN,
} GantryResult;

typedef enum {
    GANTRY_IDLE, GANTRY_CLEAR, GANTRY_SEEK, GANTRY_BACKOFF,
    GANTRY_LOCATE, GANTRY_PULLOFF, GANTRY_MOVE, GANTRY_JOG, GANTRY_TEST,
    GANTRY_PROBE,
} GantryPhase;

typedef struct {
    GantryPhase phase;
    uint8_t home_axis;
    uint8_t limits;
    bool homed;
    bool probe_down;
    int32_t x_steps;
    int32_t y_steps;
} GantryStatus;

typedef struct {
    uint32_t id;
    GantryResult result;
    GantryStatus status;
    uint8_t test_axis;
    int16_t test_steps;
} GantryEvent;

GantryResult gantry_home(uint32_t id);
GantryResult gantry_move(uint32_t id, uint32_t x_um, uint32_t y_um, uint32_t feed_um_s);
GantryResult gantry_test_move(uint8_t axis, uint32_t distance_um, bool negative,
                             uint32_t feed_um_s);
/* Raise or lower the probe servo. Lowering requires a homed, idle gantry. */
GantryResult gantry_probe(uint32_t id, bool down);
/* M280: hold the servo at pulse_us to find the up/down values. Blocks XY motion
 * until the probe is raised with gantry_probe(id, false). */
GantryResult gantry_servo_test(uint16_t pulse_us);
void gantry_stop(void);
uint32_t gantry_ticks(void);
void gantry_jog_input(int16_t x_rate, int16_t y_rate);
GantryStatus gantry_status(void);
bool gantry_take_event(GantryEvent *event);
void gantry_tick(void);
const char *gantry_result_name(GantryResult result);
const char *gantry_phase_name(GantryPhase phase);

#endif

