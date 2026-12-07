#ifndef GANTRY_CONFIG_H
#define GANTRY_CONFIG_H

/* Example: 200 full steps/rev, GT2 belt, 20-tooth pulley, 40 mm/rev. */
#define GANTRY_FULL_STEPS_PER_MM 5u
#define GANTRY_MICROSTEPS 8u  /* A4988: M0 and M1 fitted, M2 empty on X and Y. */
#define GANTRY_STEPS_PER_MM (GANTRY_FULL_STEPS_PER_MM * GANTRY_MICROSTEPS)
#define GANTRY_X_TRAVEL_MM 230UL
#define GANTRY_Y_TRAVEL_MM 255UL
#define GANTRY_X_HOME_DIR_HIGH 1
#define GANTRY_Y_HOME_DIR_HIGH 0

/* Home switch wiring, between each input and ground:
 * 0 = normally closed (C to NC). A broken wire reads as triggered (fail-safe).
 * 1 = normally open (C to NO). A broken wire reads as released: check STATUS
 *     by pressing each switch before homing. */
#define GANTRY_LIMIT_NORMALLY_OPEN 1

#define GANTRY_TICK_HZ 4000u
#define GANTRY_MIN_FEED_UM_S 1000u
#define GANTRY_DEFAULT_FEED_UM_S 5000u
#define GANTRY_MAX_FEED_UM_S 25000u  /* 25 mm/s = F1500. The 4 kHz tick allows 50 mm/s,
                                          but step timing gets uneven above ~25-30. */

#define GANTRY_TEST_MAX_UM 20000UL
#define GANTRY_TEST_DEFAULT_FEED_UM_S 10000UL
#define GANTRY_TEST_MAX_FEED_UM_S 25000UL

/* Shared ramp for TEST and MOVE. Speeds are expressed along the move path.
 * Acceleration is kept gentle for accuracy: skipped steps happen mostly while
 * speeding up or braking, not at constant speed. 100 mm/s^2 reaches F1500 in
 * 0.25 s (3 mm), adding about 0.13 s per move compared with 200 mm/s^2. */
#define GANTRY_RAMP_START_FEED_UM_S 1000UL
#define GANTRY_RAMP_ACCEL_MM_S2 100UL

/* Physical rail length per axis. The carriage can never be farther than this
 * from its home switch, so homing seeks this far and works from any position. */
#define GANTRY_X_RAIL_MM 300UL
#define GANTRY_Y_RAIL_MM 350UL

/* Scale the homing speeds (mm/s) and distances (mm) with the jumper setting. */
#define GANTRY_SEEK_MM_S 20UL
#define GANTRY_SEEK_RATE (GANTRY_SEEK_MM_S * GANTRY_STEPS_PER_MM)
#define GANTRY_BACKOFF_RATE (10u * GANTRY_STEPS_PER_MM)
#define GANTRY_LOCATE_RATE (4u * GANTRY_STEPS_PER_MM)
#define GANTRY_X_SEEK_STEPS (GANTRY_X_RAIL_MM * GANTRY_STEPS_PER_MM)
#define GANTRY_Y_SEEK_STEPS (GANTRY_Y_RAIL_MM * GANTRY_STEPS_PER_MM)
#define GANTRY_BACKOFF_STEPS (4u * GANTRY_STEPS_PER_MM)
#define GANTRY_LOCATE_STEPS (6u * GANTRY_STEPS_PER_MM)
#define GANTRY_PULLOFF_STEPS (2u * GANTRY_STEPS_PER_MM)
#define GANTRY_DEBOUNCE_MS 5u
/* Per-phase limit: a full-rail seek at seek speed (17.5 s for 350 mm), plus 2 s. */
#define GANTRY_LONGEST_RAIL_MM (GANTRY_X_RAIL_MM > GANTRY_Y_RAIL_MM ? \
                                GANTRY_X_RAIL_MM : GANTRY_Y_RAIL_MM)
#define GANTRY_HOME_TIMEOUT_MS (GANTRY_LONGEST_RAIL_MM * 1000UL / GANTRY_SEEK_MM_S + 2000UL)

/* Joystick inputs are 10-bit ADC counts. The ADC stays referenced to the Uno's
 * 5 V rail (AVCC), so a joystick powered from 3.3 V only reaches
 * 1023 * 3300 / 5000 = 675 counts at full deflection and rests near 337.
 * Set JOYSTICK_SUPPLY_MV to 5000 if the joystick is moved to 5 V. */
#define JOYSTICK_SUPPLY_MV 3300UL
#define JOYSTICK_FULL_SCALE ((uint16_t)(1023UL * JOYSTICK_SUPPLY_MV / 5000UL))
#define JOYSTICK_X_CENTER ((int16_t)(JOYSTICK_FULL_SCALE / 2u))
#define JOYSTICK_Y_CENTER ((int16_t)(JOYSTICK_FULL_SCALE / 2u))
#define JOYSTICK_DEAD_ZONE 50
#define JOYSTICK_INVERT_X 0
#define JOYSTICK_INVERT_Y 1
#define JOYSTICK_MAX_MM_S 8UL       /* Per-axis speed at full deflection. */
#define JOYSTICK_SAMPLE_MS 20u
#define JOYSTICK_TIMEOUT_MS 100u
#define JOYSTICK_BUTTON_DEBOUNCE_MS 40u

/* Probe servo on D11 (OC2A). On CNC Shield V3 this is the Z limit header.
 * Calibrate both pulse widths with no board under the probe. Range 0-4080 us. */
#define GANTRY_PROBE_UP_US 2500u
#define GANTRY_PROBE_DOWN_US 1750u
#define GANTRY_PROBE_SETTLE_MS 500u  /* Servo travel time before reporting done. */
#define GANTRY_SERVO_FRAME_MS 20u
#define GANTRY_SERVO_TEST_MIN_US 500u   /* M280 S range for tuning */
#define GANTRY_SERVO_TEST_MAX_US 2500u

/* Feed used by G0/G1 until a command sets F (F is modal), in mm/min. */
#define GCODE_DEFAULT_FEED_MM_MIN 1500u

#endif

