#include "joystick.h"

#include "board.h"
#include "gantry.h"
#include "gantry_config.h"
#include "serial_console.h"

#define SAMPLE_TICKS (GANTRY_TICK_HZ / 1000u * JOYSTICK_SAMPLE_MS)
#define BUTTON_TICKS (GANTRY_TICK_HZ / 1000u * JOYSTICK_BUTTON_DEBOUNCE_MS)
#define MAX_RATE (JOYSTICK_MAX_MM_S * GANTRY_STEPS_PER_MM)

_Static_assert(JOYSTICK_DEAD_ZONE > 0 &&
               JOYSTICK_X_CENTER > JOYSTICK_DEAD_ZONE &&
               JOYSTICK_Y_CENTER > JOYSTICK_DEAD_ZONE &&
               JOYSTICK_X_CENTER < 1023 - JOYSTICK_DEAD_ZONE &&
               JOYSTICK_Y_CENTER < 1023 - JOYSTICK_DEAD_ZONE,
               "Joystick dead zone must fit on each side of center");
_Static_assert(JOYSTICK_SAMPLE_MS > 0 && JOYSTICK_SAMPLE_MS < JOYSTICK_TIMEOUT_MS,
               "Joystick must be sampled before its timeout");

static int16_t stick_rate(uint16_t adc, int16_t center, bool invert)
{
    int16_t offset = (int16_t)adc - center;
    bool positive = offset > 0;
    uint16_t magnitude = (uint16_t)(positive ? offset : -offset);
    if (magnitude <= JOYSTICK_DEAD_ZONE) {
        return 0;
    }
    uint16_t available = (uint16_t)(positive ? 1023 - center : center);
    uint32_t range = available - JOYSTICK_DEAD_ZONE;
    uint32_t scaled = (magnitude - JOYSTICK_DEAD_ZONE) * MAX_RATE;
    int16_t rate = (int16_t)((scaled + range - 1u) / range);
    return positive != invert ? rate : -rate;
}

void joystick_poll(void)
{
    static uint32_t last_sample;
    static uint32_t button_change;
    static bool last_pressed;
    /* Require a stable release before accepting a press, including at boot. */
    static bool stable_pressed = true;
    uint32_t now = gantry_ticks();
    if (now - last_sample < SAMPLE_TICKS) {
        return;
    }
    last_sample = now;

    BoardJoystick input = board_read_joystick();
    int16_t x = stick_rate(input.x, JOYSTICK_X_CENTER, JOYSTICK_INVERT_X);
    int16_t y = stick_rate(input.y, JOYSTICK_Y_CENTER, JOYSTICK_INVERT_Y);
    gantry_jog_input(x, y);

    if (input.button_pressed != last_pressed) {
        last_pressed = input.button_pressed;
        button_change = now;
    }
    if (last_pressed != stable_pressed && now - button_change >= BUTTON_TICKS) {
        stable_pressed = last_pressed;
        if (stable_pressed && x == 0 && y == 0) {
            /* Unhomed: the button homes the machine, as in standalone use.
             * Homed: report the press so the host can capture a position. */
            if (gantry_status().homed) {
                serial_console_report_button();
            } else {
                gantry_home(0);
            }
        }
    }
}

