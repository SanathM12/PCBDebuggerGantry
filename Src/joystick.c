#include "joystick.h"

#include "board.h"
#include "gantry.h"
#include "gantry_config.h"
#include "serial_console.h"

#define SAMPLE_TICKS (GANTRY_TICK_HZ / 1000u * JOYSTICK_SAMPLE_MS)
#define BUTTON_TICKS (GANTRY_TICK_HZ / 1000u * JOYSTICK_BUTTON_DEBOUNCE_MS)
#define MAX_RATE (JOYSTICK_MAX_MM_S * GANTRY_STEPS_PER_MM)

_Static_assert(JOYSTICK_SUPPLY_MV > 0 && JOYSTICK_SUPPLY_MV <= 5000UL,
               "Joystick supply must not exceed the 5 V ADC reference");
_Static_assert(JOYSTICK_DEAD_ZONE > 0 &&
               JOYSTICK_X_CENTER > JOYSTICK_DEAD_ZONE &&
               JOYSTICK_Y_CENTER > JOYSTICK_DEAD_ZONE &&
               JOYSTICK_X_CENTER < JOYSTICK_FULL_SCALE - JOYSTICK_DEAD_ZONE &&
               JOYSTICK_Y_CENTER < JOYSTICK_FULL_SCALE - JOYSTICK_DEAD_ZONE,
               "Joystick dead zone must fit on each side of center");
_Static_assert(JOYSTICK_SAMPLE_MS > 0 && JOYSTICK_SAMPLE_MS < JOYSTICK_TIMEOUT_MS,
               "Joystick must be sampled before its timeout");

/* Map an ADC reading to a signed jog rate in steps/s, with a dead zone around
 * the centre and full speed at full deflection. */
static int16_t stick_rate(uint16_t adc, int16_t center, bool invert)
{
    /* Readings above the joystick's supply (noise, or a 5 V stick) count as
     * full deflection rather than overshooting MAX_RATE. */
    if (adc > JOYSTICK_FULL_SCALE)
    {
        adc = JOYSTICK_FULL_SCALE;
    }
    int16_t offset = (int16_t)adc - center;
    bool positive = offset > 0;
    uint16_t magnitude = (uint16_t)(positive ? offset : -offset);
    if (magnitude <= JOYSTICK_DEAD_ZONE)
    {
        return 0;
    }
    uint16_t available = (uint16_t)(positive ? (int16_t)JOYSTICK_FULL_SCALE - center : center);
    uint32_t range = available - JOYSTICK_DEAD_ZONE;
    uint32_t scaled = (magnitude - JOYSTICK_DEAD_ZONE) * MAX_RATE;
    int16_t rate = (int16_t)((scaled + range - 1u) / range); /* Round up. */
    return positive != invert ? rate : -rate;
}

/* A debounced press with the stick centred homes an unhomed machine, or
 * reports the position to the host once homed. */
static void handle_button(bool pressed, bool centered, uint32_t now)
{
    static uint32_t last_change;
    static bool last_pressed;
    /* Require a stable release before accepting a press, including at boot. */
    static bool stable_pressed = true;

    if (pressed != last_pressed)
    {
        last_pressed = pressed;
        last_change = now;
    }
    if (last_pressed == stable_pressed || now - last_change < BUTTON_TICKS)
    {
        return;
    }
    stable_pressed = last_pressed;
    if (!stable_pressed || !centered)
    {
        return;
    }
    if (gantry_status().homed)
    {
        serial_console_report_button();
    }
    else
    {
        gantry_home(0);
    }
}

void joystick_poll(void)
{
    static uint32_t last_sample;
    uint32_t now = gantry_ticks();
    if (now - last_sample < SAMPLE_TICKS)
    {
        return;
    }
    last_sample = now;

    BoardJoystick input = board_read_joystick();
    int16_t x = stick_rate(input.x, JOYSTICK_X_CENTER, JOYSTICK_INVERT_X);
    int16_t y = stick_rate(input.y, JOYSTICK_Y_CENTER, JOYSTICK_INVERT_Y);
    gantry_jog_input(x, y);
    handle_button(input.button_pressed, x == 0 && y == 0, now);
}
