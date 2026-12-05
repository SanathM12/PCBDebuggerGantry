#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stdint.h>

enum { AXIS_X = 1u, AXIS_Y = 2u };

void board_init(void);
uint8_t board_irq_lock(void);
void board_irq_restore(uint8_t state);
uint8_t board_active_limits(void);
void board_enable_motors(bool enable);
void board_set_directions(uint8_t positive_axes);
void board_set_steps(uint8_t active_axes);
/* Start one servo pulse on D11. Call every servo frame from the tick ISR. */
void board_servo_pulse(uint16_t pulse_us);

typedef struct {
    uint16_t x;
    uint16_t y;
    bool button_pressed;
} BoardJoystick;

BoardJoystick board_read_joystick(void);
bool board_serial_read(uint8_t *byte);
bool board_serial_rx_lost(void);
void board_serial_write(const char *text);

#endif

