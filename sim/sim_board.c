/*
 * Native simulator for the gantry firmware.
 *
 * Builds the real gantry, motion planner, serial console and joystick code for
 * the host computer and replaces board.c with this file. The simulator opens a
 * pseudo-terminal and prints its path, so host tools can connect to it like an
 * Uno on /dev/ttyACM0:
 *
 *     make sim && ./build/gantry-sim
 *     SIM PORT /dev/pts/7
 *
 * Lines starting with '!' are handled by the simulator and never reach the
 * firmware:
 *
 *     !J <x_adc> <y_adc>   hold the joystick at these 10-bit ADC readings (centre 337, max 675 for 3.3 V)
 *     !B                   press and release the joystick button
 *     !Q                   quit
 *
 * Each axis has a home switch that closes at or below simulated position 0 and
 * starts SIM_START_MM away from it. Servo pulses are logged to stderr.
 */
#define _DEFAULT_SOURCE
#define _XOPEN_SOURCE 600
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "board.h"
#include "gantry.h"
#include "gantry_config.h"
#include "joystick.h"
#include "serial_console.h"

#define SIM_START_MM 10
#define RX_CAPACITY 256u
#define BUTTON_HOLD_TICKS (GANTRY_TICK_HZ / 1000u * 100u)

static int master_fd = -1;
static uint8_t directions;
static int32_t position[2] = {SIM_START_MM * GANTRY_STEPS_PER_MM,
                              SIM_START_MM * GANTRY_STEPS_PER_MM};
static uint16_t joystick_adc[2] = {JOYSTICK_X_CENTER, JOYSTICK_Y_CENTER};
static uint32_t button_release_tick;
static bool button_down;
static uint16_t servo_us;

static uint8_t rx[RX_CAPACITY];
static unsigned rx_head, rx_tail;
static char control[64];
static size_t control_used;
static bool in_control, line_start = true, quit;

void board_init(void) {}
uint8_t board_irq_lock(void) { return 0; }
void board_irq_restore(uint8_t state) { (void)state; }
void board_enable_motors(bool enable) { (void)enable; }
void board_set_directions(uint8_t positive_axes) { directions = positive_axes; }

void board_set_steps(uint8_t active_axes)
{
    for (unsigned axis = 0; axis < 2u; ++axis)
    {
        uint8_t mask = axis == 0u ? AXIS_X : AXIS_Y;
        if (active_axes & mask)
        {
            position[axis] += (directions & mask) ? 1 : -1;
        }
    }
}

void board_servo_pulse(uint16_t pulse_us)
{
    if (pulse_us != servo_us)
    {
        servo_us = pulse_us;
        fprintf(stderr, "SIM servo %u us (%s)\n", pulse_us,
                pulse_us == GANTRY_PROBE_DOWN_US ? "down"
                : pulse_us == GANTRY_PROBE_UP_US ? "up" : "M280 test");
    }
}

uint8_t board_active_limits(void)
{
    return (position[0] <= 0 ? AXIS_X : 0u) | (position[1] <= 0 ? AXIS_Y : 0u);
}

BoardJoystick board_read_joystick(void)
{
    if (button_down && gantry_ticks() - button_release_tick < 0x80000000u)
    {
        button_down = false;
    }
    return (BoardJoystick){joystick_adc[0], joystick_adc[1], button_down};
}

static void handle_control(const char *line)
{
    unsigned x, y;
    if (sscanf(line, "!J %u %u", &x, &y) == 2 && x <= 1023u && y <= 1023u)
    {
        joystick_adc[0] = (uint16_t)x;
        joystick_adc[1] = (uint16_t)y;
    }
    else if (strcmp(line, "!B") == 0)
    {
        button_down = true;
        button_release_tick = gantry_ticks() + BUTTON_HOLD_TICKS;
    }
    else if (strcmp(line, "!Q") == 0)
    {
        quit = true;
    }
    else
    {
        fprintf(stderr, "SIM unknown control line: %s\n", line);
    }
}

static void pump_input(void)
{
    uint8_t chunk[64];
    ssize_t count = read(master_fd, chunk, sizeof chunk);
    for (ssize_t i = 0; i < count; ++i)
    {
        uint8_t byte = chunk[i];
        if (line_start && byte == '!')
        {
            in_control = true;
            control_used = 0;
        }
        line_start = byte == '\r' || byte == '\n';
        if (in_control)
        {
            if (line_start)
            {
                control[control_used] = '\0';
                in_control = false;
                handle_control(control);
            }
            else if (control_used < sizeof control - 1u)
            {
                control[control_used++] = (char)byte;
            }
            continue;
        }
        unsigned next = (rx_head + 1u) % RX_CAPACITY;
        if (next != rx_tail)
        {
            rx[rx_head] = byte;
            rx_head = next;
        }
    }
}

bool board_serial_read(uint8_t *byte)
{
    if (rx_tail == rx_head)
    {
        return false;
    }
    *byte = rx[rx_tail];
    rx_tail = (rx_tail + 1u) % RX_CAPACITY;
    return true;
}

bool board_serial_rx_lost(void) { return false; }

void board_serial_write(const char *text)
{
    size_t length = strlen(text);
    while (length > 0u)
    {
        ssize_t written = write(master_fd, text, length);
        if (written < 0)
        {
            if (errno == EAGAIN || errno == EIO)
            {
                return; /* No reader attached; drop output like an unplugged UART. */
            }
            return;
        }
        text += written;
        length -= (size_t)written;
    }
}

static uint64_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

int main(void)
{
    master_fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (master_fd < 0 || grantpt(master_fd) != 0 || unlockpt(master_fd) != 0)
    {
        perror("pty");
        return 1;
    }
    const char *slave = ptsname(master_fd);
    /* Keep the slave raw so nothing is echoed before a client configures it. */
    int slave_fd = open(slave, O_RDWR | O_NOCTTY);
    struct termios tio;
    if (slave_fd >= 0 && tcgetattr(slave_fd, &tio) == 0)
    {
        cfmakeraw(&tio);
        tcsetattr(slave_fd, TCSANOW, &tio);
    }
    fcntl(master_fd, F_SETFL, O_NONBLOCK);
    printf("SIM PORT %s\n", slave);
    fflush(stdout);

    board_init();
    board_serial_write("READY GANTRY 2\r\n");
    uint64_t start = now_us();
    uint64_t ticks_run = 0;
    while (!quit)
    {
        uint64_t due = (now_us() - start) * GANTRY_TICK_HZ / 1000000u;
        while (ticks_run < due)
        {
            gantry_tick();
            ++ticks_run;
        }
        pump_input();
        joystick_poll();
        serial_console_poll();
        usleep(100);
    }
    if (slave_fd >= 0)
    {
        close(slave_fd);
    }
    return 0;
}
