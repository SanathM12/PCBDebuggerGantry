#include "serial_console.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "gantry.h"
#include "gantry_config.h"

/* Two command sets share the port:
 *   G-code (G0/G1, G28, M114, M401/M402, M280, M112, ...): replies "ok" when
 *   the command has finished, or "error:<reason>". Used by the host software.
 *   Legacy (HOME, MOVE, TEST, STOP, STATUS): replies "ACK <id>" when accepted
 *   and "DONE <id> ..." / "ERR <id> ..." when finished. Used for bring-up. */

#define FEED_MM_MIN_TO_UM_S(milli_mm_min) (((milli_mm_min) + 30UL) / 60UL)
#define DELIMITERS " "

/* A G-code motion command is waiting for its completion event. */
static bool gcode_pending;
static uint32_t gcode_feed_um_s = FEED_MM_MIN_TO_UM_S(GCODE_DEFAULT_FEED_MM_MIN * 1000UL);

/* ---- Parsing ----------------------------------------------------------- */

static bool digits(const char **text, uint32_t *value, unsigned *count)
{
    *value = 0;
    *count = 0;
    while (**text >= '0' && **text <= '9')
    {
        uint32_t digit = (uint32_t)(**text - '0');
        if (*value > (UINT32_MAX - digit) / 10u)
        {
            return false;
        }
        *value = *value * 10u + digit;
        ++*text;
        ++*count;
    }
    return *count != 0u;
}

/* An unsigned integer filling the whole string. */
static bool parse_uint(const char *text, uint32_t *value)
{
    unsigned count;
    return text != NULL && digits(&text, value, &count) && *text == '\0';
}

/* "12.345" -> 12345: millimeters to micrometers, up to three decimals. */
static bool parse_millimeters(const char *text, uint32_t *scaled)
{
    unsigned count;
    uint32_t whole;
    uint32_t fraction = 0;
    if (!digits(&text, &whole, &count))
    {
        return false;
    }
    if (*text == '.')
    {
        ++text;
        if (!digits(&text, &fraction, &count) || count > 3u)
        {
            return false;
        }
        while (count++ < 3u)
        {
            fraction *= 10u;
        }
    }
    if (*text != '\0' || whole > (UINT32_MAX - fraction) / 1000u)
    {
        return false;
    }
    *scaled = whole * 1000u + fraction;
    return true;
}

/* A "<label>=<millimeters>" legacy field. */
static bool parse_field(const char *text, char label, uint32_t *scaled)
{
    return text != NULL && text[0] == label && text[1] == '=' &&
           parse_millimeters(text + 2, scaled);
}

static const char *next_token(void)
{
    return strtok(NULL, DELIMITERS);
}

/* ---- Output ------------------------------------------------------------ */

static uint32_t steps_to_um(int32_t steps)
{
    return (uint32_t)steps * 1000UL / GANTRY_STEPS_PER_MM;
}

static void format_position(char *text, size_t size, const GantryStatus *status)
{
    unsigned long x = steps_to_um(status->x_steps);
    unsigned long y = steps_to_um(status->y_steps);
    snprintf(text, size, "X=%lu.%03lu Y=%lu.%03lu",
             x / 1000u, x % 1000u, y / 1000u, y % 1000u);
}

static void report_position(const char *prefix)
{
    GantryStatus status = gantry_status();
    char position[40], output[96];
    format_position(position, sizeof position, &status);
    snprintf(output, sizeof output, "%s %s PROBE=%s HOMED=%u\r\n", prefix, position,
             status.probe_down ? "down" : "up", (unsigned)status.homed);
    board_serial_write(output);
}

void serial_console_report_button(void)
{
    report_position("BUTTON");
}

static void gcode_error(const char *reason)
{
    char output[48];
    snprintf(output, sizeof output, "error:%s\r\n", reason);
    board_serial_write(output);
}

/* For G-codes that finish immediately. */
static void gcode_reply(GantryResult result)
{
    if (result == GANTRY_OK)
    {
        board_serial_write("ok\r\n");
    }
    else
    {
        gcode_error(gantry_result_name(result));
    }
}

/* For G-codes that answer "ok" only after the motion finishes. */
static void gcode_start(GantryResult result)
{
    if (result == GANTRY_OK)
    {
        gcode_pending = true;
    }
    else
    {
        gcode_error(gantry_result_name(result));
    }
}

static void legacy_reply(uint32_t id, GantryResult result)
{
    char output[64];
    if (result == GANTRY_OK)
    {
        snprintf(output, sizeof output, "ACK %lu\r\n", (unsigned long)id);
    }
    else
    {
        snprintf(output, sizeof output, "ERR %lu %s\r\n",
                 (unsigned long)id, gantry_result_name(result));
    }
    board_serial_write(output);
}

/* Report a finished command: G-code style if one is pending, else legacy. */
static void print_event(const GantryEvent *event)
{
    char output[96];
    unsigned long id = (unsigned long)event->id;
    GantryPhase phase = event->status.phase;
    if (gcode_pending)
    {
        gcode_pending = false;
        if (event->result == GANTRY_OK)
        {
            board_serial_write("ok\r\n");
            return;
        }
        snprintf(output, sizeof output, "error:%s phase=%s\r\n",
                 gantry_result_name(event->result), gantry_phase_name(phase));
    }
    else if (event->result == GANTRY_OK && phase == GANTRY_TEST)
    {
        int16_t signed_steps = event->test_steps;
        unsigned steps = (unsigned)(signed_steps < 0 ? -signed_steps : signed_steps);
        unsigned long um = steps_to_um((int32_t)steps);
        snprintf(output, sizeof output, "DONE %lu TEST %c=%s%lu.%03lu STEPS=%u\r\n",
                 id, event->test_axis == AXIS_X ? 'X' : 'Y',
                 signed_steps < 0 ? "-" : "", um / 1000UL, um % 1000UL, steps);
    }
    else if (event->result == GANTRY_OK)
    {
        char position[40];
        format_position(position, sizeof position, &event->status);
        snprintf(output, sizeof output, "DONE %lu %s\r\n", id, position);
    }
    else
    {
        char axis;
        if (phase == GANTRY_TEST)
        {
            axis = event->test_axis == AXIS_X ? 'X' : 'Y';
        }
        else if (phase == GANTRY_MOVE || phase == GANTRY_JOG || phase == GANTRY_PROBE)
        {
            axis = '-';
        }
        else
        {
            axis = event->status.home_axis == AXIS_X ? 'X' : 'Y';
        }
        snprintf(output, sizeof output, "ERR %lu %s phase=%s axis=%c\r\n",
                 id, gantry_result_name(event->result), gantry_phase_name(phase), axis);
    }
    board_serial_write(output);
}

/* ---- G-code ------------------------------------------------------------ */

typedef struct
{
    bool has_x, has_y, has_f, has_s;
    uint32_t x, y, f, s; /* Parsed values x1000 (mm -> um, us -> ns). */
} GcodeWords;

/* Parse the remaining words of a G-code line, keeping only those the command
 * accepts. Prints the error and returns false on any bad word. */
static bool parse_gcode_words(char letter, uint32_t code, GcodeWords *words)
{
    bool motion = letter == 'G' && code <= 1u;
    bool home = letter == 'G' && code == 28u;
    bool servo = letter == 'M' && code == 280u;
    const char *word;
    while ((word = next_token()) != NULL)
    {
        if (home && (word[0] == 'X' || word[0] == 'Y'))
        {
            continue; /* G28 always homes both axes. */
        }
        if (word[1] == '-')
        {
            gcode_error("out_of_range"); /* Machine coordinates are never negative. */
            return false;
        }
        uint32_t value;
        if (!parse_millimeters(word + 1, &value))
        {
            gcode_error("syntax");
            return false;
        }
        if (motion && word[0] == 'X')
        {
            words->x = value;
            words->has_x = true;
        }
        else if (motion && word[0] == 'Y')
        {
            words->y = value;
            words->has_y = true;
        }
        else if (motion && word[0] == 'F')
        {
            words->f = value;
            words->has_f = true;
        }
        else if (servo && word[0] == 'S')
        {
            words->s = value;
            words->has_s = true;
        }
        else
        {
            gcode_error("unsupported_word");
            return false;
        }
    }
    return true;
}

/* G0/G1: unspecified axes stay put; F is modal. */
static void gcode_move(const GcodeWords *words)
{
    GantryStatus status = gantry_status();
    uint32_t x = words->has_x ? words->x : steps_to_um(status.x_steps);
    uint32_t y = words->has_y ? words->y : steps_to_um(status.y_steps);
    uint32_t feed_um_s = words->has_f ? FEED_MM_MIN_TO_UM_S(words->f) : gcode_feed_um_s;
    GantryResult result = gantry_move(0, x, y, feed_um_s);
    if (result == GANTRY_OK)
    {
        gcode_feed_um_s = feed_um_s;
    }
    gcode_start(result);
}

/* M280 S<us>: hold the servo at a raw pulse width for tuning. */
static void gcode_servo_test(const GcodeWords *words)
{
    uint32_t pulse_us = words->s / 1000u; /* parse_millimeters scaled S by 1000. */
    if (!words->has_s || words->s % 1000u != 0u)
    {
        gcode_error("syntax");
        return;
    }
    /* Anything too large for 16 bits is out of range; 0 is rejected as such. */
    gcode_reply(gantry_servo_test(pulse_us > UINT16_MAX ? 0u : (uint16_t)pulse_us));
}

/* M112: stop everything. Report the aborted command first, so a host waiting
 * on it sees its error rather than this "ok". */
static void gcode_emergency_stop(void)
{
    gantry_stop();
    GantryEvent event;
    if (gantry_take_event(&event))
    {
        print_event(&event);
    }
    board_serial_write("ok\r\n");
}

static void execute_gcode(char letter, uint32_t code)
{
    GcodeWords words = {0};
    if (!parse_gcode_words(letter, code, &words))
    {
        return;
    }

    if (letter == 'G' && code <= 1u)
    {
        gcode_move(&words);
    }
    else if (letter == 'G' && code == 28u)
    {
        gcode_start(gantry_home(0));
    }
    else if ((letter == 'G' && (code == 21u || code == 90u)) ||
             (letter == 'M' && code == 400u))
    {
        board_serial_write("ok\r\n"); /* mm, absolute, and synchronous already. */
    }
    else if (letter == 'M' && code == 114u)
    {
        report_position("POS");
        board_serial_write("ok\r\n");
    }
    else if (letter == 'M' && code == 280u)
    {
        gcode_servo_test(&words);
    }
    else if (letter == 'M' && (code == 401u || code == 402u))
    {
        gcode_start(gantry_probe(0, code == 401u));
    }
    else if (letter == 'M' && code == 112u)
    {
        gcode_emergency_stop();
    }
    else
    {
        gcode_error("unsupported");
    }
}

/* ---- Legacy commands --------------------------------------------------- */
/* Each returns false on a syntax error; the caller prints "ERR syntax". */

/* HOME [id] */
static bool legacy_home(const char *arg)
{
    uint32_t id = 0;
    if (arg != NULL && !(parse_uint(arg, &id) && next_token() == NULL))
    {
        return false;
    }
    legacy_reply(id, gantry_home(id));
    return true;
}

/* MOVE <id> X=<mm> Y=<mm> [F=<mm/s>] */
static bool legacy_move(const char *arg)
{
    uint32_t id, x, y;
    uint32_t feed = GANTRY_DEFAULT_FEED_UM_S;
    if (!parse_uint(arg, &id) ||
        !parse_field(next_token(), 'X', &x) ||
        !parse_field(next_token(), 'Y', &y))
    {
        return false;
    }
    const char *feed_field = next_token();
    if ((feed_field != NULL && !parse_field(feed_field, 'F', &feed)) || next_token() != NULL)
    {
        return false;
    }
    legacy_reply(id, gantry_move(id, x, y, feed));
    return true;
}

/* TEST X=<+/-mm> [F=<mm/s>] or TEST Y=... */
static bool legacy_test(const char *arg)
{
    if (arg == NULL || (arg[0] != 'X' && arg[0] != 'Y') || arg[1] != '=')
    {
        return false;
    }
    const char *distance = arg + 2;
    bool negative = *distance == '-';
    if (negative || *distance == '+')
    {
        ++distance;
    }
    uint32_t um;
    uint32_t feed = GANTRY_TEST_DEFAULT_FEED_UM_S;
    const char *feed_field = next_token();
    if (!parse_millimeters(distance, &um) ||
        (feed_field != NULL && !(parse_field(feed_field, 'F', &feed) && next_token() == NULL)))
    {
        return false;
    }
    legacy_reply(0, gantry_test_move(arg[0] == 'X' ? AXIS_X : AXIS_Y, um, negative, feed));
    return true;
}

static void legacy_status(void)
{
    GantryStatus status = gantry_status();
    char position[40], output[120];
    format_position(position, sizeof position, &status);
    snprintf(output, sizeof output,
             "STATUS phase=%s homed=%u probe=%u x_limit=%u y_limit=%u %s\r\n",
             gantry_phase_name(status.phase), (unsigned)status.homed,
             (unsigned)status.probe_down,
             (unsigned)((status.limits & AXIS_X) != 0u),
             (unsigned)((status.limits & AXIS_Y) != 0u), position);
    board_serial_write(output);
}

static bool execute_legacy(const char *command)
{
    const char *arg = next_token();
    if (strcmp(command, "HOME") == 0)
    {
        return legacy_home(arg);
    }
    if (strcmp(command, "MOVE") == 0)
    {
        return legacy_move(arg);
    }
    if (strcmp(command, "TEST") == 0)
    {
        return legacy_test(arg);
    }
    if (strcmp(command, "STOP") == 0 && arg == NULL)
    {
        gantry_stop();
        board_serial_write("OK STOP\r\n");
        return true;
    }
    if (strcmp(command, "STATUS") == 0 && arg == NULL)
    {
        legacy_status();
        return true;
    }
    return false;
}

/* ---- Line handling ----------------------------------------------------- */

static void execute(char *line)
{
    /* Strip a ";" comment and uppercase the rest. */
    for (char *c = line; *c; ++c)
    {
        if (*c == ';')
        {
            *c = '\0';
            break;
        }
        if (*c >= 'a' && *c <= 'z')
        {
            *c = (char)(*c - 'a' + 'A');
        }
    }
    const char *command = strtok(line, DELIMITERS);
    if (command == NULL)
    {
        return;
    }
    if ((command[0] == 'G' || command[0] == 'M') && command[1] >= '0' && command[1] <= '9')
    {
        uint32_t code;
        if (parse_uint(command + 1, &code))
        {
            execute_gcode(command[0], code);
        }
        else
        {
            gcode_error("syntax");
        }
        return;
    }
    if (!execute_legacy(command))
    {
        board_serial_write("ERR syntax\r\n");
    }
}

void serial_console_poll(void)
{
    static char line[64];
    static size_t used;
    static bool discard; /* Drop the rest of an overlong or garbled line. */
    GantryEvent event;
    if (gantry_take_event(&event))
    {
        print_event(&event);
    }
    if (board_serial_rx_lost())
    {
        used = 0;
        discard = true;
        board_serial_write("ERR serial_overrun\r\n");
    }

    uint8_t byte;
    while (board_serial_read(&byte))
    {
        if (byte == '\r' || byte == '\n')
        {
            if (!discard && used != 0u)
            {
                line[used] = '\0';
                execute(line);
            }
            used = 0;
            discard = false;
            return;
        }
        if (!discard)
        {
            if (used == sizeof line - 1u || byte < 32u || byte > 126u)
            {
                discard = true;
                board_serial_write("ERR invalid_line\r\n");
            }
            else
            {
                line[used++] = (char)byte;
            }
        }
    }
}
