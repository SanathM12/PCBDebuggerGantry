#include "serial_console.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "gantry.h"
#include "gantry_config.h"

#define FEED_MM_MIN_TO_UM_S(milli_mm_min) (((milli_mm_min) + 30UL) / 60UL)

/* A G-code motion command is waiting for its completion event. */
static bool gcode_pending;
static uint32_t gcode_feed_um_s = FEED_MM_MIN_TO_UM_S(GCODE_DEFAULT_FEED_MM_MIN * 1000UL);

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

static bool parse_id(const char *text, uint32_t *id)
{
    unsigned count;
    return text != NULL && digits(&text, id, &count) && *text == '\0';
}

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

static bool parse_field(const char *text, char label, uint32_t *scaled)
{
    return text != NULL && text[0] == label && text[1] == '=' &&
           parse_millimeters(text + 2, scaled);
}

static void reply(uint32_t id, GantryResult result)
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

static void format_position(char *text, size_t size, const GantryStatus *status)
{
    unsigned long x = (unsigned long)status->x_steps * 1000u / GANTRY_STEPS_PER_MM;
    unsigned long y = (unsigned long)status->y_steps * 1000u / GANTRY_STEPS_PER_MM;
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

/* Motion G-codes answer "ok" only after the motion finishes. */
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

static void print_event(const GantryEvent *event);

static void execute_gcode(char letter, uint32_t code)
{
    bool has_x = false, has_y = false, has_f = false;
    uint32_t x = 0, y = 0, feed = 0;
    const char *word;
    while ((word = strtok(NULL, " ")) != NULL)
    {
        uint32_t value;
        if (word[1] == '-')
        {
            gcode_error("out_of_range"); /* Machine coordinates are never negative. */
            return;
        }
        if (!parse_millimeters(word + 1, &value))
        {
            gcode_error("syntax");
            return;
        }
        bool motion = letter == 'G' && code <= 1u;
        if (motion && word[0] == 'X')
        {
            x = value;
            has_x = true;
        }
        else if (motion && word[0] == 'Y')
        {
            y = value;
            has_y = true;
        }
        else if (motion && word[0] == 'F')
        {
            feed = value;
            has_f = true;
        }
        else if (!(letter == 'G' && code == 28u && (word[0] == 'X' || word[0] == 'Y')))
        {
            gcode_error("unsupported_word");
            return;
        }
    }

    if (letter == 'G' && code <= 1u)
    {
        GantryStatus status = gantry_status();
        if (!has_x)
        {
            x = (uint32_t)status.x_steps * 1000UL / GANTRY_STEPS_PER_MM;
        }
        if (!has_y)
        {
            y = (uint32_t)status.y_steps * 1000UL / GANTRY_STEPS_PER_MM;
        }
        uint32_t feed_um_s = has_f ? FEED_MM_MIN_TO_UM_S(feed) : gcode_feed_um_s;
        GantryResult result = gantry_move(0, x, y, feed_um_s);
        if (result == GANTRY_OK)
        {
            gcode_feed_um_s = feed_um_s; /* F is modal. */
        }
        gcode_start(result);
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
    else if (letter == 'M' && (code == 401u || code == 402u))
    {
        gcode_start(gantry_probe(0, code == 401u));
    }
    else if (letter == 'M' && code == 112u)
    {
        /* Report the aborted command before acknowledging M112, so a host
         * waiting on that command sees its error rather than this "ok". */
        gantry_stop();
        GantryEvent event;
        if (gantry_take_event(&event))
        {
            print_event(&event);
        }
        board_serial_write("ok\r\n");
    }
    else
    {
        gcode_error("unsupported");
    }
}

static void print_event(const GantryEvent *event)
{
    char output[96];
    uint32_t id = event->id;
    if (gcode_pending)
    {
        gcode_pending = false;
        if (event->result == GANTRY_OK)
        {
            board_serial_write("ok\r\n");
        }
        else
        {
            snprintf(output, sizeof output, "error:%s phase=%s\r\n",
                     gantry_result_name(event->result),
                     gantry_phase_name(event->status.phase));
            board_serial_write(output);
        }
        return;
    }
    if (event->result == GANTRY_OK && event->status.phase == GANTRY_TEST)
    {
        int16_t signed_steps = event->test_steps;
        unsigned steps = (unsigned)(signed_steps < 0 ? -signed_steps : signed_steps);
        unsigned long um = (unsigned long)steps * 1000UL / GANTRY_STEPS_PER_MM;
        snprintf(output, sizeof output, "DONE %lu TEST %c=%s%lu.%03lu STEPS=%u\r\n",
                 (unsigned long)id, event->test_axis == AXIS_X ? 'X' : 'Y',
                 signed_steps < 0 ? "-" : "", um / 1000UL, um % 1000UL, steps);
    }
    else if (event->result == GANTRY_OK)
    {
        char position[40];
        format_position(position, sizeof position, &event->status);
        snprintf(output, sizeof output, "DONE %lu %s\r\n", (unsigned long)id, position);
    }
    else
    {
        char axis = (event->status.phase == GANTRY_MOVE ||
                     event->status.phase == GANTRY_JOG ||
                     event->status.phase == GANTRY_PROBE)
                        ? '-'
                        : (event->status.home_axis == AXIS_X ? 'X' : 'Y');
        if (event->status.phase == GANTRY_TEST)
        {
            axis = event->test_axis == AXIS_X ? 'X' : 'Y';
        }
        snprintf(output, sizeof output, "ERR %lu %s phase=%s axis=%c\r\n",
                 (unsigned long)id, gantry_result_name(event->result),
                 gantry_phase_name(event->status.phase), axis);
    }
    board_serial_write(output);
}

static void execute(char *line)
{
    for (char *c = line; *c; ++c)
    {
        if (*c == ';')
        {
            *c = '\0'; /* G-code comment */
            break;
        }
        if (*c >= 'a' && *c <= 'z')
        {
            *c = (char)(*c - 'a' + 'A');
        }
    }
    char *command = strtok(line, " ");
    if (command == NULL)
    {
        return;
    }
    if ((command[0] == 'G' || command[0] == 'M') && command[1] >= '0' && command[1] <= '9')
    {
        const char *number = command + 1;
        uint32_t code;
        unsigned count;
        if (digits(&number, &code, &count) && *number == '\0')
        {
            execute_gcode(command[0], code);
        }
        else
        {
            gcode_error("syntax");
        }
        return;
    }
    char *arg = strtok(NULL, " ");
    if (strcmp(command, "HOME") == 0)
    {
        uint32_t id = 0;
        if (arg == NULL || (parse_id(arg, &id) && strtok(NULL, " ") == NULL))
        {
            reply(id, gantry_home(id));
            return;
        }
    }
    else if (strcmp(command, "MOVE") == 0)
    {
        uint32_t id, x, y;
        if (parse_id(arg, &id) &&
            parse_field(strtok(NULL, " "), 'X', &x) &&
            parse_field(strtok(NULL, " "), 'Y', &y))
        {
            uint32_t feed = GANTRY_DEFAULT_FEED_UM_S;
            const char *feed_field = strtok(NULL, " ");
            if ((feed_field == NULL || parse_field(feed_field, 'F', &feed)) &&
                strtok(NULL, " ") == NULL)
            {
                reply(id, gantry_move(id, x, y, feed));
                return;
            }
        }
    }
    else if (strcmp(command, "TEST") == 0 && arg != NULL &&
             (arg[0] == 'X' || arg[0] == 'Y') && arg[1] == '=')
    {
        const char *distance = arg + 2;
        bool negative = *distance == '-';
        if (negative || *distance == '+')
        {
            ++distance;
        }
        uint32_t um;
        uint32_t feed = GANTRY_TEST_DEFAULT_FEED_UM_S;
        const char *feed_field = strtok(NULL, " ");
        if (parse_millimeters(distance, &um) &&
            (feed_field == NULL || (parse_field(feed_field, 'F', &feed) &&
                                    strtok(NULL, " ") == NULL)))
        {
            reply(0, gantry_test_move(arg[0] == 'X' ? AXIS_X : AXIS_Y, um, negative, feed));
            return;
        }
    }
    else if (strcmp(command, "STOP") == 0 && arg == NULL)
    {
        gantry_stop();
        board_serial_write("OK STOP\r\n");
        return;
    }
    else if (strcmp(command, "STATUS") == 0 && arg == NULL)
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
        return;
    }
    board_serial_write("ERR syntax\r\n");
}

void serial_console_poll(void)
{
    static char line[64];
    static size_t used;
    static bool discard;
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
