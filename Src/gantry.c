#include "gantry.h"

#include "board.h"
#include "gantry_config.h"
#include "motion_planner.h"
#define TICKS_PER_MS (GANTRY_TICK_HZ / 1000u)
#define DEBOUNCE_TICKS (GANTRY_DEBOUNCE_MS * TICKS_PER_MS)
#define SETTLE_TICKS (3u * TICKS_PER_MS)
#define HOME_TIMEOUT_TICKS (GANTRY_HOME_TIMEOUT_MS * TICKS_PER_MS)
#define JOG_TIMEOUT_TICKS (JOYSTICK_TIMEOUT_MS * TICKS_PER_MS)
#define X_MAX_STEPS (GANTRY_X_TRAVEL_MM * GANTRY_STEPS_PER_MM)
#define Y_MAX_STEPS (GANTRY_Y_TRAVEL_MM * GANTRY_STEPS_PER_MM)
#define TEST_LIMITS (AXIS_X | AXIS_Y)
#define PROBE_SETTLE_TICKS (GANTRY_PROBE_SETTLE_MS * TICKS_PER_MS)
#define SERVO_FRAME_TICKS (GANTRY_SERVO_FRAME_MS * TICKS_PER_MS)

_Static_assert(JOYSTICK_MAX_MM_S *GANTRY_STEPS_PER_MM <= GANTRY_TICK_HZ / 2u,
               "Jog must leave a low tick between STEP pulses");

_Static_assert(SERVO_FRAME_TICKS <= 255u, "Servo frame counter is 8 bits");
_Static_assert(PROBE_SETTLE_TICKS < 0x80000000UL, "Probe settle time is too long");

_Static_assert(GANTRY_TICK_HZ % GANTRY_SEEK_RATE == 0u &&
                   GANTRY_TICK_HZ % GANTRY_BACKOFF_RATE == 0u &&
                   GANTRY_TICK_HZ % GANTRY_LOCATE_RATE == 0u,
               "Homing rates must divide the timer tick");

static struct
{
    GantryPhase phase;
    bool homed;
    bool probe_down;
    uint8_t servo_ticks;
    uint8_t home_axis;
    uint32_t id;
    uint32_t tick;
    uint32_t next_step;
    uint32_t deadline;
    uint32_t steps;
    uint32_t edge_ticks;
    int32_t x_steps;
    int32_t y_steps;
    MotionPlan plan;
    bool jog_armed;
    int16_t jog_rate[2];
    uint16_t jog_phase[2];
    uint32_t jog_deadline;
    uint8_t jog_positive;
    bool event_pending;
    GantryEvent event;
} controller;

static GantryStatus snapshot(void)
{
    return (GantryStatus){
        .phase = controller.phase,
        .home_axis = controller.home_axis,
        .limits = board_active_limits(),
        .homed = controller.homed,
        .probe_down = controller.probe_down,
        .x_steps = controller.x_steps,
        .y_steps = controller.y_steps,
    };
}

static void finish(GantryResult result)
{
    bool test = controller.phase == GANTRY_TEST;
    if (result != GANTRY_OK || test)
    {
        controller.homed = false;
        controller.probe_down = false;
        board_enable_motors(false);
    }

    controller.event = (GantryEvent){
        .id = controller.id,
        .result = result,
        .status = snapshot(),
    };
    if (test)
    {
        uint8_t axis = controller.plan.distance[0] != 0u ? AXIS_X : AXIS_Y;
        int16_t distance = (int16_t)controller.plan.total;
        controller.event.test_axis = axis;
        controller.event.test_steps = (controller.plan.positive_axes & axis) ? distance : -distance;
    }
    controller.event_pending = true;
    controller.jog_armed = false;
    controller.phase = GANTRY_IDLE;
}

static bool reached(uint32_t now, uint32_t target)
{
    /* Deadlines are always less than half the 32-bit tick period ahead. */
    return (uint32_t)(now - target) < 0x80000000u;
}

static void enter_home_phase(GantryPhase phase)
{
    bool toward = phase == GANTRY_SEEK || phase == GANTRY_LOCATE;
    board_set_directions(toward ? 0u : controller.home_axis);
    controller.phase = phase;
    controller.steps = 0;
    controller.edge_ticks = 0;
    controller.next_step = controller.tick + SETTLE_TICKS;
    controller.deadline = controller.tick + HOME_TIMEOUT_TICKS;
}

static void start_axis(uint8_t axis)
{
    controller.home_axis = axis;
    enter_home_phase((board_active_limits() & axis) ? GANTRY_CLEAR : GANTRY_SEEK);
}

GantryResult gantry_home(uint32_t id)
{
    uint8_t state = board_irq_lock();
    if (controller.phase != GANTRY_IDLE || controller.event_pending)
    {
        board_irq_restore(state);
        return GANTRY_BUSY;
    }
    if (controller.probe_down)
    {
        board_irq_restore(state);
        return GANTRY_PROBE_DOWN;
    }
    controller.id = id;
    controller.homed = false;
    controller.jog_armed = false;
    board_enable_motors(true);
    start_axis(AXIS_X);
    board_irq_restore(state);
    return GANTRY_OK;
}

static void start_move(const MotionPlan *plan, uint32_t id, GantryPhase phase)
{
    controller.plan = *plan;
    controller.jog_armed = false;
    controller.id = id;
    controller.phase = phase;
    controller.next_step = controller.tick + SETTLE_TICKS;
    board_set_directions(plan->positive_axes);
}

GantryResult gantry_move(uint32_t id, uint32_t x_um, uint32_t y_um, uint32_t feed_um_s)
{
    if (x_um > GANTRY_X_TRAVEL_MM * 1000u || y_um > GANTRY_Y_TRAVEL_MM * 1000u)
    {
        return GANTRY_RANGE;
    }
    if (feed_um_s < GANTRY_MIN_FEED_UM_S || feed_um_s > GANTRY_MAX_FEED_UM_S)
    {
        return GANTRY_FEED;
    }

    uint8_t state = board_irq_lock();
    bool busy = controller.phase != GANTRY_IDLE || controller.event_pending;
    GantryStatus current = snapshot();
    board_irq_restore(state);
    if (busy)
    {
        return GANTRY_BUSY;
    }
    if (!current.homed)
    {
        return GANTRY_NOT_HOMED;
    }
    if (current.probe_down)
    {
        return GANTRY_PROBE_DOWN;
    }

    int32_t x = (int32_t)((x_um * GANTRY_STEPS_PER_MM + 500u) / 1000u);
    int32_t y = (int32_t)((y_um * GANTRY_STEPS_PER_MM + 500u) / 1000u);
    MotionPlan plan;
    if (!motion_plan_init(&plan, x - current.x_steps, y - current.y_steps, feed_um_s))
    {
        return GANTRY_FEED;
    }

    state = board_irq_lock();
    if (board_active_limits() != 0u)
    {
        controller.homed = false;
        board_enable_motors(false);
        board_irq_restore(state);
        return GANTRY_LIMIT;
    }
    if (!controller.homed)
    {
        board_irq_restore(state);
        return GANTRY_NOT_HOMED;
    }
    if (controller.probe_down)
    {
        board_irq_restore(state);
        return GANTRY_PROBE_DOWN;
    }
    start_move(&plan, id, GANTRY_MOVE);
    board_irq_restore(state);
    return GANTRY_OK;
}

GantryResult gantry_test_move(uint8_t axis, uint32_t distance_um, bool negative,
                             uint32_t feed_um_s)
{
    if ((axis != AXIS_X && axis != AXIS_Y) || distance_um > GANTRY_TEST_MAX_UM)
    {
        return GANTRY_RANGE;
    }
    if (feed_um_s < GANTRY_MIN_FEED_UM_S || feed_um_s > GANTRY_TEST_MAX_FEED_UM_S)
    {
        return GANTRY_FEED;
    }

    int32_t steps = (int32_t)((distance_um * GANTRY_STEPS_PER_MM + 500UL) / 1000UL);
    if (steps == 0)
    {
        return GANTRY_RANGE;
    }
    if (negative)
    {
        steps = -steps;
    }

    MotionPlan plan;
    if (!motion_plan_init(&plan, axis == AXIS_X ? steps : 0,
                          axis == AXIS_Y ? steps : 0, feed_um_s))
    {
        return GANTRY_FEED;
    }

    uint8_t state = board_irq_lock();
    if (controller.phase != GANTRY_IDLE || controller.event_pending)
    {
        board_irq_restore(state);
        return GANTRY_BUSY;
    }
    if (controller.homed || board_active_limits() != TEST_LIMITS)
    {
        board_irq_restore(state);
        return GANTRY_TEST_LIMIT_STATE;
    }

    start_move(&plan, 0, GANTRY_TEST);
    board_enable_motors(true);
    board_irq_restore(state);
    return GANTRY_OK;
}

uint32_t gantry_ticks(void)
{
    uint8_t state = board_irq_lock();
    uint32_t ticks = controller.tick;
    board_irq_restore(state);
    return ticks;
}

void gantry_jog_input(int16_t x_rate, int16_t y_rate)
{
    uint8_t state = board_irq_lock();
    if (controller.homed && !controller.probe_down && !controller.event_pending &&
        (controller.phase == GANTRY_IDLE || controller.phase == GANTRY_JOG))
    {
        bool centered = x_rate == 0 && y_rate == 0;
        if (centered)
        {
            controller.jog_armed = true;
        }
        if (controller.jog_armed)
        {
            controller.jog_rate[0] = x_rate;
            controller.jog_rate[1] = y_rate;
            controller.jog_deadline = controller.tick + JOG_TIMEOUT_TICKS;
            if (!centered && controller.phase == GANTRY_IDLE)
            {
                controller.id = 0;
                controller.jog_phase[0] = controller.jog_phase[1] = 0;
                controller.jog_positive = UINT8_MAX;
                controller.phase = GANTRY_JOG;
            }
        }
    }
    board_irq_restore(state);
}

GantryResult gantry_probe(uint32_t id, bool down)
{
    uint8_t state = board_irq_lock();
    if (controller.phase != GANTRY_IDLE || controller.event_pending)
    {
        board_irq_restore(state);
        return GANTRY_BUSY;
    }
    if (down && !controller.homed)
    {
        board_irq_restore(state);
        return GANTRY_NOT_HOMED;
    }
    bool changed = controller.probe_down != down;
    controller.id = id;
    controller.jog_armed = false;
    controller.probe_down = down;
    controller.phase = GANTRY_PROBE;
    controller.deadline = controller.tick + (changed ? PROBE_SETTLE_TICKS : 0u);
    board_irq_restore(state);
    return GANTRY_OK;
}

void gantry_stop(void)
{
    uint8_t state = board_irq_lock();
    if (controller.phase != GANTRY_IDLE)
    {
        finish(GANTRY_STOPPED);
    }
    else
    {
        controller.homed = false;
        controller.probe_down = false;
        controller.jog_armed = false;
        board_enable_motors(false);
    }
    board_irq_restore(state);
}

GantryStatus gantry_status(void)
{
    uint8_t state = board_irq_lock();
    GantryStatus status = snapshot();
    board_irq_restore(state);
    return status;
}

bool gantry_take_event(GantryEvent *event)
{
    uint8_t state = board_irq_lock();
    bool ready = controller.event_pending;
    if (ready)
    {
        *event = controller.event;
        controller.event_pending = false;
    }
    board_irq_restore(state);
    return ready;
}

static void home_tick(uint8_t limits)
{
    bool active = (limits & controller.home_axis) != 0u;
    if (controller.home_axis == AXIS_Y && (limits & AXIS_X) != 0u)
    {
        finish(GANTRY_LIMIT);
        return;
    }
    if (reached(controller.tick, controller.deadline))
    {
        finish(GANTRY_TIMEOUT);
        return;
    }

    GantryPhase phase = controller.phase;
    bool toward = phase == GANTRY_SEEK || phase == GANTRY_LOCATE;
    bool pulling_off = phase == GANTRY_PULLOFF;
    if (pulling_off && controller.steps == GANTRY_PULLOFF_STEPS)
    {
        if (reached(controller.tick, controller.next_step))
        {
            if (active)
            {
                finish(GANTRY_SWITCH_NOT_RELEASED);
            }
            else if (++controller.edge_ticks >= DEBOUNCE_TICKS)
            {
                if (controller.home_axis == AXIS_X)
                {
                    start_axis(AXIS_Y);
                }
                else
                {
                    controller.x_steps = 0;
                    controller.y_steps = 0;
                    controller.homed = true;
                    finish(GANTRY_OK);
                }
            }
        }
        return;
    }
    if (!pulling_off && active == toward)
    {
        /* Pause on the first matching sample. Advance only on a stable edge. */
        if (++controller.edge_ticks >= DEBOUNCE_TICKS)
        {
            switch (phase)
            {
            case GANTRY_CLEAR:
                enter_home_phase(GANTRY_SEEK);
                break;
            case GANTRY_SEEK:
                enter_home_phase(GANTRY_BACKOFF);
                break;
            case GANTRY_BACKOFF:
                enter_home_phase(GANTRY_LOCATE);
                break;
            case GANTRY_LOCATE:
                enter_home_phase(GANTRY_PULLOFF);
                break;
            default:
                break;
            }
        }
        return;
    }
    controller.edge_ticks = 0;

    if (!reached(controller.tick, controller.next_step))
    {
        return;
    }
    uint32_t budget = GANTRY_BACKOFF_STEPS;
    uint32_t period = GANTRY_TICK_HZ / GANTRY_BACKOFF_RATE;
    if (phase == GANTRY_SEEK)
    {
        budget = GANTRY_SEEK_STEPS;
        period = GANTRY_TICK_HZ / GANTRY_SEEK_RATE;
    }
    else if (phase == GANTRY_LOCATE)
    {
        budget = GANTRY_LOCATE_STEPS;
        period = GANTRY_TICK_HZ / GANTRY_LOCATE_RATE;
    }
    else if (pulling_off)
    {
        budget = GANTRY_PULLOFF_STEPS;
    }
    if (controller.steps == budget)
    {
        finish(toward ? GANTRY_SWITCH_NOT_FOUND : GANTRY_SWITCH_NOT_RELEASED);
        return;
    }
    board_set_steps(controller.home_axis);
    ++controller.steps;
    controller.next_step = controller.tick + period;
}

static bool jog_step(unsigned axis, int32_t position, uint32_t max_steps)
{
    int16_t rate = controller.jog_rate[axis];
    if (rate == 0 || (rate < 0 && position <= 0) ||
        (rate > 0 && (uint32_t)position >= max_steps))
    {
        controller.jog_phase[axis] = 0;
        return false;
    }

    controller.jog_phase[axis] += (uint16_t)(rate < 0 ? -rate : rate);
    if (controller.jog_phase[axis] < GANTRY_TICK_HZ)
    {
        return false;
    }
    controller.jog_phase[axis] -= GANTRY_TICK_HZ;
    return true;
}

static void jog_tick(uint8_t limits)
{
    if (limits != 0u)
    {
        finish(GANTRY_LIMIT);
        return;
    }

    if (reached(controller.tick, controller.jog_deadline))
    {
        controller.jog_armed = false;
        controller.phase = GANTRY_IDLE;
        return;
    }
    int16_t x = controller.jog_rate[0];
    int16_t y = controller.jog_rate[1];
    if (x == 0 && y == 0)
    {
        controller.phase = GANTRY_IDLE;
        return;
    }

    /* Set DIR after lowering STEP. Give it one full tick to settle. */
    uint8_t positive = (x > 0 ? AXIS_X : 0u) | (y > 0 ? AXIS_Y : 0u);
    if (positive != controller.jog_positive)
    {
        controller.jog_positive = positive;
        board_set_directions(positive);
        controller.jog_phase[0] = controller.jog_phase[1] = 0;
        return;
    }
    uint8_t steps = 0;
    if (jog_step(0u, controller.x_steps, X_MAX_STEPS))
    {
        steps |= AXIS_X;
        controller.x_steps += x > 0 ? 1 : -1;
    }
    if (jog_step(1u, controller.y_steps, Y_MAX_STEPS))
    {
        steps |= AXIS_Y;
        controller.y_steps += y > 0 ? 1 : -1;
    }
    if (steps != 0u)
    {
        board_set_steps(steps);
    }
}

void gantry_tick(void)
{
    board_set_steps(0);
    ++controller.tick;
    if (++controller.servo_ticks >= SERVO_FRAME_TICKS)
    {
        controller.servo_ticks = 0;
        board_servo_pulse(controller.probe_down ? GANTRY_PROBE_DOWN_US : GANTRY_PROBE_UP_US);
    }
    uint8_t limits = board_active_limits();

    if (controller.phase == GANTRY_IDLE)
    {
        if (controller.homed && limits != 0u)
        {
            controller.homed = false;
            controller.probe_down = false;
            board_enable_motors(false);
        }
        return;
    }
    if (controller.phase == GANTRY_PROBE)
    {
        if (reached(controller.tick, controller.deadline))
        {
            finish(GANTRY_OK);
        }
        return;
    }
    if (controller.phase == GANTRY_JOG)
    {
        jog_tick(limits);
        return;
    }
    bool test = controller.phase == GANTRY_TEST;
    if (controller.phase != GANTRY_MOVE && !test)
    {
        home_tick(limits);
        return;
    }
    if (limits != (test ? TEST_LIMITS : 0u))
    {
        finish(test ? GANTRY_TEST_LIMIT_STATE : GANTRY_LIMIT);
        return;
    }
    if (controller.plan.remaining == 0u)
    {
        finish(GANTRY_OK);
        return;
    }
    if (!reached(controller.tick, controller.next_step))
    {
        return;
    }

    uint8_t steps = motion_plan_tick(&controller.plan);
    if (steps != 0u)
    {
        board_set_steps(steps);
        if (test)
        {
            return;  /* A test move does not establish machine coordinates. */
        }
        if (steps & AXIS_X)
        {
            controller.x_steps += (controller.plan.positive_axes & AXIS_X) ? 1 : -1;
        }
        if (steps & AXIS_Y)
        {
            controller.y_steps += (controller.plan.positive_axes & AXIS_Y) ? 1 : -1;
        }
    }
}

const char *gantry_result_name(GantryResult result)
{
    static const char *const names[] = {
        "ok",
        "busy",
        "not_homed",
        "out_of_range",
        "invalid_feed",
        "limit_active",
        "switch_not_found",
        "switch_not_released",
        "phase_timeout",
        "stopped",
        "test_requires_open_limits",
        "probe_down",
    };
    return names[result];
}

const char *gantry_phase_name(GantryPhase phase)
{
    static const char *const names[] = {
        "idle",
        "clear",
        "seek",
        "backoff",
        "locate",
        "pulloff",
        "move",
        "jog",
        "test",
        "probe",
    };
    return names[phase];
}
