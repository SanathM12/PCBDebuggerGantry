#include "gantry.h"

#include "board.h"
#include "gantry_config.h"
#include "motion_planner.h"

#define TICKS_PER_MS (GANTRY_TICK_HZ / 1000u)
#define DEBOUNCE_TICKS (GANTRY_DEBOUNCE_MS * TICKS_PER_MS)
#define DIR_SETTLE_TICKS (3u * TICKS_PER_MS)
#define HOME_TIMEOUT_TICKS (GANTRY_HOME_TIMEOUT_MS * TICKS_PER_MS)
#define JOG_TIMEOUT_TICKS (JOYSTICK_TIMEOUT_MS * TICKS_PER_MS)
#define PROBE_SETTLE_TICKS (GANTRY_PROBE_SETTLE_MS * TICKS_PER_MS)
#define SERVO_FRAME_TICKS (GANTRY_SERVO_FRAME_MS * TICKS_PER_MS)
#define X_MAX_STEPS (GANTRY_X_TRAVEL_MM * GANTRY_STEPS_PER_MM)
#define Y_MAX_STEPS (GANTRY_Y_TRAVEL_MM * GANTRY_STEPS_PER_MM)

/* TEST runs without homing. With NC switches it requires both inputs unplugged
 * (they read as triggered). With NO switches it requires both released, and a
 * press during the move aborts it. */
#if GANTRY_LIMIT_NORMALLY_OPEN
#define TEST_LIMITS 0u
#else
#define TEST_LIMITS (AXIS_X | AXIS_Y)
#endif

_Static_assert(JOYSTICK_MAX_MM_S * GANTRY_STEPS_PER_MM <= GANTRY_TICK_HZ / 2u,
               "Jog must leave a low tick between STEP pulses");
_Static_assert(SERVO_FRAME_TICKS <= 255u, "Servo frame counter is 8 bits");
_Static_assert(PROBE_SETTLE_TICKS < 0x80000000UL, "Probe settle time is too long");
_Static_assert(HOME_TIMEOUT_TICKS < 0x80000000UL, "Homing timeout is too long");
_Static_assert(GANTRY_X_TRAVEL_MM <= GANTRY_X_RAIL_MM && GANTRY_Y_TRAVEL_MM <= GANTRY_Y_RAIL_MM,
               "Travel cannot exceed the rail length");
_Static_assert(GANTRY_TICK_HZ % GANTRY_SEEK_RATE == 0u &&
                   GANTRY_TICK_HZ % GANTRY_BACKOFF_RATE == 0u &&
                   GANTRY_TICK_HZ % GANTRY_LOCATE_RATE == 0u,
               "Homing rates must divide the timer tick");

/* All state is shared with the tick ISR: touch it only inside board_irq_lock(). */
static struct
{
    GantryPhase phase;
    uint32_t id;     /* Request id reported in the completion event. */
    uint32_t tick;   /* Free-running tick counter. */
    bool homed;
    int32_t x_steps; /* Machine position, valid while homed. */
    int32_t y_steps;

    /* Probe servo. */
    bool probe_down;
    uint16_t servo_test_us; /* M280 override; 0 = use the up/down positions. */
    uint8_t servo_ticks;
    uint32_t deadline;      /* Homing phase timeout, or probe settle time. */

    /* Homing. */
    uint8_t home_axis;
    uint32_t steps;
    uint32_t edge_ticks;
    uint32_t next_step;     /* Also used by MOVE/TEST. */

    /* MOVE and TEST. */
    MotionPlan plan;

    /* Joystick jog. */
    bool jog_armed;         /* Stick has been centred since the last command. */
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

static bool busy(void)
{
    return controller.phase != GANTRY_IDLE || controller.event_pending;
}

/* Any fault forgets the position, lifts the probe and releases the motors. */
static void enter_safe_state(void)
{
    controller.homed = false;
    controller.probe_down = false;
    controller.servo_test_us = 0;
    controller.jog_armed = false;
    board_enable_motors(false);
}

static void finish(GantryResult result)
{
    bool test = controller.phase == GANTRY_TEST;
    if (result != GANTRY_OK || test)
    {
        enter_safe_state();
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

static int32_t um_to_steps(uint32_t um)
{
    return (int32_t)((um * GANTRY_STEPS_PER_MM + 500UL) / 1000UL);
}

/* Update the machine position for the axes that just stepped. */
static void track_steps(uint8_t steps, uint8_t positive_axes)
{
    if (steps & AXIS_X)
    {
        controller.x_steps += (positive_axes & AXIS_X) ? 1 : -1;
    }
    if (steps & AXIS_Y)
    {
        controller.y_steps += (positive_axes & AXIS_Y) ? 1 : -1;
    }
}

/* ---- Homing ---------------------------------------------------------- */

static void enter_home_phase(GantryPhase phase)
{
    bool toward = phase == GANTRY_SEEK || phase == GANTRY_LOCATE;
    board_set_directions(toward ? 0u : controller.home_axis);
    controller.phase = phase;
    controller.steps = 0;
    controller.edge_ticks = 0;
    controller.next_step = controller.tick + DIR_SETTLE_TICKS;
    controller.deadline = controller.tick + HOME_TIMEOUT_TICKS;
}

static void start_axis(uint8_t axis)
{
    controller.home_axis = axis;
    enter_home_phase((board_active_limits() & axis) ? GANTRY_CLEAR : GANTRY_SEEK);
}

GantryResult gantry_home(uint32_t id)
{
    GantryResult result = GANTRY_OK;
    uint8_t state = board_irq_lock();
    if (busy())
    {
        result = GANTRY_BUSY;
    }
    else if (controller.probe_down)
    {
        result = GANTRY_PROBE_DOWN;
    }
    else
    {
        controller.id = id;
        controller.homed = false;
        controller.jog_armed = false;
        board_enable_motors(true);
        start_axis(AXIS_X);
    }
    board_irq_restore(state);
    return result;
}

/* Step budget and step period (ticks) for each homing phase. */
static void home_phase_limits(GantryPhase phase, uint32_t *budget, uint32_t *period)
{
    switch (phase)
    {
    case GANTRY_SEEK:
        *budget = controller.home_axis == AXIS_X ? GANTRY_X_SEEK_STEPS : GANTRY_Y_SEEK_STEPS;
        *period = GANTRY_TICK_HZ / GANTRY_SEEK_RATE;
        break;
    case GANTRY_LOCATE:
        *budget = GANTRY_LOCATE_STEPS;
        *period = GANTRY_TICK_HZ / GANTRY_LOCATE_RATE;
        break;
    case GANTRY_PULLOFF:
        *budget = GANTRY_PULLOFF_STEPS;
        *period = GANTRY_TICK_HZ / GANTRY_BACKOFF_RATE;
        break;
    default: /* CLEAR and BACKOFF */
        *budget = GANTRY_BACKOFF_STEPS;
        *period = GANTRY_TICK_HZ / GANTRY_BACKOFF_RATE;
        break;
    }
}

/* After the pull-off, the switch must stay released for the debounce time. */
static void finish_pulloff(bool active)
{
    if (!reached(controller.tick, controller.next_step))
    {
        return;
    }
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

/* Homing runs CLEAR (if already pressed) -> SEEK -> BACKOFF -> LOCATE ->
 * PULLOFF for X, then for Y. Each phase ends on a debounced switch edge. */
static void home_tick(uint8_t limits)
{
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
    bool active = (limits & controller.home_axis) != 0u;
    bool toward = phase == GANTRY_SEEK || phase == GANTRY_LOCATE;
    if (phase == GANTRY_PULLOFF && controller.steps == GANTRY_PULLOFF_STEPS)
    {
        finish_pulloff(active);
        return;
    }
    if (phase != GANTRY_PULLOFF && active == toward)
    {
        /* Pause on the first matching sample. Advance only on a stable edge. */
        if (++controller.edge_ticks >= DEBOUNCE_TICKS)
        {
            static const GantryPhase next[] = {
                [GANTRY_CLEAR] = GANTRY_SEEK,
                [GANTRY_SEEK] = GANTRY_BACKOFF,
                [GANTRY_BACKOFF] = GANTRY_LOCATE,
                [GANTRY_LOCATE] = GANTRY_PULLOFF,
            };
            enter_home_phase(next[phase]);
        }
        return;
    }
    controller.edge_ticks = 0;

    if (!reached(controller.tick, controller.next_step))
    {
        return;
    }
    uint32_t budget, period;
    home_phase_limits(phase, &budget, &period);
    if (controller.steps == budget)
    {
        finish(toward ? GANTRY_SWITCH_NOT_FOUND : GANTRY_SWITCH_NOT_RELEASED);
        return;
    }
    board_set_steps(controller.home_axis);
    ++controller.steps;
    controller.next_step = controller.tick + period;
}

/* ---- MOVE and TEST ----------------------------------------------------- */

static void start_move(const MotionPlan *plan, uint32_t id, GantryPhase phase)
{
    controller.plan = *plan;
    controller.jog_armed = false;
    controller.id = id;
    controller.phase = phase;
    controller.next_step = controller.tick + DIR_SETTLE_TICKS;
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
    bool was_busy = busy();
    GantryStatus current = snapshot();
    board_irq_restore(state);
    if (was_busy)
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

    /* Plan outside the lock; the position cannot change while idle. */
    MotionPlan plan;
    if (!motion_plan_init(&plan, um_to_steps(x_um) - current.x_steps,
                          um_to_steps(y_um) - current.y_steps, feed_um_s))
    {
        return GANTRY_FEED;
    }

    GantryResult result = GANTRY_OK;
    state = board_irq_lock();
    if (board_active_limits() != 0u)
    {
        enter_safe_state();
        result = GANTRY_LIMIT;
    }
    else if (!controller.homed)
    {
        result = GANTRY_NOT_HOMED;
    }
    else if (controller.probe_down)
    {
        result = GANTRY_PROBE_DOWN;
    }
    else
    {
        start_move(&plan, id, GANTRY_MOVE);
    }
    board_irq_restore(state);
    return result;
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
    int32_t steps = um_to_steps(distance_um);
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

    GantryResult result = GANTRY_OK;
    uint8_t state = board_irq_lock();
    if (busy())
    {
        result = GANTRY_BUSY;
    }
    else if (controller.probe_down)
    {
        result = GANTRY_PROBE_DOWN;
    }
    else if (controller.homed || board_active_limits() != TEST_LIMITS)
    {
        result = GANTRY_TEST_LIMIT_STATE;
    }
    else
    {
        start_move(&plan, 0, GANTRY_TEST);
        board_enable_motors(true);
    }
    board_irq_restore(state);
    return result;
}

static void move_tick(uint8_t limits)
{
    bool test = controller.phase == GANTRY_TEST;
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
        if (!test) /* A test move does not establish machine coordinates. */
        {
            track_steps(steps, controller.plan.positive_axes);
        }
    }
}

/* ---- Joystick jog ------------------------------------------------------ */

void gantry_jog_input(int16_t x_rate, int16_t y_rate)
{
    uint8_t state = board_irq_lock();
    bool can_jog = controller.homed && !controller.probe_down && !controller.event_pending &&
                   (controller.phase == GANTRY_IDLE || controller.phase == GANTRY_JOG);
    bool centered = x_rate == 0 && y_rate == 0;
    if (can_jog && centered)
    {
        controller.jog_armed = true;
    }
    if (can_jog && controller.jog_armed)
    {
        controller.jog_rate[0] = x_rate;
        controller.jog_rate[1] = y_rate;
        controller.jog_deadline = controller.tick + JOG_TIMEOUT_TICKS;
        if (!centered && controller.phase == GANTRY_IDLE)
        {
            controller.id = 0;
            controller.jog_phase[0] = controller.jog_phase[1] = 0;
            controller.jog_positive = UINT8_MAX; /* Force a DIR update. */
            controller.phase = GANTRY_JOG;
        }
    }
    board_irq_restore(state);
}

/* Accumulate the axis rate; return true when a step is due. */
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
        controller.jog_armed = false; /* Joystick polling stopped. */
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
    uint8_t steps = (jog_step(0u, controller.x_steps, X_MAX_STEPS) ? AXIS_X : 0u) |
                    (jog_step(1u, controller.y_steps, Y_MAX_STEPS) ? AXIS_Y : 0u);
    if (steps != 0u)
    {
        track_steps(steps, positive);
        board_set_steps(steps);
    }
}

/* ---- Probe servo ------------------------------------------------------- */

GantryResult gantry_probe(uint32_t id, bool down)
{
    GantryResult result = GANTRY_OK;
    uint8_t state = board_irq_lock();
    if (busy())
    {
        result = GANTRY_BUSY;
    }
    else if (down && !controller.homed)
    {
        result = GANTRY_NOT_HOMED;
    }
    else
    {
        bool changed = controller.probe_down != down;
        controller.id = id;
        controller.jog_armed = false;
        controller.probe_down = down;
        controller.servo_test_us = 0;
        controller.phase = GANTRY_PROBE;
        controller.deadline = controller.tick + (changed ? PROBE_SETTLE_TICKS : 0u);
    }
    board_irq_restore(state);
    return result;
}

GantryResult gantry_servo_test(uint16_t pulse_us)
{
    if (pulse_us < GANTRY_SERVO_TEST_MIN_US || pulse_us > GANTRY_SERVO_TEST_MAX_US)
    {
        return GANTRY_RANGE;
    }
    GantryResult result = GANTRY_OK;
    uint8_t state = board_irq_lock();
    if (busy())
    {
        result = GANTRY_BUSY;
    }
    else
    {
        /* The arm may now be anywhere, so treat the probe as down: all XY
         * motion stays blocked until M402 raises it. */
        controller.servo_test_us = pulse_us;
        controller.probe_down = true;
        controller.jog_armed = false;
    }
    board_irq_restore(state);
    return result;
}

static void servo_tick(void)
{
    if (++controller.servo_ticks < SERVO_FRAME_TICKS)
    {
        return;
    }
    controller.servo_ticks = 0;
    uint16_t pulse = controller.probe_down ? GANTRY_PROBE_DOWN_US : GANTRY_PROBE_UP_US;
    board_servo_pulse(controller.servo_test_us != 0u ? controller.servo_test_us : pulse);
}

/* ---- Control and status ------------------------------------------------ */

void gantry_stop(void)
{
    uint8_t state = board_irq_lock();
    if (controller.phase != GANTRY_IDLE)
    {
        finish(GANTRY_STOPPED);
    }
    else
    {
        enter_safe_state();
    }
    board_irq_restore(state);
}

uint32_t gantry_ticks(void)
{
    uint8_t state = board_irq_lock();
    uint32_t ticks = controller.tick;
    board_irq_restore(state);
    return ticks;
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

/* Called from the timer ISR at GANTRY_TICK_HZ. */
void gantry_tick(void)
{
    board_set_steps(0); /* End the STEP pulse raised on the previous tick. */
    ++controller.tick;
    servo_tick();
    uint8_t limits = board_active_limits();

    switch (controller.phase)
    {
    case GANTRY_IDLE:
        if (controller.homed && limits != 0u)
        {
            enter_safe_state(); /* A switch was hit while idle (e.g. by hand). */
        }
        break;
    case GANTRY_PROBE:
        if (reached(controller.tick, controller.deadline))
        {
            finish(GANTRY_OK);
        }
        break;
    case GANTRY_JOG:
        jog_tick(limits);
        break;
    case GANTRY_MOVE:
    case GANTRY_TEST:
        move_tick(limits);
        break;
    default:
        home_tick(limits);
        break;
    }
}

const char *gantry_result_name(GantryResult result)
{
    static const char *const names[] = {
        [GANTRY_OK] = "ok",
        [GANTRY_BUSY] = "busy",
        [GANTRY_NOT_HOMED] = "not_homed",
        [GANTRY_RANGE] = "out_of_range",
        [GANTRY_FEED] = "invalid_feed",
        [GANTRY_LIMIT] = "limit_active",
        [GANTRY_SWITCH_NOT_FOUND] = "switch_not_found",
        [GANTRY_SWITCH_NOT_RELEASED] = "switch_not_released",
        [GANTRY_TIMEOUT] = "phase_timeout",
        [GANTRY_STOPPED] = "stopped",
        [GANTRY_TEST_LIMIT_STATE] = "test_requires_open_limits",
        [GANTRY_PROBE_DOWN] = "probe_down",
    };
    return names[result];
}

const char *gantry_phase_name(GantryPhase phase)
{
    static const char *const names[] = {
        [GANTRY_IDLE] = "idle",
        [GANTRY_CLEAR] = "clear",
        [GANTRY_SEEK] = "seek",
        [GANTRY_BACKOFF] = "backoff",
        [GANTRY_LOCATE] = "locate",
        [GANTRY_PULLOFF] = "pulloff",
        [GANTRY_MOVE] = "move",
        [GANTRY_JOG] = "jog",
        [GANTRY_TEST] = "test",
        [GANTRY_PROBE] = "probe",
    };
    return names[phase];
}
