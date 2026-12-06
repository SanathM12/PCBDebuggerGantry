#include "motion_planner.h"

#include "board.h"
#include "gantry_config.h"

#define MAX_AXIS_STEPS 16000L /* 400 mm at 40 steps/mm */
#define PLANNER_MAX_FEED_UM_S (GANTRY_TEST_MAX_FEED_UM_S > GANTRY_MAX_FEED_UM_S ? \
                                GANTRY_TEST_MAX_FEED_UM_S : GANTRY_MAX_FEED_UM_S)
#define MAX_STEP_RATE (PLANNER_MAX_FEED_UM_S * GANTRY_STEPS_PER_MM / 1000UL)
#define RATE_SCALE 256UL
#define PHASE_LIMIT (GANTRY_TICK_HZ * RATE_SCALE)
#define RAMP_TICKS (GANTRY_TICK_HZ / 1000u)
#define MAX_ACCEL_STEPS_S2 (GANTRY_RAMP_ACCEL_MM_S2 * GANTRY_STEPS_PER_MM)

_Static_assert(MAX_STEP_RATE <= GANTRY_TICK_HZ / 2u, "STEP needs a low tick");
_Static_assert(MAX_AXIS_STEPS * 2L <= UINT16_MAX, "path_length searches up to twice the major axis");
_Static_assert(GANTRY_X_TRAVEL_MM * GANTRY_STEPS_PER_MM <= MAX_AXIS_STEPS &&
                   GANTRY_Y_TRAVEL_MM * GANTRY_STEPS_PER_MM <= MAX_AXIS_STEPS,
               "Travel exceeds planner range");
_Static_assert(GANTRY_TICK_HZ % 1000u == 0u && RAMP_TICKS > 0u &&
               RAMP_TICKS <= UINT8_MAX, "Ramp needs a whole number of ticks per millisecond");
_Static_assert(GANTRY_RAMP_START_FEED_UM_S > 0u &&
               GANTRY_RAMP_START_FEED_UM_S <= GANTRY_MIN_FEED_UM_S,
               "Ramp starting feed must fit the supported feed range");
_Static_assert(MAX_ACCEL_STEPS_S2 > 0u &&
               MAX_ACCEL_STEPS_S2 * RATE_SCALE / 1000UL <= UINT16_MAX &&
               2ULL * MAX_ACCEL_STEPS_S2 * MAX_AXIS_STEPS <= UINT32_MAX,
               "Acceleration exceeds the planner range");

static uint16_t path_length(uint16_t x, uint16_t y, uint16_t major)
{
    uint32_t squared = (uint32_t)x * x + (uint32_t)y * y;
    uint16_t low = major;
    uint16_t high = major * 2u;
    while (low < high)
    {
        uint16_t mid = low + (high - low) / 2u;
        if ((uint32_t)mid * mid < squared)
        {
            low = mid + 1u;
        }
        else
        {
            high = mid;
        }
    }
    return low;
}

bool motion_plan_init(MotionPlan *plan, int32_t dx, int32_t dy, uint32_t feed_um_s)
{
    if (dx < -MAX_AXIS_STEPS || dx > MAX_AXIS_STEPS ||
        dy < -MAX_AXIS_STEPS || dy > MAX_AXIS_STEPS ||
        feed_um_s < GANTRY_MIN_FEED_UM_S || feed_um_s > PLANNER_MAX_FEED_UM_S)
    {
        return false;
    }

    uint16_t x = (uint16_t)(dx < 0 ? -dx : dx);
    uint16_t y = (uint16_t)(dy < 0 ? -dy : dy);
    uint16_t major = x > y ? x : y;
    *plan = (MotionPlan){
        .distance = {x, y},
        .total = major,
        .remaining = major,
        .positive_axes = (dx >= 0 ? AXIS_X : 0u) | (dy >= 0 ? AXIS_Y : 0u),
    };
    if (major != 0u)
    {
        /* Convert path feed and acceleration to major-axis step rate. */
        uint32_t length = path_length(x, y, major);
        uint32_t denominator = 1000UL * length;
        uint32_t scale = GANTRY_STEPS_PER_MM * major * RATE_SCALE;
        plan->target_rate_q8 = (uint32_t)((uint64_t)feed_um_s * scale / denominator);
        plan->start_rate_q8 = (uint32_t)((uint64_t)GANTRY_RAMP_START_FEED_UM_S * scale / denominator);
        if (plan->start_rate_q8 == 0u)
        {
            plan->start_rate_q8 = 1u;
        }
        if (plan->target_rate_q8 < plan->start_rate_q8)
        {
            plan->target_rate_q8 = plan->start_rate_q8;
        }
        uint32_t accel_q8 = (uint32_t)((uint64_t)GANTRY_RAMP_ACCEL_MM_S2 * scale / denominator);
        plan->accel_q8_per_ms = (uint16_t)(accel_q8 != 0u ? accel_q8 : 1u);
        plan->rate_q8 = plan->start_rate_q8;
        plan->ticks_to_ramp = RAMP_TICKS;
    }
    return true;
}

static void ramp_rate(MotionPlan *plan)
{
    uint32_t increment = plan->accel_q8_per_ms;
    /* Compare v^2 - v_start^2 with 2*a*remaining to avoid division in the ISR. */
    uint32_t speed = (plan->rate_q8 + RATE_SCALE - 1u) / RATE_SCALE;
    uint32_t start = (plan->start_rate_q8 + RATE_SCALE - 1u) / RATE_SCALE;
    uint32_t acceleration = (increment * 1000UL) / RATE_SCALE;
    if (speed * speed - start * start >= 2u * acceleration * plan->remaining)
    {
        plan->braking = true;
    }
    if (plan->braking)
    {
        uint32_t available = plan->rate_q8 - plan->start_rate_q8;
        plan->rate_q8 -= available < increment ? available : increment;
    }
    else
    {
        uint32_t available = plan->target_rate_q8 - plan->rate_q8;
        plan->rate_q8 += available < increment ? available : increment;
    }
}

uint8_t motion_plan_tick(MotionPlan *plan)
{
    if (plan->remaining == 0u)
    {
        return 0;
    }
    if (--plan->ticks_to_ramp == 0u)
    {
        ramp_rate(plan);
        plan->ticks_to_ramp = RAMP_TICKS;
    }
    plan->phase_q8 += plan->rate_q8;
    if (plan->phase_q8 < PHASE_LIMIT)
    {
        return 0;
    }
    plan->phase_q8 -= PHASE_LIMIT;
    --plan->remaining;

    uint8_t steps = 0;
    for (uint8_t axis = 0; axis < 2u; ++axis)
    {
        plan->error[axis] += plan->distance[axis];
        if (plan->error[axis] >= plan->total)
        {
            plan->error[axis] -= plan->total;
            steps |= (uint8_t)(1u << axis);
        }
    }
    return steps;
}
