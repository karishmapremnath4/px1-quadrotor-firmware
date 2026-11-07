/* PX-1 on the target.
 *
 * This is the whole on-chip application: construct the flight controller,
 * feed it sensor frames, time each tick with the DWT cycle counter, and hold
 * the worst case. There are no peripheral drivers yet - the sensor frame is
 * synthesised - so what this build proves is narrow and specific:
 *
 *   - every line of the firmware cross-compiles for Cortex-M4 unchanged
 *   - it fits, with the flash and RAM figures below measured not estimated
 *   - one control tick costs N cycles on real instruction timing, rather
 *     than host microseconds scaled by a guess
 *
 * It does not prove the firmware flies on hardware. Nothing here reads a real
 * sensor or drives a real ESC.
 */
#include "../../firmware/px1.hpp"
#include "../../firmware/algo.hpp"

#define DWT_CYCCNT (*(volatile uint32_t*)0xE0001004u)

namespace {

px1::FlightController g_fc;

/* The planner and its map are instantiated here on purpose. Without a target
 * that uses them, --gc-sections drops the whole planner and the ~49 KB node
 * pool with it, and the reported RAM figure would describe a build that
 * cannot plan. An honest footprint has to include what the aircraft needs. */
px1::OccupancyGrid g_grid;
px1::Planner       g_planner;
px1::Planner::Plan g_plan;
volatile int       g_plan_status = -1;
volatile uint32_t  g_plan_cycles = 0;

/* Results left in .bss where a debugger can read them. */
volatile uint32_t g_cycles_last = 0;
volatile uint32_t g_cycles_worst = 0;
volatile uint32_t g_ticks = 0;
volatile float    g_thrust[px1::kRotors] = {0,0,0,0};
volatile uint8_t  g_mode = 0;

/* A synthetic hover frame. Deterministic, so the cycle count is repeatable. */
px1::SensorFrame makeFrame(uint32_t k)
{
    px1::SensorFrame s;
    const float t = static_cast<float>(k) * 0.001f;
    /* a small oscillation so the branches that depend on motion are taken */
    const float w = 0.002f * ((k >> 7) & 1 ? 1.0f : -1.0f);
    s.gyro  = { w, -w, 0.0f };
    s.accel = { 0.02f, -0.01f, 9.81f };
    s.mag   = { 0.5f, 0.0f, 0.0f };
    s.agl   = 1.20f;
    s.pos   = { 0.001f * t, 0.0f, 1.20f };
    s.vel   = { 0.001f, 0.0f, 0.0f };
    s.pos_valid  = ((k % 10) == 0);        /* 100 Hz fix */
    s.pos_lag_ms = 10.0f;
    s.pos_sigma_m = 0.01f;
    s.pos_sigma_v = 0.03f;
    return s;
}

} // namespace

int main(void)
{
    /* one plan at startup, timed, so the planner is real code on the target
     * and its cost is measured rather than scaled from the host */
    g_grid.clear();
    g_grid.addBox(-0.25f, -6.0f, 0.0f, 0.25f, 0.5f, 3.0f, 0.25f);
    g_grid.addBox(-0.25f,  1.5f, 0.0f, 0.25f, 6.0f, 3.0f, 0.25f);
    {
        const uint32_t p0 = DWT_CYCCNT;
        const px1::Planner::Status st =
            g_planner.plan(g_grid, -3.0f, -1.0f, 1.2f, 3.0f, 3.0f, 1.2f, g_plan);
        g_plan_cycles = DWT_CYCCNT - p0;
        g_plan_status = static_cast<int>(st);
        if (st == px1::Planner::Status::Ok) px1::Planner::shortcut(g_grid, g_plan);
    }

    g_fc.setWaypoint(0.0f, 0.0f, 1.2f, 0.0f);
    g_fc.arm();

    for (uint32_t k = 0; ; ++k) {
        const px1::SensorFrame s = makeFrame(k);

        const uint32_t t0 = DWT_CYCCNT;
        const px1::FlightController::Output& o = g_fc.tick(s);
        const uint32_t dt = DWT_CYCCNT - t0;

        g_cycles_last = dt;
        if (dt > g_cycles_worst && k > 16) g_cycles_worst = dt;  /* skip warm-up */
        for (int i = 0; i < px1::kRotors; ++i) g_thrust[i] = o.thrust[i];
        g_mode  = static_cast<uint8_t>(o.mode);
        g_ticks = k;
    }
}
