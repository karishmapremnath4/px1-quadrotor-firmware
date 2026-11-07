// C ABI shim so the host harness can drive the firmware over ctypes.
//
// This file is the ONLY place that knows a host exists. It contains no logic -
// it marshals flat float arrays into the firmware's types and back, so the
// firmware itself stays free of any trace of the simulator.
#include "px1.hpp"
#include "algo.hpp"
#include <cstring>

namespace {
px1::FlightController g_fc;
px1::Planner          g_planner;     // ~40 KB of pools; file-scope, never on the stack
px1::OccupancyGrid    g_grid;
px1::Planner::Plan    g_plan;
}

extern "C" {

void px1_reset(void)
{
    g_fc = px1::FlightController();
    g_grid.clear();
}

void px1_arm(void)                                     { g_fc.arm(); }
void px1_set_estimator(int mode)                       { g_fc.setEstimator(mode); }
// test hooks for inner-loop frequency sweeps; never used in flight
void px1_override_tilt(float roll, float pitch) { g_fc.controllerMut().overrideTilt(roll, pitch); }
void px1_clear_override(void)                   { g_fc.controllerMut().clearOverride(); }
void px1_land(void)                                    { g_fc.land(); }
void px1_waypoint(float x, float y, float z, float yaw){ g_fc.setWaypoint(x, y, z, yaw); }

// in  [17]: gyro(3) accel(3) mag(3) agl pos(3) vel(3) pos_valid
// out [18]: thrust(4) mode faults armed sat_count rpy(3) bias(3) tilt_deg collective
void px1_tick(const float* in, float* out)
{
    px1::SensorFrame s;
    s.gyro  = {in[0],  in[1],  in[2]};
    s.accel = {in[3],  in[4],  in[5]};
    s.mag   = {in[6],  in[7],  in[8]};
    s.agl   =  in[9];
    s.pos   = {in[10], in[11], in[12]};
    s.vel   = {in[13], in[14], in[15]};
    s.pos_valid = in[16] != 0.0f;
    s.pos_lag_ms  = in[17];
    s.pos_sigma_m = in[18];
    s.pos_sigma_v = in[19];

    const px1::FlightController::Output& o = g_fc.tick(s);
    const px1::State& st = g_fc.state();

    for (int i = 0; i < px1::kRotors; ++i) out[i] = o.thrust[i];
    out[4]  = static_cast<float>(o.mode);
    out[5]  = static_cast<float>(o.faults);
    out[6]  = o.armed ? 1.0f : 0.0f;
    out[7]  = static_cast<float>(o.sat_count);
    out[8]  = st.rpy.x;  out[9]  = st.rpy.y;  out[10] = st.rpy.z;
    out[11] = st.gyro_bias.x; out[12] = st.gyro_bias.y; out[13] = st.gyro_bias.z;
    float ct = std::cos(st.rpy.x) * std::cos(st.rpy.y);
    if (ct >  1.0f) ct =  1.0f;
    if (ct < -1.0f) ct = -1.0f;
    out[14] = std::acos(ct) * 57.2957795f;          // tilt, degrees
    out[15] = o.sp_pos.x; out[16] = o.sp_pos.y; out[17] = o.sp_pos.z;
    const px1::Vec3 ts = g_fc.controller().tiltSetpoint();
    out[18] = ts.x;                                  // roll setpoint, rad
    out[19] = ts.y;                                  // pitch setpoint, rad
    out[20] = g_fc.controller().collective();        // commanded total thrust, N
    out[21] = st.pos.x; out[22] = st.pos.y; out[23] = st.pos.z;   // what the loops see
    out[24] = st.vel.x; out[25] = st.vel.y; out[26] = st.vel.z;
#ifdef PX1_WITH_POSEST
    const px1::PosEstimator& e = g_fc.estimator();
    out[27] = e.bias().x;      out[28] = e.bias().y;      out[29] = e.bias().z;
    out[30] = e.lastInnovP().x; out[31] = e.lastInnovP().y;
    out[32] = e.lastInnovV().x; out[33] = e.lastInnovV().y;
    out[34] = e.lastCorrP().x;  out[35] = e.lastCorrP().y;
#else
    for (int i = 27; i <= 35; ++i) out[i] = 0.0f;
#endif
    out[36] = g_fc.kf().lastNis();
    out[37] = static_cast<float>(g_fc.kf().rejected());
}

// obstacles: n boxes of 6 floats (x0,y0,z0,x1,y1,z1), inflated by pad metres
void px1_map_reset(void) { g_grid.clear(); }

void px1_map_add_box(float x0,float y0,float z0,float x1,float y1,float z1,float pad)
{
    g_grid.addBox(x0,y0,z0, x1,y1,z1, pad);
}

unsigned px1_map_occupied(void) { return g_grid.occupiedCount(); }

// returns the Planner::Status as an int; waypoints written into pts as xyz triples
int px1_plan(float sx,float sy,float sz, float gx,float gy,float gz,
             int shortcut, float* pts, int max_pts, int* count,
             float* length, unsigned* expanded, unsigned* generated)
{
    const px1::Planner::Status st =
        g_planner.plan(g_grid, sx,sy,sz, gx,gy,gz, g_plan);
    if (st == px1::Planner::Status::Ok && shortcut)
        px1::Planner::shortcut(g_grid, g_plan);

    const int n = (g_plan.count < max_pts) ? g_plan.count : max_pts;
    for (int i = 0; i < n; ++i) {
        pts[3*i+0] = g_plan.pts[i].x;
        pts[3*i+1] = g_plan.pts[i].y;
        pts[3*i+2] = g_plan.pts[i].z;
    }
    *count     = n;
    *length    = g_plan.length;
    *expanded  = g_plan.expanded;
    *generated = g_plan.generated;
    return static_cast<int>(st);
}

} // extern "C"
