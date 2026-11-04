// Unit tests. No framework: a counter and a macro, so the test binary has the
// same dependency footprint as the firmware.
#include "../firmware/px1.hpp"
#include "../firmware/algo.hpp"
#include <cstdio>
#include <cmath>
#include <cstdlib>

using namespace px1;
static int fails = 0, ran = 0;
#define CHECK(cond, ...) do { ++ran; if(!(cond)){ ++fails; \
    std::printf("  FAIL %s:%d  ", __FILE__, __LINE__); std::printf(__VA_ARGS__); \
    std::printf("\n"); } } while(0)

// ---------------------------------------------------------------- mixer
static void test_mixer()
{
    std::printf("mixer\n");
    struct C { float Tt, tx, ty, tz; const char* name; } cases[] = {
        { 7.79f, 0,     0,     0,     "hover"       },
        { 7.79f, 0.10f, 0,     0,     "roll"        },
        { 7.79f, 0,     0.10f, 0,     "pitch"       },
        { 7.79f, 0,     0,     0.02f, "yaw"         },
        { 7.79f, 0.06f,-0.04f, 0.01f, "mixed"       },
        {16.00f, 0.20f, 0.20f, 0,     "high thrust" },
    };
    for (const C& c : cases) {
        const auto r = Mixer::solve(c.Tt, c.tx, c.ty, c.tz);
        float Tt=0, tx=0, ty=0, tz=0;
        for (int i = 0; i < kRotors; ++i) {
            Tt += r.thrust[i];
            tx += Mixer::kRoll [i] * kArmL    * r.thrust[i];
            ty += Mixer::kPitch[i] * kArmL    * r.thrust[i];
            tz += Mixer::kYaw  [i] * kTorqueK * r.thrust[i];
        }
        if (!r.saturated) {
            CHECK(std::fabs(Tt-c.Tt) < 1e-3f, "%s thrust %.4f != %.4f", c.name, Tt, c.Tt);
            CHECK(std::fabs(tx-c.tx) < 1e-4f, "%s roll  %.5f != %.5f", c.name, tx, c.tx);
            CHECK(std::fabs(ty-c.ty) < 1e-4f, "%s pitch %.5f != %.5f", c.name, ty, c.ty);
            CHECK(std::fabs(tz-c.tz) < 1e-5f, "%s yaw   %.6f != %.6f", c.name, tz, c.tz);
        }
        for (int i = 0; i < kRotors; ++i)
            CHECK(r.thrust[i] >= -1e-6f && r.thrust[i] <= kThrustMax+1e-6f,
                  "%s rotor %d = %.3f out of range", c.name, i, r.thrust[i]);
    }
    // the policy claim: moments survive, collective is sacrificed
    const auto r = Mixer::solve(31.0f, 0.5f, 0.0f, 0.0f);
    float tx = 0;
    for (int i = 0; i < kRotors; ++i) tx += Mixer::kRoll[i]*kArmL*r.thrust[i];
    CHECK(r.saturated, "expected saturation flag");
    CHECK(std::fabs(tx - 0.5f) < 1e-4f, "roll sacrificed under saturation: %.4f", tx);
    std::printf("  saturated case kept roll %.4f of 0.5000\n", tx);
}

// ---------------------------------------------------------------- heap
static void test_heap()
{
    std::printf("min-heap\n");
    MinHeap<256> h;
    std::srand(7);
    float keys[200];
    for (int i = 0; i < 200; ++i) {
        keys[i] = float(std::rand() % 10000) * 0.01f;
        CHECK(h.push(keys[i], std::uint16_t(i)), "push %d rejected", i);
    }
    CHECK(h.size() == 200, "size %zu", h.size());
    float prev = -1e30f; int popped = 0;
    MinHeap<256>::Item it;
    while (h.pop(it)) {
        CHECK(it.key >= prev - 1e-6f, "heap order broken: %.3f after %.3f", it.key, prev);
        prev = it.key; ++popped;
    }
    CHECK(popped == 200, "popped %d", popped);
    CHECK(h.empty(), "heap not empty");

    MinHeap<4> small;                        // bounded failure, not overflow
    for (int i = 0; i < 4; ++i) CHECK(small.push(1.0f, 0), "push %d", i);
    CHECK(!small.push(1.0f, 0), "5th push into capacity-4 heap should fail");
    std::printf("  200 random keys pop in sorted order; overflow refused\n");
}

// ---------------------------------------------------------------- grid
static void test_grid()
{
    std::printf("occupancy grid\n");
    static OccupancyGrid g;
    g.clear();
    CHECK(g.occupiedCount() == 0, "cleared grid has %u cells", g.occupiedCount());
    CHECK(g.occupied(-1, 0, 0), "outside the map must read as occupied");
    g.addBox(0.0f, -1.0f, 0.0f, 0.5f, 1.0f, 2.0f, 0.0f);
    const std::uint32_t n = g.occupiedCount();
    CHECK(n > 0, "addBox marked nothing");
    int ix,iy,iz;
    OccupancyGrid::worldToIndex(0.25f, 0.0f, 1.0f, ix,iy,iz);
    CHECK(g.occupied(ix,iy,iz), "box interior not occupied");

    int ax,ay,az,bx,by,bz;
    OccupancyGrid::worldToIndex(-2.0f, 0.0f, 1.0f, ax,ay,az);
    OccupancyGrid::worldToIndex( 2.0f, 0.0f, 1.0f, bx,by,bz);
    CHECK(!g.lineOfSight(ax,ay,az,bx,by,bz), "ray through the wall reported clear");
    OccupancyGrid::worldToIndex(-2.0f, 3.0f, 1.0f, ax,ay,az);
    OccupancyGrid::worldToIndex( 2.0f, 3.0f, 1.0f, bx,by,bz);
    CHECK(g.lineOfSight(ax,ay,az,bx,by,bz), "clear ray reported blocked");
    std::printf("  wall = %u cells; rays blocked through it, clear around it\n", n);
}

// ---------------------------------------------------------------- A*
static OccupancyGrid g_grid;
static Planner       g_planner;
static Planner::Plan g_plan;

static void test_astar()
{
    std::printf("A* planner\n");
    g_grid.clear();

    // empty map: the optimal path is a straight line, so A* length must
    // equal Euclidean distance to within one cell
    auto st = g_planner.plan(g_grid, -3,-3,1.0f, 3,3,1.0f, g_plan);
    CHECK(st == Planner::Status::Ok, "empty-map plan status %d", int(st));
    const float straight = std::sqrt(6.0f*6.0f + 6.0f*6.0f);
    CHECK(std::fabs(g_plan.length - straight) < OccupancyGrid::kRes*1.5f,
          "empty-map length %.3f vs straight %.3f", g_plan.length, straight);
    std::printf("  empty map: %u pts, %.2f m (straight %.2f), expanded %u\n",
                g_plan.count, g_plan.length, straight, g_plan.expanded);

    // wall with a gap: must route through the gap, and every segment of the
    // shortcut path must still be collision free
    g_grid.addBox(-0.25f, -6.0f, 0.0f, 0.25f, 0.5f, 3.0f, 0.0f);
    g_grid.addBox(-0.25f,  1.5f, 0.0f, 0.25f, 6.0f, 3.0f, 0.0f);
    st = g_planner.plan(g_grid, -3,-3,1.0f, 3,3,1.0f, g_plan);
    CHECK(st == Planner::Status::Ok, "wall plan status %d", int(st));
    CHECK(g_plan.length > straight, "detour must be longer than straight line");
    const float detour = g_plan.length;
    const std::uint16_t raw_pts = g_plan.count;

    Planner::shortcut(g_grid, g_plan);
    CHECK(g_plan.count <= raw_pts, "shortcut grew the path");
    CHECK(g_plan.length <= detour + 1e-3f, "shortcut lengthened the path");
    for (std::uint16_t i = 1; i < g_plan.count; ++i) {
        int ax,ay,az,bx,by,bz;
        OccupancyGrid::worldToIndex(g_plan.pts[i-1].x,g_plan.pts[i-1].y,g_plan.pts[i-1].z,ax,ay,az);
        OccupancyGrid::worldToIndex(g_plan.pts[i].x,  g_plan.pts[i].y,  g_plan.pts[i].z,  bx,by,bz);
        CHECK(g_grid.lineOfSight(ax,ay,az,bx,by,bz),
              "shortcut segment %u passes through an obstacle", i);
    }
    std::printf("  wall+gap: %u pts %.2f m -> shortcut %u pts %.2f m, all segments clear\n",
                raw_pts, detour, g_plan.count, g_plan.length);

    // blocked goal and sealed room must fail cleanly, never hang or corrupt
    st = g_planner.plan(g_grid, -3,-3,1.0f, 0.0f,0.0f,1.0f, g_plan);
    CHECK(st == Planner::Status::GoalBlocked, "blocked goal gave status %d", int(st));

    g_grid.clear();
    g_grid.addBox(1.0f,1.0f,0.0f, 3.0f,3.0f,3.0f, 0.0f);   // solid block
    g_grid.addBox(-7.5f,-7.5f,0.0f, 7.5f,-7.0f,3.0f, 0.0f);
    st = g_planner.plan(g_grid, -3,-3,1.0f, 2.0f,2.0f,1.0f, g_plan);
    CHECK(st == Planner::Status::GoalBlocked, "goal inside block gave %d", int(st));
    std::printf("  failure modes return a status, never a hang\n");
}

int main()
{
    test_mixer(); test_heap(); test_grid(); test_astar();
    std::printf("\n%s  %d checks, %d failures\n",
                fails ? "FAILED" : "ALL PASSED", ran, fails);
    return fails != 0;
}
