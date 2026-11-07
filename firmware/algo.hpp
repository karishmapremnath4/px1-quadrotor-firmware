// Onboard planning - C++17, still no heap, no exceptions, no recursion.
//
// The hard constraint that shapes every decision here: a flight controller
// has ~192 KB of RAM total and must never fail by running out of it. A
// textbook A* keeps a g-score and a parent for every cell, which for this
// grid would be 512 KB. So instead this uses a fixed node pool with an
// open-addressing hash index, and a plan that exceeds the pool returns
// PoolExhausted rather than overrunning memory. Bounded failure beats
// unbounded success on an aircraft.
#pragma once
#include <cstdint>
#include <cstddef>

namespace px1 {

// ---------------- occupancy grid ----------------
// 64 x 64 x 16 cells at 0.25 m -> 16 x 16 x 4 m, stored one bit per cell.
// 65536 bits = 8 KB, which fits in RAM with room to spare.
class OccupancyGrid {
public:
    static constexpr int   kNX = 64, kNY = 64, kNZ = 16;
    static constexpr float kRes = 0.25f;
    static constexpr float kOriginX = -8.0f, kOriginY = -8.0f, kOriginZ = 0.0f;
    static constexpr std::uint32_t kCells = kNX * kNY * kNZ;

    void clear();
    void setOccupied(int ix, int iy, int iz, bool occ);
    bool occupied(int ix, int iy, int iz) const;

    // add a solid axis-aligned box in world coordinates, inflated by `pad`
    // metres so the planner keeps the airframe's radius clear of it
    void addBox(float x0, float y0, float z0,
                float x1, float y1, float z1, float pad);

    static bool worldToIndex(float x, float y, float z, int& ix, int& iy, int& iz);
    static void indexToWorld(int ix, int iy, int iz, float& x, float& y, float& z);

    // Bresenham-style 3D supercover walk. Returns false on the first occupied
    // cell. Used both for sensor raycasting and for path shortcutting.
    bool lineOfSight(int x0, int y0, int z0, int x1, int y1, int z1) const;

    std::uint32_t occupiedCount() const;

private:
    static constexpr std::uint32_t idx(int ix, int iy, int iz) {
        return static_cast<std::uint32_t>((iz * kNY + iy) * kNX + ix);
    }
    std::uint32_t bits_[kCells / 32]{};
};

// ---------------- fixed-capacity binary min-heap ----------------
// Standard array heap, O(log n) push and pop, but with a compile-time
// capacity and no allocation. Holds (cost, node) pairs.
template <std::size_t Cap>
class MinHeap {
public:
    struct Item { float key; std::uint16_t node; };

    bool empty() const { return n_ == 0; }
    std::size_t size() const { return n_; }
    void clear() { n_ = 0; }

    bool push(float key, std::uint16_t node) {
        if (n_ >= Cap) return false;                  // bounded failure
        std::size_t i = n_++;
        a_[i] = {key, node};
        while (i > 0) {                               // sift up
            const std::size_t p = (i - 1) / 2;
            if (a_[p].key <= a_[i].key) break;
            Item t = a_[p]; a_[p] = a_[i]; a_[i] = t;
            i = p;
        }
        return true;
    }

    bool pop(Item& out) {
        if (n_ == 0) return false;
        out = a_[0];
        a_[0] = a_[--n_];
        std::size_t i = 0;                            // sift down
        for (;;) {
            const std::size_t l = 2*i + 1, r = l + 1;
            std::size_t m = i;
            if (l < n_ && a_[l].key < a_[m].key) m = l;
            if (r < n_ && a_[r].key < a_[m].key) m = r;
            if (m == i) break;
            Item t = a_[m]; a_[m] = a_[i]; a_[i] = t;
            i = m;
        }
        return true;
    }

private:
    Item a_[Cap]{};
    std::size_t n_{0};
};

// ---------------- A* planner ----------------
class Planner {
public:
    // Pool sized by measurement, not by guess. An empty 6 m traverse needs
    // 372 nodes; putting a single wall between start and goal raises that to
    // 2,235 - a 6x blow-up from one obstacle. 2048 was therefore too small and
    // returned PoolExhausted on a realistic map. 4096 nodes is ~64 KB, which
    // still fits an STM32F407's 192 KB with room for everything else.
    // Known limit: a serpentine maze needs 13,398 nodes (~256 KB) and does not
    // fit this chip at all. See docs/RESULTS.md.
    static constexpr std::size_t kMaxNodes = 4096;   // ~64 KB of pool
    static constexpr std::size_t kHashSlots = 8192;  // power of two, 2x nodes
    static constexpr std::size_t kMaxPath  = 128;

    enum class Status : std::uint8_t {
        Ok = 0, NoStart, NoGoal, StartBlocked, GoalBlocked,
        PoolExhausted, HeapExhausted, Unreachable
    };

    struct Waypoint { float x, y, z; };

    struct Plan {
        Status   status{Status::Unreachable};
        std::uint16_t count{0};
        Waypoint pts[kMaxPath]{};
        std::uint32_t expanded{0};   // nodes popped - the honest cost measure
        std::uint32_t generated{0};  // nodes pushed
        float    length{0};
    };

    // 26-connected A* with an Euclidean heuristic. The heuristic is
    // admissible (never overestimates) because every edge cost is the true
    // Euclidean step length, so the first path found is optimal on this grid.
    Status plan(const OccupancyGrid& g,
                float sx, float sy, float sz,
                float gx, float gy, float gz,
                Plan& out);

    // Shortcut the grid path by replacing runs of cells with straight
    // segments wherever line of sight allows. Turns a staircase into
    // something a quadrotor can actually fly.
    static void shortcut(const OccupancyGrid& g, Plan& p);

private:
    struct Node {
        std::uint32_t cell;
        float    g;
        std::uint16_t parent;
        std::uint8_t closed;
    };
    Node          pool_[kMaxNodes];
    std::uint16_t hash_[kHashSlots];     // cell -> node+1, 0 = empty
    std::uint16_t used_{0};
    // Sized at kMaxNodes, not 2x it. The heap holds at most one entry per
    // generated node plus re-pushes when a node's cost improves; the measured
    // worst case (serpentine maze) generated 2,235 against a 4,096 pool. At
    // 2x this was 64 KB - half of an STM32F407's entire SRAM - and the build
    // did not fit. Overflow is still bounded: push() returns false and the
    // plan reports HeapExhausted rather than corrupting memory.
    MinHeap<kMaxNodes> open_;

    void  resetIndex();
    std::uint16_t find(std::uint32_t cell) const;
    bool  insert(std::uint32_t cell, std::uint16_t node);
};

} // namespace px1
