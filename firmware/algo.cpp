#include "algo.hpp"
#include <cmath>
#include <cstring>

namespace px1 {

// ============================ occupancy grid ============================
void OccupancyGrid::clear() { std::memset(bits_, 0, sizeof bits_); }

void OccupancyGrid::setOccupied(int ix, int iy, int iz, bool occ)
{
    if (ix < 0 || ix >= kNX || iy < 0 || iy >= kNY || iz < 0 || iz >= kNZ) return;
    const std::uint32_t i = idx(ix, iy, iz);
    if (occ) bits_[i >> 5] |=  (1u << (i & 31));
    else     bits_[i >> 5] &= ~(1u << (i & 31));
}

bool OccupancyGrid::occupied(int ix, int iy, int iz) const
{
    // outside the map counts as occupied: the planner must not route the
    // aircraft through space it has no information about
    if (ix < 0 || ix >= kNX || iy < 0 || iy >= kNY || iz < 0 || iz >= kNZ) return true;
    const std::uint32_t i = idx(ix, iy, iz);
    return (bits_[i >> 5] >> (i & 31)) & 1u;
}

bool OccupancyGrid::worldToIndex(float x, float y, float z, int& ix, int& iy, int& iz)
{
    ix = static_cast<int>(std::floor((x - kOriginX) / kRes));
    iy = static_cast<int>(std::floor((y - kOriginY) / kRes));
    iz = static_cast<int>(std::floor((z - kOriginZ) / kRes));
    return ix >= 0 && ix < kNX && iy >= 0 && iy < kNY && iz >= 0 && iz < kNZ;
}

void OccupancyGrid::indexToWorld(int ix, int iy, int iz, float& x, float& y, float& z)
{
    x = kOriginX + (ix + 0.5f) * kRes;
    y = kOriginY + (iy + 0.5f) * kRes;
    z = kOriginZ + (iz + 0.5f) * kRes;
}

void OccupancyGrid::addBox(float x0, float y0, float z0,
                           float x1, float y1, float z1, float pad)
{
    const int ax = static_cast<int>(std::floor((x0 - pad - kOriginX)/kRes));
    const int ay = static_cast<int>(std::floor((y0 - pad - kOriginY)/kRes));
    const int az = static_cast<int>(std::floor((z0 - pad - kOriginZ)/kRes));
    const int bx = static_cast<int>(std::ceil ((x1 + pad - kOriginX)/kRes));
    const int by = static_cast<int>(std::ceil ((y1 + pad - kOriginY)/kRes));
    const int bz = static_cast<int>(std::ceil ((z1 + pad - kOriginZ)/kRes));
    for (int z = az; z <= bz; ++z)
        for (int y = ay; y <= by; ++y)
            for (int x = ax; x <= bx; ++x)
                setOccupied(x, y, z, true);
}

std::uint32_t OccupancyGrid::occupiedCount() const
{
    std::uint32_t n = 0;
    for (std::uint32_t w : bits_) {
        w = w - ((w >> 1) & 0x55555555u);                  // popcount, no builtin
        w = (w & 0x33333333u) + ((w >> 2) & 0x33333333u);
        n += (((w + (w >> 4)) & 0x0F0F0F0Fu) * 0x01010101u) >> 24;
    }
    return n;
}

// 3D supercover line walk (Amanatides-Woo style stepping on integer error
// terms). Walks every cell the segment touches, not just the ones a naive
// Bresenham would visit, so a path cannot squeeze diagonally through a wall.
bool OccupancyGrid::lineOfSight(int x0,int y0,int z0,int x1,int y1,int z1) const
{
    int dx = std::abs(x1-x0), dy = std::abs(y1-y0), dz = std::abs(z1-z0);
    const int sx = x1 > x0 ? 1 : -1, sy = y1 > y0 ? 1 : -1, sz = z1 > z0 ? 1 : -1;
    int x = x0, y = y0, z = z0;

    if (occupied(x,y,z)) return false;

    if (dx >= dy && dx >= dz) {                 // x is the driving axis
        int ey = 2*dy - dx, ez = 2*dz - dx;
        for (int i = 0; i < dx; ++i) {
            if (ey > 0) { y += sy; ey -= 2*dx; }
            if (ez > 0) { z += sz; ez -= 2*dx; }
            ey += 2*dy; ez += 2*dz; x += sx;
            if (occupied(x,y,z)) return false;
        }
    } else if (dy >= dx && dy >= dz) {
        int ex = 2*dx - dy, ez = 2*dz - dy;
        for (int i = 0; i < dy; ++i) {
            if (ex > 0) { x += sx; ex -= 2*dy; }
            if (ez > 0) { z += sz; ez -= 2*dy; }
            ex += 2*dx; ez += 2*dz; y += sy;
            if (occupied(x,y,z)) return false;
        }
    } else {
        int ex = 2*dx - dz, ey = 2*dy - dz;
        for (int i = 0; i < dz; ++i) {
            if (ex > 0) { x += sx; ex -= 2*dz; }
            if (ey > 0) { y += sy; ey -= 2*dz; }
            ex += 2*dx; ey += 2*dy; z += sz;
            if (occupied(x,y,z)) return false;
        }
    }
    return true;
}

// ================================ A* ================================
void Planner::resetIndex()
{
    std::memset(hash_, 0, sizeof hash_);
    used_ = 0;
    open_.clear();
}

// Open addressing, linear probing. Knuth multiplicative hash: cell indices
// are spatially sequential, which clusters badly under a plain modulo.
static inline std::uint32_t mix(std::uint32_t c) { return c * 2654435761u; }

std::uint16_t Planner::find(std::uint32_t cell) const
{
    std::uint32_t s = mix(cell) & (kHashSlots - 1);
    for (std::size_t probe = 0; probe < kHashSlots; ++probe) {
        const std::uint16_t v = hash_[s];
        if (v == 0) return 0xFFFF;                       // empty slot: absent
        if (pool_[v-1].cell == cell) return static_cast<std::uint16_t>(v-1);
        s = (s + 1) & (kHashSlots - 1);
    }
    return 0xFFFF;
}

bool Planner::insert(std::uint32_t cell, std::uint16_t node)
{
    std::uint32_t s = mix(cell) & (kHashSlots - 1);
    for (std::size_t probe = 0; probe < kHashSlots; ++probe) {
        if (hash_[s] == 0) { hash_[s] = static_cast<std::uint16_t>(node + 1); return true; }
        s = (s + 1) & (kHashSlots - 1);
    }
    return false;
}

Planner::Status Planner::plan(const OccupancyGrid& g,
                              float sx, float sy, float sz,
                              float gx, float gy, float gz,
                              Plan& out)
{
    out = Plan{};
    int s0,s1,s2, g0,g1,g2;
    if (!OccupancyGrid::worldToIndex(sx,sy,sz, s0,s1,s2)) return out.status = Status::NoStart,  out.status;
    if (!OccupancyGrid::worldToIndex(gx,gy,gz, g0,g1,g2)) return out.status = Status::NoGoal,   out.status;
    if (g.occupied(s0,s1,s2)) return out.status = Status::StartBlocked, out.status;
    if (g.occupied(g0,g1,g2)) return out.status = Status::GoalBlocked,  out.status;

    resetIndex();

    const std::uint32_t goal_cell =
        static_cast<std::uint32_t>((g2 * OccupancyGrid::kNY + g1) * OccupancyGrid::kNX + g0);

    auto heuristic = [&](int x,int y,int z) {
        const float dx = float(x-g0), dy = float(y-g1), dz = float(z-g2);
        return std::sqrt(dx*dx + dy*dy + dz*dz);     // admissible: edge costs
    };                                                // are true step lengths

    const std::uint32_t start_cell =
        static_cast<std::uint32_t>((s2 * OccupancyGrid::kNY + s1) * OccupancyGrid::kNX + s0);
    pool_[used_] = { start_cell, 0.0f, 0xFFFF, 0 };
    insert(start_cell, used_);
    open_.push(heuristic(s0,s1,s2), used_);
    ++used_; ++out.generated;

    std::uint16_t goal_node = 0xFFFF;

    MinHeap<kMaxNodes*2>::Item it;
    while (open_.pop(it)) {
        Node& cur = pool_[it.node];
        if (cur.closed) continue;                   // stale heap entry
        cur.closed = 1;
        ++out.expanded;

        if (cur.cell == goal_cell) { goal_node = it.node; break; }

        const int cz = int(cur.cell / (OccupancyGrid::kNX * OccupancyGrid::kNY));
        const int rem = int(cur.cell % (OccupancyGrid::kNX * OccupancyGrid::kNY));
        const int cy = rem / OccupancyGrid::kNX;
        const int cx = rem % OccupancyGrid::kNX;
        const float cg = cur.g;

        for (int dz = -1; dz <= 1; ++dz)
        for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx) {
            if (!dx && !dy && !dz) continue;        // 26-connected
            const int nx = cx+dx, ny = cy+dy, nz = cz+dz;
            if (g.occupied(nx,ny,nz)) continue;

            // Refuse to cut a corner the airframe could not fit through:
            // a diagonal step is only legal if its face neighbours are free.
            if (dx && dy && g.occupied(cx+dx, cy, cz) && g.occupied(cx, cy+dy, cz)) continue;
            if (dx && dz && g.occupied(cx+dx, cy, cz) && g.occupied(cx, cy, cz+dz)) continue;
            if (dy && dz && g.occupied(cx, cy+dy, cz) && g.occupied(cx, cy, cz+dz)) continue;

            const float step = std::sqrt(float(dx*dx + dy*dy + dz*dz));
            const std::uint32_t ncell =
                static_cast<std::uint32_t>((nz*OccupancyGrid::kNY + ny)*OccupancyGrid::kNX + nx);
            const float ng = cg + step;

            std::uint16_t h = find(ncell);
            if (h == 0xFFFF) {
                if (used_ >= kMaxNodes) { out.status = Status::PoolExhausted; return out.status; }
                h = used_;
                pool_[h] = { ncell, ng, it.node, 0 };
                if (!insert(ncell, h)) { out.status = Status::PoolExhausted; return out.status; }
                ++used_; ++out.generated;
            } else {
                if (pool_[h].closed || ng >= pool_[h].g) continue;
                pool_[h].g = ng;
                pool_[h].parent = it.node;
            }
            if (!open_.push(ng + heuristic(nx,ny,nz), h)) {
                out.status = Status::HeapExhausted; return out.status;
            }
        }
    }

    if (goal_node == 0xFFFF) { out.status = Status::Unreachable; return out.status; }

    // walk parents back, then reverse in place
    std::uint16_t chain[kMaxPath];
    std::uint16_t n = 0;
    for (std::uint16_t k = goal_node; k != 0xFFFF && n < kMaxPath; k = pool_[k].parent)
        chain[n++] = k;

    out.count = n;
    for (std::uint16_t i = 0; i < n; ++i) {
        const Node& nd = pool_[chain[n-1-i]];
        const int z = int(nd.cell / (OccupancyGrid::kNX*OccupancyGrid::kNY));
        const int r = int(nd.cell % (OccupancyGrid::kNX*OccupancyGrid::kNY));
        OccupancyGrid::indexToWorld(r % OccupancyGrid::kNX, r / OccupancyGrid::kNX, z,
                                    out.pts[i].x, out.pts[i].y, out.pts[i].z);
    }
    out.length = pool_[goal_node].g * OccupancyGrid::kRes;
    out.status = Status::Ok;
    return out.status;
}

// Greedy line-of-sight shortcutting: from each kept waypoint, reach as far
// ahead as a clear straight segment allows. O(n^2) worst case on a path
// capped at 128 points, so bounded at ~16k visibility checks.
void Planner::shortcut(const OccupancyGrid& g, Plan& p)
{
    if (p.count < 3) return;
    Waypoint keep[kMaxPath];
    std::uint16_t k = 0;
    std::uint16_t i = 0;
    keep[k++] = p.pts[0];

    while (i + 1 < p.count) {
        std::uint16_t best = static_cast<std::uint16_t>(i + 1);
        int ax,ay,az;
        OccupancyGrid::worldToIndex(p.pts[i].x, p.pts[i].y, p.pts[i].z, ax,ay,az);
        for (std::uint16_t j = static_cast<std::uint16_t>(p.count - 1); j > i + 1; --j) {
            int bx,by,bz;
            OccupancyGrid::worldToIndex(p.pts[j].x, p.pts[j].y, p.pts[j].z, bx,by,bz);
            if (g.lineOfSight(ax,ay,az, bx,by,bz)) { best = j; break; }
        }
        keep[k++] = p.pts[best];
        i = best;
        if (k >= kMaxPath) break;
    }

    float len = 0;
    for (std::uint16_t a = 1; a < k; ++a) {
        const float dx = keep[a].x-keep[a-1].x, dy = keep[a].y-keep[a-1].y, dz = keep[a].z-keep[a-1].z;
        len += std::sqrt(dx*dx+dy*dy+dz*dz);
    }
    for (std::uint16_t a = 0; a < k; ++a) p.pts[a] = keep[a];
    p.count  = k;
    p.length = len;
}

} // namespace px1
