/* PX-1 hardware-in-the-loop target.
 *
 * The only code that knows a host exists. It reads a framed SensorFrame from
 * UART, calls the unmodified firmware, and writes back the four thrusts plus
 * the cycle count the DWT measured for that call.
 *
 * Deliberately board-agnostic: the four hooks below are the entire porting
 * surface. Implement them for ESP32-S2, STM32, or anything else with a UART
 * and a cycle counter, and nothing above changes.
 */
#include "../firmware/px1.hpp"
#include "../firmware/algo.hpp"
#include "crc16.h"
#include <cstring>

/* ---- porting surface: implement these four for the board ---- */
extern "C" {
void     hil_uart_init(uint32_t baud);
int      hil_uart_read(uint8_t *dst, uint32_t n);   /* blocking, returns n or -1 */
void     hil_uart_write(const uint8_t *src, uint32_t n);
uint32_t hil_cycles(void);                          /* free-running cycle count */
}

namespace {

constexpr uint8_t  kSync0 = 0xA5, kSync1 = 0x5A;
constexpr uint8_t  kReq = 0x01, kRsp = 0x02;
// 19 float32 (gyro3 accel3 mag3 agl pos3 vel3 lag sigma_m sigma_v) = 76 bytes,
// plus one byte of pos_valid = 77. Declaring 76 here while reading p[76] was a
// one-byte overrun; the length must cover every byte the parser touches.
constexpr uint32_t kReqPayload = 77;
constexpr uint32_t kRspPayload = 24;

px1::FlightController g_fc;
px1::OccupancyGrid    g_grid;      /* present so --gc-sections keeps the planner */
px1::Planner          g_planner;
px1::Planner::Plan    g_plan;

uint8_t g_rx[4 + kReqPayload + 2];
uint8_t g_tx[4 + kRspPayload + 2];

float rdf(const uint8_t *p) { float v; std::memcpy(&v, p, 4); return v; }
void  wrf(uint8_t *p, float v) { std::memcpy(p, &v, 4); }

/* Hunt for the sync pattern one byte at a time. A framing error costs one
 * frame, not the link - there is no state to resynchronise. */
bool readFrame()
{
    uint8_t b = 0;
    for (;;) {
        if (hil_uart_read(&b, 1) != 1) return false;
        if (b != kSync0) continue;
        if (hil_uart_read(&b, 1) != 1) return false;
        if (b == kSync0) continue;          /* 0xA5 0xA5: keep the second */
        if (b != kSync1) continue;
        break;
    }
    if (hil_uart_read(g_rx, 2) != 2) return false;          /* type, length */
    if (g_rx[0] != kReq || g_rx[1] != kReqPayload) return false;
    const uint32_t n = g_rx[1];
    if (hil_uart_read(g_rx + 2, n + 2) != static_cast<int>(n + 2)) return false;
    const uint16_t want = static_cast<uint16_t>((g_rx[2 + n] << 8) | g_rx[3 + n]);
    return px1_crc16(g_rx, 2 + n) == want;
}

} // namespace

extern "C" int hil_main(void)
{
    hil_uart_init(921600);

    /* Plan once at startup. This is not decoration: without a caller the
     * linker drops the planner and its ~80 KB of pools, and the footprint
     * would describe a build that cannot plan. */
    g_grid.clear();
    g_grid.addBox(-0.25f, -6.0f, 0.0f, 0.25f, 0.5f, 3.0f, 0.25f);
    g_grid.addBox(-0.25f,  1.5f, 0.0f, 0.25f, 6.0f, 3.0f, 0.25f);
    if (g_planner.plan(g_grid, -3.0f, -1.0f, 1.2f, 3.0f, 3.0f, 1.2f, g_plan)
            == px1::Planner::Status::Ok) {
        px1::Planner::shortcut(g_grid, g_plan);
    }

    g_fc.setWaypoint(0.0f, 0.0f, 1.2f, 0.0f);
    g_fc.arm();

    for (;;) {
        if (!readFrame()) continue;
        const uint8_t *p = g_rx + 2;        /* payload starts after type,len */

        px1::SensorFrame s;
        s.gyro  = { rdf(p+0),  rdf(p+4),  rdf(p+8)  };
        s.accel = { rdf(p+12), rdf(p+16), rdf(p+20) };
        s.mag   = { rdf(p+24), rdf(p+28), rdf(p+32) };
        s.agl   =   rdf(p+36);
        s.pos   = { rdf(p+40), rdf(p+44), rdf(p+48) };
        s.vel   = { rdf(p+52), rdf(p+56), rdf(p+60) };
        s.pos_lag_ms  = rdf(p+64);
        s.pos_sigma_m = rdf(p+68);
        s.pos_sigma_v = rdf(p+72);
        s.pos_valid   = p[76] != 0;

        const uint32_t t0 = hil_cycles();
        const px1::FlightController::Output& o = g_fc.tick(s);
        const uint32_t cycles = hil_cycles() - t0;

        g_tx[0] = kSync0; g_tx[1] = kSync1; g_tx[2] = kRsp; g_tx[3] = kRspPayload;
        uint8_t *q = g_tx + 4;
        for (int i = 0; i < px1::kRotors; ++i) wrf(q + 4*i, o.thrust[i]);
        std::memcpy(q + 16, &cycles, 4);
        q[20] = static_cast<uint8_t>(o.mode);
        q[21] = static_cast<uint8_t>(o.faults & 0xFF);
        q[22] = static_cast<uint8_t>(o.sat_count & 0xFF);
        q[23] = 0;
        const uint16_t crc = px1_crc16(g_tx + 2, 2 + kRspPayload);
        g_tx[4 + kRspPayload]     = static_cast<uint8_t>(crc >> 8);
        g_tx[4 + kRspPayload + 1] = static_cast<uint8_t>(crc & 0xFF);
        hil_uart_write(g_tx, 4 + kRspPayload + 2);
    }
}
