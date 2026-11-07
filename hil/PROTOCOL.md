# PX-1 hardware-in-the-loop protocol

MuJoCo runs the physics on the host. The dev board runs the **real firmware**,
unmodified. They exchange one frame per control tick over UART.

```
   host (MuJoCo)                         target (dev board)
   ------------                          ------------------
   read sensors from sim  ---- REQ ---->  px1_tick()
   step physics 2x 0.5ms  <--- RSP -----  4 thrusts + cycle count
```

The firmware is not aware any of this exists. `hil_main` is the only new code
on the target, and it does nothing but frame the same `SensorFrame` the host
harness already builds.

## Why this is worth doing

Everything measured so far is host timing scaled by a guess. This replaces the
guess with the chip's own cycle counter, and makes "runs on silicon at 1 kHz"
a statement of fact rather than an inference from a cross-compile.

## Framing

Both directions use the same envelope. Fixed length, no delimiters to escape,
no dynamic allocation anywhere.

| offset | bytes | field |
|---|---|---|
| 0 | 2 | sync `0xA5 0x5A` |
| 2 | 1 | type: `0x01` REQ, `0x02` RSP |
| 3 | 1 | payload length |
| 4 | n | payload |
| 4+n | 2 | CRC-16/CCITT over type, length and payload |

**REQ payload, 77 bytes** - exactly the `SensorFrame` the firmware already
takes: 19 little-endian float32 followed by one uint8.

```
gyro[3] accel[3] mag[3] agl pos[3] vel[3] pos_lag_ms pos_sigma_m pos_sigma_v
   = 19 floats = 76 bytes
pos_valid(u8) at offset 76
```

**RSP payload, 24 bytes**:

```
thrust[4] (float32)   cycles(u32)   mode(u8) faults(u16) sat_count(u16) pad
```

## Timing

At 1 kHz a frame pair is 105 bytes. At 921,600 baud that is about 1.1 ms of
wire time, which does not fit a 1 ms tick. Two options, both honest:

1. **Run the loop at 500 Hz on the wire** and have the target tick twice per
   frame, holding the sensor frame. The control loop still runs at 1 kHz on
   the target; only the exchange is halved.
2. **Run wall-clock slower than real time.** The host does not have to run at
   1x. Cycle counts are unaffected - they measure the chip, not the clock.

Option 2 is the default. The number being measured is cycles per tick, and
that is independent of how fast the host feeds frames.

## What this proves, and what it does not

**Proves:** the firmware executes on real silicon, at a real clock, with real
instruction timing; the cycle count per tick is measured; the closed loop is
stable with a physical link and its latency in the path.

**Does not prove:** anything about real sensors, real ESCs, vibration, EMI,
or power. No peripheral is read. The sensors are still MuJoCo's.
