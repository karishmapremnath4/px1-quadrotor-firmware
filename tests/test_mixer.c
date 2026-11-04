/* Mixer round-trip: feed a thrust+moment demand in, recompute the thrust and
 * moments the four rotors actually produce, and check they match. If this
 * fails the control loops are chasing a wrong plant and no amount of gain
 * tuning will fix it. */
#include "../firmware/px1.h"
#include <stdio.h>
#include <math.h>

static int fails = 0;
static void check(const char *what, float got, float want, float tol)
{
    if (fabsf(got-want) > tol) {
        printf("  FAIL %-22s got %9.4f want %9.4f\n", what, got, want);
        ++fails;
    }
}

int main(void)
{
    const float sx[4]={-1,-1,1,1}, sy[4]={1,-1,1,-1}, sz[4]={-1,1,1,-1};
    struct { float Tt,tx,ty,tz; const char *name; } cases[] = {
        { 7.79f,  0,     0,     0,     "hover, no moment" },
        { 7.79f,  0.10f, 0,     0,     "roll demand"      },
        { 7.79f,  0,     0.10f, 0,     "pitch demand"     },
        { 7.79f,  0,     0,     0.02f, "yaw demand"       },
        { 7.79f,  0.06f,-0.04f, 0.01f, "mixed"            },
        {16.00f,  0.20f, 0.20f, 0,     "high thrust"      },
    };
    for (unsigned c = 0; c < sizeof cases/sizeof cases[0]; ++c) {
        float T[4]; uint8_t sat;
        mixer(cases[c].Tt, cases[c].tx, cases[c].ty, cases[c].tz, T, &sat);
        float Tt=0, tx=0, ty=0, tz=0;
        for (int i=0;i<4;++i) {
            Tt += T[i];
            tx += sx[i]*ARM_L*T[i];
            ty += sy[i]*ARM_L*T[i];
            tz += sz[i]*TORQUE_K*T[i];
        }
        printf("%-20s sat=%u  T=[%5.2f %5.2f %5.2f %5.2f]\n",
               cases[c].name, sat, T[0],T[1],T[2],T[3]);
        if (!sat) {
            check("thrust", Tt, cases[c].Tt, 1e-3f);
            check("roll",   tx, cases[c].tx, 1e-4f);
            check("pitch",  ty, cases[c].ty, 1e-4f);
            check("yaw",    tz, cases[c].tz, 1e-5f);
        }
        for (int i=0;i<4;++i)
            if (T[i] < -1e-6f || T[i] > T_MAX+1e-6f) {
                printf("  FAIL rotor %d out of range: %f\n", i, T[i]); ++fails;
            }
    }

    /* saturation policy: moments must survive even when thrust cannot */
    float T[4]; uint8_t sat;
    mixer(31.0f, 0.5f, 0.0f, 0.0f, T, &sat);
    float tx=0; for (int i=0;i<4;++i) tx += sx[i]*ARM_L*T[i];
    printf("%-20s sat=%u  roll kept %.4f of 0.5000\n", "saturated", sat, tx);
    if (tx < 0.45f) { printf("  FAIL roll moment sacrificed under saturation\n"); ++fails; }

    printf("\n%s (%d failures)\n", fails ? "FAILED" : "all mixer tests passed", fails);
    return fails != 0;
}
