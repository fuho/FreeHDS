#include "sim_circuit.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#define TAU 6.2831853071795864769

int main(void) {
    static struct circuit s = {.r = 100, .l = 0.01, .c = 1e-6, .hz = 10000 / TAU};
    for (int i = 0; i < PERIOD; i++)
        s.x[i] = sin(TAU * i / PERIOD) + 0.3;
    for (int kind = PATCH_RC; kind <= PATCH_RLC; kind++) {
        s.type = kind;
        for (int n = -3; n <= 3; n++) {
            double k = pow(10, n);
            s.hz = 10000 / TAU * k;
            circuit_solve(&s);
            double real = kind == PATCH_RLC ? 1 - k * k : 1;
            double gain = -20 * log10(hypot(real, k));
            assert(s.valid_phase && fabs(s.gain - gain) < 0.001);
            assert(fabs(s.phase + atan2(k, real) * 360 / TAU) < 0.001);
            assert(fabs(s.rms[1] - sqrt(0.09 + 0.5 / (real * real + k * k))) < 0.00001);
        }
    }
    s.type = PATCH_TONE;
    s.x_cycles = 2;
    s.y_cycles = 3;
    s.degrees = 90;
    circuit_solve(&s);
    assert(!s.valid_phase);
    double x, y;
    circuit_sample(&s, -1, &x, &y);
    assert(fabs(x - 0.3) < 1e-9 && fabs(y - 0.5) < 1e-9);
    circuit_sample(&s, 2, &x, &y);
    assert(fabs(x - 0.3) < 1e-9 && fabs(y + 0.5) < 1e-9);
    s.y_cycles = s.x_cycles;
    for (int i = 0; i < PERIOD; i++)
        s.x[i] = -0.5 * sin(TAU * i / PERIOD);
    circuit_solve(&s);
    assert(s.valid_phase && fabs(s.phase - 90) < 1e-6 && fabs(s.gain) < 1e-6);
    puts("RC, RL, RLC gain, phase, RMS and two-tone period checks passed");
}
