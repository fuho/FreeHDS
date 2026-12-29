#pragma once
#include <stdbool.h>

// Series circuits, ideal voltage drive. R in ohms, L in henries, C in farads.
enum circuit_type { PATCH_RC, PATCH_RL, PATCH_RLC, PATCH_TONE };
enum { PERIOD = 8192 };
struct circuit {
    enum circuit_type type;
    double r, l, c, hz;
    int x_cycles, y_cycles, degrees;
    double x[PERIOD], y[PERIOD];
    double rms[2], pp[2], gain, phase, peak;
    bool valid_phase;
};
void circuit_solve(struct circuit *s);
void circuit_sample(const struct circuit *s, double cycles, double *x, double *y);
