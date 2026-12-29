#include "sim_circuit.h"
#include <math.h>

#define TAU 6.2831853071795864769

// State variables are capacitor voltage and inductor current. Solve each
// trapezoidal step implicitly. For RC/RL, v is the output across C/R.
struct state {
    double v, i;
};
static struct state period(struct circuit *s, struct state z, bool drive, bool save) {
    double h = 0.5 / (s->hz * PERIOD);
    double tau = s->type == PATCH_RC ? s->r * s->c : s->l / s->r;
    double k = h / s->c;
    for (unsigned j = 0; j < PERIOD; j++) {
        unsigned next = (j + 1) % PERIOD;
        double input = drive ? s->x[j] + s->x[next] : 0;
        if (save)
            s->y[j] = z.v;
        if (s->type == PATCH_RLC) {
            double loss = h * (s->r + k);
            double i = ((s->l - loss) * z.i + h * (input - 2 * z.v)) / (s->l + loss);
            z.v += k * (i + z.i);
            z.i = i;
        } else {
            z.i = 0;
            z.v = ((tau - h) * z.v + h * input) / (tau + h);
        }
    }
    return z;
}

static double lookup(const double *v, double cycles) {
    double p = (cycles - floor(cycles)) * PERIOD;
    unsigned i = (unsigned)p;
    return v[i % PERIOD] + (p - i) * (v[(i + 1) % PERIOD] - v[i % PERIOD]);
}

void circuit_sample(const struct circuit *s, double cycles, double *x, double *y) {
    *x = lookup(s->x, cycles);
    *y = lookup(s->y, s->type == PATCH_TONE ? cycles * s->y_cycles / s->x_cycles : cycles);
}

void circuit_solve(struct circuit *s) {
    if (s->type == PATCH_TONE) {
        for (int j = 0; j < PERIOD; j++)
            s->y[j] = -0.5 * sin(TAU * ((double)j / PERIOD + s->degrees / 360.0));
    } else {
        // Find the periodic steady state z0 = M*z0 + b, so trigger searches and
        // non-monotonic sampling never depend on the previous call's time.
        struct state a = period(s, (struct state){1, 0}, false, false);
        struct state b = period(s, (struct state){0, 1}, false, false);
        struct state d = period(s, (struct state){0}, true, false);
        double det = (1 - a.v) * (1 - b.i) - b.v * a.i;
        struct state z = {((1 - b.i) * d.v + b.v * d.i) / det, ((1 - a.v) * d.i + a.i * d.v) / det};
        period(s, z, true, true);
    }
    double re[2] = {0}, im[2] = {0};
    s->peak = 0;
    for (int ch = 0; ch < 2; ch++) {
        const double *v = ch ? s->y : s->x;
        double sum = 0, lo = v[0], hi = v[0];
        for (unsigned j = 0; j < PERIOD; j++) {
            double theta = TAU * j / PERIOD;
            re[ch] += v[j] * cos(theta);
            im[ch] -= v[j] * sin(theta);
            sum += v[j] * v[j];
            if (v[j] < lo)
                lo = v[j];
            if (v[j] > hi)
                hi = v[j];
        }
        s->peak = fmax(s->peak, fmax(fabs(lo), fabs(hi)));
        s->rms[ch] = sqrt(sum / PERIOD);
        s->pp[ch] = hi - lo;
    }
    double x = hypot(re[0], im[0]), y = hypot(re[1], im[1]);
    s->valid_phase = x > 1e-8 && y > 1e-8 && (s->type != PATCH_TONE || s->x_cycles == s->y_cycles);
    s->gain = s->valid_phase ? 20 * log10(y / x) : 0;
    s->phase = atan2(im[1] * re[0] - re[1] * im[0], re[1] * re[0] + im[1] * im[0]) * 360 / TAU;
}
