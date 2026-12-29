// Behavioral FreeHDS custom FPGA simulator implementing the fh_regs.vh / scope_hw_fh.c
// register map, dual-channel synthetic signal source, AWG loopback, trigger/record memory,
// measurements, frequency counters, hardware reference slots, persistence, and LCD compositor.
#include "sim_fpga.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board.h"
#include "fpga.h"
#include "lcd.h"
#include "gen.h"
#include "scope_hw.h"
#include "ui/gfx.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Register indexes (matching scope_hw_fh.c and gateware/rtl/fh_regs.vh)
enum {
    R_ID0 = 0x00,
    R_LCD_DATA = 0x01,
    R_LCD_WRITE = 0x02,
    R_LAYERS = 0x03,
    R_ID1 = 0x04,
    R_VERSION = 0x05,
    R_BUILD0 = 0x06,
    R_BUILD1 = 0x07,
    R_STATUS = 0x08,
    R_SCRATCH = 0x09,
    R_UNLOCK = 0x0C,
    R_OPEN = 0x0D,
    R_RESET_KEY = 0x0E,

    R_ACQ_CMD = 0x10,
    R_ACQ_MODE = 0x11,
    R_ACQ_DIV0 = 0x12,
    R_ACQ_DIV1 = 0x13,
    R_ACQ_PRE = 0x14,
    R_ACQ_POST = 0x15,
    R_ACQ_WAIT0 = 0x16,
    R_ACQ_WAIT1 = 0x17,
    R_ACQ_SHIFT = 0x18,
    R_ACQ_RECORDS = 0x19,
    R_ACQ_STATUS = 0x1A,
    R_ACQ_FRAC = 0x1B,
    R_ACQ_SUB0 = 0x1C,
    R_ACQ_SUB1 = 0x1D,
    R_ACQ_COUNT0 = 0x1E,
    R_ACQ_COUNT1 = 0x1F,
    R_ACQ_DELAY0 = 0x20,
    R_ACQ_DELAY1 = 0x21,
    R_ACQ_PLACE = 0x22,

    R_SEG_SETUP = 0x23,
    R_SEG_DONE = 0x24,
    R_SEG_FIRST = 0x25,
    R_SEG_PLACE = 0x26,
    R_SEG_SHOW = 0x27,
    R_AVG_SHIFT = 0x28,
    R_SEG_COUNT0 = 0x2A,
    R_SEG_COUNT1 = 0x2B,

    R_TRG_MODE = 0x30,
    R_TRG_LEVEL = 0x31,
    R_TRG_HYST = 0x32,
    R_TRG_LEVEL2 = 0x33,
    R_TRG_COND = 0x34,
    R_TRG_T1_0 = 0x35,
    R_TRG_T1_1 = 0x36,
    R_TRG_T2_0 = 0x37,
    R_TRG_T2_1 = 0x38,
    R_TRG_HOLD0 = 0x39,
    R_TRG_HOLD1 = 0x3A,
    R_TRG_COUNT = 0x3B,
    R_TRIG_OUT = 0x3C,
    R_TRIG_OUT_WIDTH = 0x3D,
    R_TRG_GEN_DELAY = 0x3E,
    R_TRG_SERIAL = 0x3F,

    R_READY = 0x49,

    R_ADC_CLOCK = 0x50,
    R_ADC_DATA = 0x51,
    R_ADC_PHASE = 0x53,
    R_GEN_RANGE = 0x54,
    R_GEN_OFFSET = 0x56,
    R_GEN_ZERO = 0x57,
    R_GEN_AMP = 0x5B,

    R_FE_ATT = 0x60,
    R_FE_LINES = 0x61,
    R_FE_POS1 = 0x62,
    R_FE_POS2 = 0x63,
    R_VRT_TRIM_A = 0x64,
    R_VRT_TRIM_B = 0x65,
    R_VRT_OFFSET = 0x66,
    R_VRT_CLIP = 0x67,
    R_VRT_POS = 0x68,

    R_RD_POS = 0x70,
    R_RD_DATA = 0x71,

    R_GEN_STEP0 = 0x80,
    R_GEN_STEP1 = 0x81,
    R_GEN_STEP2 = 0x82,
    R_GEN_TABLE_RST = 0x83,
    R_GEN_TABLE = 0x84,
    R_GEN_HIGH0 = 0x85,
    R_GEN_HIGH1 = 0x86,
    R_GEN_HIGH2 = 0x87,
    R_GEN_LOW0 = 0x88,
    R_GEN_LOW1 = 0x89,
    R_GEN_LOW2 = 0x8A,
    R_GEN_ENGINE = 0x8B,
    R_GEN_ON = 0x90,

    R_MEAS_SEQ = 0x91,
    R_MEAS_IDX = 0x92,
    R_MEAS_DATA = 0x93,
    R_POINTS_IDX = 0x94,
    R_POINTS_DATA = 0x95,
    R_FREQ_GATE = 0x96,
    R_FREQ_LEVEL = 0x97,

    R_METER = 0xAA,
    R_BUZZER = 0xAB,
    R_BACKLIGHT = 0xAD,
    R_GEN_OFF = 0xB8,

    R_TRACE_CTRL = 0xD0,
    R_TRACE_START0 = 0xD1,
    R_TRACE_STEP = 0xD2,
    R_TRACE_START1 = 0xD3,
    R_TRACE_GAIN_A = 0xD4,
    R_TRACE_GAIN_B = 0xD5,
    R_TRACE_POS_A = 0xD6,
    R_TRACE_POS_B = 0xD7,
    R_TRACE_STEP_FINE = 0xD8,
    R_REF_SHOW = 0xD9,
    R_REF_IDX = 0xDA,
    R_REF_DATA = 0xDB,
    R_TRACE_PERSIST = 0xDC,
    R_TRACE_INTERP = 0xDD,
};

#define RING_WORDS 32768U
#define COLS 300U
#define LCD_BYTES (SIM_LCD_W * SIM_LCD_H / 2)
#define MEAS_WORDS 27U
#define GRID_X 10
#define GRID_Y 19
#define GRID_W 302
#define GRID_H 202
#define COL_X0 11
#define CENTRE_Y 120
#define POINTS_NONE 0x807FU
#define REF_NONE 0xFF00U

// ACQ_STATUS bits
#define ST_IDLE 0U
#define ST_ARMED 3U
#define ST_AFTER 4U
#define ST_DONE 5U
#define ST_READY 8U
#define ST_REAL 0x10U

// ACQ_MODE bits
#define MODE_ONE 1U
#define MODE_ILV 2U
#define MODE_PEAK 4U
#define MODE_AUTO 0x10U
#define MODE_HRES 0x20U
#define MODE_ROLL 0x40U
#define MODE_REPEAT 0x80U
#define MODE_SEG 0x100U
#define MODE_AVG 0x200U

// TRACE_CTRL bits
#define CTRL_CH1 1U
#define CTRL_CH2 2U
#define CTRL_GRID 4U
#define CTRL_HOLD 8U
#define CTRL_PASS 0x10U
#define CTRL_DRAWN 0x40U
#define CTRL_LIVE 0x80U
#define CTRL_GATHER 0x100U

// Reverse lookup of stock 0x58 gain code -> V/div in mV (matching src/scope.c ranges[])
static double fe_vdiv_mv(uint16_t att_bit, uint16_t gain_code) {
    if (!att_bit) {
        switch (gain_code & 7U) {
        case 3: return 10.0;
        case 0: return 20.0;
        case 2: return 50.0;
        case 6: return 100.0;
        case 4: return 200.0;
        default: return 100.0;
        }
    } else {
        switch (gain_code & 7U) {
        case 3: return 500.0;
        case 0: return 1000.0;
        case 1: return 2000.0;
        case 6: return 5000.0;
        case 4: return 10000.0;
        default: return 1000.0;
        }
    }
}

static struct {
    uint16_t reg[256];
    uint16_t mem[RING_WORDS];
    uint8_t ui_frame[LCD_BYTES];
    uint32_t ui_pos;
    bool ui_writing;
    uint16_t palette[14];
    uint16_t backlight;

    bool unlocked;
    uint16_t open_mask;
    uint16_t layers;

    // Generator
    uint16_t gen_table[8192];
    uint16_t gen_pos;
    uint64_t gen_step;
    uint64_t gen_half_hi, gen_half_lo;

    // Reference slots (2 hardware slots x 300 columns)
    uint16_t ref_data[2][COLS];
    uint16_t ref_idx;
    uint16_t ref_show;

    // Readout
    uint16_t rd_pos;
    bool rd_raw;

    // Acquisition state
    enum sim_signal_preset preset;
    bool running;
    bool waiting_next;
    bool has_record;
    bool real_trig;
    bool rolled_once;
    uint16_t acq_state;
    uint16_t acq_mode;
    uint32_t acq_div;
    uint32_t acq_pre, acq_post;
    uint16_t acq_shift;
    uint16_t records;
    uint32_t roll_count;
    uint32_t acq_sub;
    uint16_t acq_frac;
    int16_t acq_place;
    uint32_t cap_start_ms;
    uint32_t last_cap_ms;
    uint32_t last_frame_ms;
    uint32_t cap_seq;
    double sim_time_s;
    double roll_time_s;
    uint32_t rng;

    // Recorded capture format (so readout/trace match what was captured)
    uint32_t rec_len;
    bool rec_one, rec_ilv, rec_peak, rec_hres, rec_roll, rec_avg;
    uint32_t rec_div;
    uint8_t rec_shift;
    uint16_t rec_filter;
    uint32_t rec_pre;
    uint16_t rec_avg_count;
    uint8_t rec_seg_held, rec_seg_newest;
    uint32_t rec_seg_count;

    // Active trace view (latched on TRACE_CTRL write)
    uint16_t trc_ctrl_w, trc_ctrl;
    uint32_t trc_start_w, trc_start;
    uint32_t trc_step_w, trc_step;
    uint16_t trc_gain_w[2], trc_gain[2];
    int16_t trc_pos_w[2], trc_pos[2];
    uint16_t trc_interp_w, trc_interp;
    bool trc_drawn;

    // Points & measurements
    uint16_t points[2][COLS];
    uint16_t points_idx;
    uint16_t meas_seq;
    uint16_t meas_idx;
    uint16_t meas_buf[2][MEAS_WORDS];
    int16_t fmax[2], fmin[2];
    bool fext_valid;
    uint32_t ctr_edges[2], ctr_clocks[2];
    uint16_t ctr_seq[2];
    uint16_t freq_gate;

    // Rendered column spans for display compositor (screen y top/bottom in 0..239)
    int16_t col_top[2][COLS], col_bot[2][COLS];
    bool col_valid[2][COLS];
    int16_t persist_top[2][COLS], persist_bot[2][COLS];
    bool persist_valid[2][COLS];
    bool persist_on;
} S;

static uint32_t next_rng(void) {
    S.rng ^= S.rng << 13;
    S.rng ^= S.rng >> 17;
    S.rng ^= S.rng << 5;
    return S.rng;
}

static double rand_norm(void) {
    return ((double)(next_rng() & 0xFFFFU) / 32768.0) - 1.0;
}

static uint32_t u32_rd(uint8_t lo) { return S.reg[lo] | ((uint32_t)S.reg[lo + 1] << 16); }

// ---- Synthetic signal generators (in Volts at the BNC) ----

static void uart_build_bits(uint8_t *bits, unsigned *len) {
    static const char msg[] = "FreeHDS HDS272S\r\n";
    unsigned k = 0;
    for (unsigned i = 0; i < 16; i++) bits[k++] = 1; // idle high
    for (unsigned i = 0; msg[i]; i++) {
        uint8_t ch = (uint8_t)msg[i];
        bits[k++] = 0; // start
        for (int b = 0; b < 8; b++) bits[k++] = (ch >> b) & 1U;
        bits[k++] = 1; // stop
    }
    for (unsigned i = 0; i < 20; i++) bits[k++] = 1;
    *len = k;
}

static void i2c_push_byte(uint8_t *sda, uint8_t *scl, unsigned *k, uint8_t byte, bool nack) {
    for (int b = 7; b >= 0; b--) {
        uint8_t v = (byte >> b) & 1U;
        sda[*k] = v; scl[*k] = 0; (*k)++;
        sda[*k] = v; scl[*k] = 1; (*k)++;
        sda[*k] = v; scl[*k] = 1; (*k)++;
        sda[*k] = v; scl[*k] = 0; (*k)++;
    }
    uint8_t a = nack ? 1U : 0U;
    sda[*k] = a; scl[*k] = 0; (*k)++;
    sda[*k] = a; scl[*k] = 1; (*k)++;
    sda[*k] = a; scl[*k] = 1; (*k)++;
    sda[*k] = a; scl[*k] = 0; (*k)++;
}

static void i2c_build_wave(uint8_t *sda, uint8_t *scl, unsigned *len) {
    unsigned k = 0;
    for (unsigned i = 0; i < 12; i++) { sda[k] = 1; scl[k] = 1; k++; }
    // START
    sda[k] = 0; scl[k] = 1; k++;
    sda[k] = 0; scl[k] = 0; k++;
    i2c_push_byte(sda, scl, &k, (0x50U << 1) | 0U, false); // addr 0x50 write ACK
    i2c_push_byte(sda, scl, &k, 0xDE, false);
    i2c_push_byte(sda, scl, &k, 0xAD, true);
    // STOP
    sda[k] = 0; scl[k] = 0; k++;
    sda[k] = 0; scl[k] = 1; k++;
    sda[k] = 1; scl[k] = 1; k++;
    for (unsigned i = 0; i < 16; i++) { sda[k] = 1; scl[k] = 1; k++; }
    *len = k;
}

static uint8_t uart_bits[512];
static unsigned uart_nbits;
static uint8_t i2c_sda[512], i2c_scl[512];
static unsigned i2c_nsteps;

static double gen_freq_hz_calc(void) {
    uint16_t eng = S.reg[R_GEN_ENGINE] & 0xFU;
    if (eng == 1) {
        double half = (double)S.gen_half_lo + 10.0;
        if (half < 1.0) half = 1.0;
        return 125e6 / (2.0 * half);
    }
    return (double)S.gen_step * (125e6 / (double)(1ULL << 48));
}

static struct circuit patch = {.type=PATCH_RC, .r=1000, .l=0.01, .c=150e-9,
                               .x_cycles=2, .y_cycles=3, .degrees=90};
static bool patch_dirty = true, xy;

void sim_xy_set(bool on) { xy = on; }
bool sim_xy(void) { return xy; }

// Use ideal requested open-circuit levels. The DAC codes depend on calibration
// and frequency compensation and cannot be inverted with a fixed gain/offset.
static double awg_sample(unsigned idx) {
    if (!S.reg[R_GEN_ON]) return 0;
    uint16_t code = (S.reg[R_GEN_ENGINE] & 15U) == 1 ?
        (idx < PERIOD/2 ? 0x3FFF : 0) : S.gen_table[idx];
    // gen.c uses 8192 +/- 8191 for a sine. UART also selects engine zero
    // but starts at a rail and spans the entire unsigned range.
    bool sine = gen_shape_now() == GEN_SINE && S.gen_table[0] == 8192;
    double norm = sine ? (code - 8192.0)/16382.0 : (code - 8191.5)/16383.0;
    return (norm*gen_amplitude_mv() + gen_offset_mv()) * (gen_load_ohm() ? 0.002 : 0.001);
}

const struct circuit *sim_patch(void) {
    if (patch_dirty) {
        double f = gen_freq_hz_calc();
        patch.hz = f > 0 ? f : 1000;
        for (unsigned j=0; j<PERIOD; j++) patch.x[j] = awg_sample(j);
        circuit_solve(&patch);
        patch_dirty = false;
    }
    return &patch;
}

void sim_patch_set(enum circuit_type type, double r, double l, double c, int x, int y, int degrees) {
    if (type > PATCH_TONE || !(r>0 && l>0 && c>0) || x<1 || y<1) return;
    patch.type=type;
    patch.r=r;
    patch.l=l;
    patch.c=c;
    patch.x_cycles=x;
    patch.y_cycles=y;
    patch.degrees=degrees;
    patch_dirty=true;
    sim_fpga_set_preset(SIM_SIG_PATCH);
}

static void sample_volts(double t_s, double *v1, double *v2, unsigned event_idx) {
    switch (S.preset) {
    case SIM_SIG_UART: {
        const double baud = 115200.0;
        double bt = fmod(t_s * baud, (double)uart_nbits);
        if (bt < 0) bt += uart_nbits;
        unsigned bi = (unsigned)bt;
        *v1 = uart_bits[bi] ? 3.3 : 0.0;
        *v2 = 0.0;
        break;
    }
    case SIM_SIG_I2C: {
        // 4 steps per SCL cycle at 100 kHz -> 400 k steps/s
        double st = fmod(t_s * 400000.0, (double)i2c_nsteps);
        if (st < 0) st += i2c_nsteps;
        unsigned si = (unsigned)st;
        *v1 = i2c_sda[si] ? 3.3 : 0.0;
        *v2 = i2c_scl[si] ? 3.3 : 0.0;
        break;
    }
    case SIM_SIG_GLITCH: {
        double s = 1.0 * sin(2.0 * M_PI * 10000.0 * t_s);
        double n = 0.08 * rand_norm();
        // Inject a sharp positive glitch roughly once every 8 captures
        double gt = fmod(t_s, 100e-6);
        if ((event_idx % 8U) == 3U && gt > 55e-6 && gt < 56.2e-6) s += 2.6;
        *v1 = s + n;
        *v2 = 0.5 * sin(2.0 * M_PI * 5000.0 * t_s) + 0.04 * rand_norm();
        break;
    }
    case SIM_SIG_AWG_LOOP: {
        double cycles = t_s*gen_freq_hz_calc();
        *v1 = awg_sample((unsigned)((cycles-floor(cycles))*PERIOD) % PERIOD);
        *v2 = 0.0;
        break;
    }
    case SIM_SIG_PATCH: {
        const struct circuit *c = sim_patch();
        circuit_sample(c,t_s*c->hz,v1,v2);
        break;
    }
    default: { // SIM_SIG_SINE_SQ
        *v1 = 1.0 * sin(2.0 * M_PI * 1000.0 * t_s);
        double ph2 = fmod(t_s * 2000.0, 1.0);
        if (ph2 < 0) ph2 += 1.0;
        *v2 = ph2 < 0.5 ? 0.75 : -0.75;
        break;
    }
    }
}

static double preset_freq(int ch) {
    switch (S.preset) {
    case SIM_SIG_UART: return ch == 0 ? 115200.0 / (double)uart_nbits * 8.0 : 0.0;
    case SIM_SIG_I2C: return ch == 0 ? 25000.0 : 100000.0;
    case SIM_SIG_GLITCH: return ch == 0 ? 10000.0 : 5000.0;
    case SIM_SIG_PATCH: {
        const struct circuit *c = sim_patch();
        if (ch && c->type == PATCH_TONE) return c->hz*c->y_cycles/c->x_cycles;
        return S.reg[R_GEN_ON] ? c->hz : 0;
    }
    case SIM_SIG_AWG_LOOP: return ch == 0 && S.reg[R_GEN_ON] ? gen_freq_hz_calc() : 0.0;
    default: return ch == 0 ? 1000.0 : 2000.0;
    }
}

static int8_t volts_to_count(int ch, double v) {
    uint16_t att = S.reg[R_FE_ATT];
    uint16_t lines = S.reg[R_FE_LINES];
    uint16_t gain = (lines >> (ch * 3)) & 7U;
    uint16_t coup = (lines >> (8 + ch * 2)) & 3U; // 1 DC, 0 AC, 2 GND
    int8_t pos = (int8_t)((S.reg[R_VRT_POS] >> (ch * 8)) & 0xFFU);
    if (coup == 2) return pos; // GND
    double mv_div = fe_vdiv_mv((att >> ch) & 1U, gain);
    double v_div = mv_div / 1000.0;
    double c = v;
    if (coup == 0) {
        // AC coupling removes DC average roughly for our digital presets
        if (S.preset == SIM_SIG_UART) c -= 2.8;
        else if (S.preset == SIM_SIG_I2C) c -= 1.65;
    }
    double counts = (c / v_div) * 25.0 + (double)pos;
    if (counts > 127.0) counts = 127.0;
    if (counts < -128.0) counts = -128.0;
    return (int8_t)lround(counts);
}

static int8_t sample_count(int ch, double t_s, unsigned event_idx) {
    double v1, v2;
    sample_volts(t_s, &v1, &v2, event_idx);
    return volts_to_count(ch, ch == 0 ? v1 : v2);
}

// Finds a trigger crossing time near t0; returns true if real trigger matched.
static bool find_trigger_time(double *t_trig, double t_span, unsigned event_idx) {
    uint16_t tm = S.reg[R_TRG_MODE];
    unsigned edge = tm & 3U;           // 0 rise, 1 fall, 2 either
    int ch = (tm & 4U) && !(S.acq_mode & MODE_ONE) ? 1 : 0;
    int8_t lvl = (int8_t)(S.reg[R_TRG_LEVEL] & 0xFFU);
    int hyst = S.reg[R_TRG_HYST] & 0xFFU;
    if (hyst < 2) hyst = 2;

    if (S.preset == SIM_SIG_UART) {
        // Trigger on start bit of message
        double period_s = (double)uart_nbits / 115200.0;
        *t_trig = 16.0 / 115200.0 + floor(S.sim_time_s / period_s) * period_s;
        return true;
    }
    if (S.preset == SIM_SIG_I2C) {
        double period_s = (double)i2c_nsteps / 400000.0;
        *t_trig = 12.0 / 400000.0 + floor(S.sim_time_s / period_s) * period_s;
        return true;
    }

    // Search one cycle (or up to t_span) cleanly
    double f = preset_freq(ch);
    double search = (f > 0.0) ? (2.0 / f) : t_span;
    if (search > 0.05) search = 0.05;
    double dt = search / 2000.0;
    int prev = sample_count(ch, *t_trig, event_idx);
    bool armed_rise = (prev <= lvl - hyst / 2);
    bool armed_fall = (prev >= lvl + hyst / 2);
    for (int i = 1; i <= 2000; i++) {
        double t = *t_trig + i * dt;
        int cur = sample_count(ch, t, event_idx);
        if ((edge == 0 || edge == 2) && armed_rise && cur >= lvl) {
            double frac = (cur != prev) ? (double)(lvl - prev) / (double)(cur - prev) : 0.0;
            *t_trig = t - dt * (1.0 - frac);
            return true;
        }
        if ((edge == 1 || edge == 2) && armed_fall && cur <= lvl) {
            double frac = (cur != prev) ? (double)(prev - lvl) / (double)(prev - cur) : 0.0;
            *t_trig = t - dt * (1.0 - frac);
            return true;
        }
        if (cur <= lvl - hyst / 2) armed_rise = true;
        if (cur >= lvl + hyst / 2) armed_fall = true;
        prev = cur;
    }
    return false;
}

static void write_meas_word(int ch, unsigned idx, uint16_t val) {
    if (idx < MEAS_WORDS) S.meas_buf[ch][idx] = val;
}

static void compute_measurements(uint32_t len, double sample_rate_hz, bool one, bool peak, bool hres, bool avg,
                                 uint32_t nsum, uint8_t shift, bool join_ext) {
    (void)avg; (void)nsum; (void)shift;
    // Compute from current screen view columns (matching gateware meas_chan.v semantics)
    int32_t start256 = (int32_t)(S.trc_start & 0x0FFFFFFFU);
    if (start256 & 0x08000000) start256 -= 0x10000000;
    uint32_t step16 = S.trc_step;
    if (step16 < 1) step16 = 1;
    int vpp = peak ? 2 : 1;
    bool wide = hres || avg;
    uint32_t f_div = S.rec_div ? S.rec_div : 1;
    double val_hz = sample_rate_hz / (double)(hres && !one ? 2 : 1);
    (void)f_div; (void)val_hz;

    // Extract 300 column (max, min) pairs and compute stats directly from record slice
    int n_ch = one ? 1 : 2;
    for (int ch = 0; ch < 2; ch++) {
        memset(S.meas_buf[ch], 0, sizeof S.meas_buf[ch]);
        for (unsigned c = 0; c < COLS; c++) S.points[ch][c] = POINTS_NONE;
        if (ch >= n_ch) continue;

        int16_t mx = -32768, mn = 32767;
        int64_t sum = 0;
        uint64_t sumsq = 0;
        uint32_t npts = 0;

        // Walk visible range in record space (clamped to 8000 points for speed)
        double p_start = (double)start256 / 256.0 * vpp;
        double p_step = (double)step16 / 65536.0 * vpp;
        double p_end = p_start + p_step * COLS;
        int32_t i0 = (int32_t)floor(p_start);
        int32_t i1 = (int32_t)ceil(p_end);
        if (i0 < 0) i0 = 0;
        if (i1 > (int32_t)len) i1 = (int32_t)len;
        int32_t span = i1 - i0;
        int stride = span > 2000 ? span / 2000 : 1;

        // Populate 300 screen points
        for (unsigned c = 0; c < COLS; c++) {
            int32_t ca = (int32_t)floor(p_start + p_step * c);
            int32_t cb = (int32_t)ceil(p_start + p_step * (c + 1));
            if (cb <= ca) cb = ca + 1;
            int8_t cmx = -128, cmn = 127;
            bool any = false;
            int cs = (cb - ca) > 64 ? (cb - ca) / 64 : 1;
            for (int32_t i = ca; i < cb; i += cs) {
                if (i < 0 || i >= (int32_t)len) continue;
                int8_t v = 0;
                uint32_t uw = (peak || wide) && !one ? 2 : 1;
                uint32_t uv = wide ? 1 : (one || peak) ? 2 : 1;
                uint32_t u = (uint32_t)i / uv;
                uint32_t waddr = (u * uw) & (RING_WORDS - 1);
                uint16_t w0 = S.mem[waddr];
                uint16_t w1 = uw == 2 ? S.mem[(waddr + 1) & (RING_WORDS - 1)] : 0;
                if (wide) {
                    int16_t sw = (int16_t)(ch == 1 && uw == 2 ? w1 : w0);
                    int32_t q = ((int32_t)sw * (1 << S.rec_shift)) / (int32_t)(nsum ? nsum : 1);
                    if (q > 127) q = 127;
                    if (q < -128) q = -128;
                    v = (int8_t)q;
                } else if (uw == 2) {
                    int8_t a = (int8_t)(w1 >> (ch * 8));
                    int8_t b = (int8_t)(w0 >> (ch * 8));
                    v = (i & 1) ? b : a;
                } else if (uv == 1) {
                    v = (int8_t)(w0 >> (ch * 8));
                } else {
                    v = (int8_t)(w0 >> (((i & 1) ^ (peak ? 1 : 0)) * 8));
                }
                if (v > cmx) cmx = v;
                if (v < cmn) cmn = v;
                any = true;
            }
            if (any) {
                S.points[ch][c] = (uint16_t)(((uint8_t)cmx << 8) | (uint8_t)cmn);
            }
        }

        // Compute stats from the 300 columns' max/min (fast and matches screen!)
        int16_t first_r = 0, last_r = 0, r_cnt = 0;
        int16_t pw_sum = 0, pw_cnt = 0, nw_sum = 0, nw_cnt = 0;
        int16_t rt_sum = 0, rt_cnt = 0, ft_sum = 0, ft_cnt = 0;
        int8_t col_mid[COLS];
        bool col_ok[COLS];
        for (unsigned c = 0; c < COLS; c++) {
            uint16_t w = S.points[ch][c];
            if (w == POINTS_NONE) { col_ok[c] = false; col_mid[c] = 0; continue; }
            int8_t hi = (int8_t)(w >> 8), lo = (int8_t)(w & 0xFF);
            col_ok[c] = true;
            col_mid[c] = (int8_t)((hi + lo) / 2);
            int32_t hi256 = (int32_t)hi * 256, lo256 = (int32_t)lo * 256;
            if (hi256 > mx) mx = (int16_t)hi256;
            if (lo256 < mn) mn = (int16_t)lo256;
            sum += hi256 + lo256;
            sumsq += (uint64_t)((int64_t)hi256 * hi256 + (int64_t)lo256 * lo256);
            npts++;
        }
        (void)i0; (void)i1; (void)stride;

        if (!npts) continue;
        if (!join_ext || !S.fext_valid) {
            S.fmax[ch] = mx;
            S.fmin[ch] = mn;
        } else {
            if (mx > S.fmax[ch]) S.fmax[ch] = mx;
            if (mn < S.fmin[ch]) S.fmin[ch] = mn;
        }

        // Edge/width analysis on column midpoints
        int32_t mid = (mx + mn) / 2;
        int32_t swing = mx - mn;
        int32_t hy = swing / 8;
        if (hy < 256) hy = 256;
        int32_t p10 = mn + swing / 10, p90 = mx - swing / 10;
        int state = 0;
        int last_rise = -1, last_fall = -1, st_r = -1, st_f = -1;
        for (unsigned c = 0; c < COLS; c++) {
            if (!col_ok[c]) continue;
            int32_t v = (int32_t)col_mid[c] * 256;
            if (state == 2 && v <= mid - hy) {
                state = 1;
                if (last_rise >= 0) { pw_sum += (int16_t)(c - last_rise); pw_cnt++; }
                last_fall = (int)c;
            } else if (state == 1 && v >= mid + hy) {
                state = 2;
                if (r_cnt == 0) first_r = (int16_t)c;
                last_r = (int16_t)c;
                r_cnt++;
                if (last_fall >= 0) { nw_sum += (int16_t)(c - last_fall); nw_cnt++; }
                last_rise = (int)c;
            } else if (state == 0) {
                state = v <= mid - hy ? 1 : v >= mid + hy ? 2 : 0;
            }
            if (st_r >= 0 && v >= p90) { rt_sum += (int16_t)(c - st_r); rt_cnt++; st_r = -1; }
            if (v <= p10) st_r = (int)c;
            if (st_f >= 0 && v <= p10) { ft_sum += (int16_t)(c - st_f); ft_cnt++; st_f = -1; }
            if (v >= p90) st_f = (int)c;
        }
        (void)first_r; (void)last_r; (void)r_cnt;
        (void)pw_sum; (void)pw_cnt; (void)nw_sum; (void)nw_cnt;
        (void)rt_sum; (void)rt_cnt; (void)ft_sum; (void)ft_cnt;

        // Pack the 27 words (0..26) matching fh_measure() in scope_hw_fh.c
        uint16_t *b = S.meas_buf[ch];
        b[0] = (uint16_t)mx;
        b[1] = (uint16_t)mn;
        b[2] = (uint16_t)(sum & 0xFFFF);
        b[3] = (uint16_t)((sum >> 16) & 0xFFFF);
        b[4] = (uint16_t)((sum >> 32) & 0xFFFF);
        b[5] = (uint16_t)(sumsq & 0xFFFF);
        b[6] = (uint16_t)((sumsq >> 16) & 0xFFFF);
        b[7] = (uint16_t)((sumsq >> 32) & 0xFFFF);
        b[8] = (uint16_t)(npts & 0xFFFF);
        b[9] = (uint16_t)((npts >> 16) & 0xFFFF);

        // Provide exact edge counts derived from true signal frequency for the point stream
        double f = preset_freq(ch);
        uint32_t gate = S.freq_gate ? S.freq_gate : 100;
        if (f > 0.0 && swing > 1024) {
            uint32_t edges = (uint32_t)llround(f * (double)gate / 1000.0);
            if (edges < 1) edges = 1;
            S.ctr_edges[ch] = edges;
            S.ctr_clocks[ch] = (uint32_t)llround((double)edges / f * 125e6);
        } else {
            S.ctr_edges[ch] = 0;
            S.ctr_clocks[ch] = 0;
        }
        S.ctr_seq[ch]++;

        // Write period/widths scaled to npts points
        b[10] = (uint16_t)(r_cnt > 1 ? r_cnt : 0);
        b[11] = (uint16_t)first_r;
        b[12] = (uint16_t)last_r;
        b[13] = (uint16_t)(pw_sum & 0xFFFF);
        b[14] = 0;
        b[15] = (uint16_t)pw_cnt;
        b[16] = (uint16_t)(nw_sum & 0xFFFF);
        b[17] = 0;
        b[18] = (uint16_t)nw_cnt;
        b[19] = (uint16_t)(rt_sum & 0xFFFF);
        b[20] = 0;
        b[21] = (uint16_t)rt_cnt;
        b[22] = (uint16_t)(ft_sum & 0xFFFF);
        b[23] = 0;
        b[24] = (uint16_t)ft_cnt;
        b[25] = (uint16_t)S.fmax[ch];
        b[26] = (uint16_t)S.fmin[ch];
    }
    S.fext_valid = true;
    S.meas_seq++;
    (void)write_meas_word;
}

// Builds screen column Y spans from the latched trace view and points/record.
static void build_trace_columns(bool join_persist) {
    int32_t start256 = (int32_t)(S.trc_start & 0x0FFFFFFFU);
    if (start256 & 0x08000000) start256 -= 0x10000000;
    uint32_t step16 = S.trc_step ? S.trc_step : 65536U;
    double vpp = S.rec_peak ? 2.0 : 1.0;
    double p_start = ((double)start256 / 256.0) * vpp;
    double p_step = ((double)step16 / 65536.0) * vpp;
    int n_ch = S.rec_one ? 1 : 2;
    uint32_t len = S.rec_len ? S.rec_len : 1;

    for (int ch = 0; ch < 2; ch++) {
        double gain = (double)S.trc_gain[ch] / 256.0;
        int pos = S.trc_pos[ch];
        if (ch >= n_ch || !((S.trc_ctrl >> ch) & 1U)) {
            memset(S.col_valid[ch], 0, sizeof S.col_valid[ch]);
            continue;
        }
        int prev_y = -999;
        for (unsigned c = 0; c < COLS; c++) {
            double x_a = p_start + p_step * c;
            double x_b = x_a + p_step;
            int32_t y_hi = -999, y_lo = 999;
            bool any = false;

            if (p_step <= 1.0) {
                // Linear interpolation between adjacent samples (smooth zoom-in!)
                int32_t k0 = (int32_t)floor(x_a);
                double frac = x_a - (double)k0;
                if (k0 >= 0 && k0 < (int32_t)len) {
                    uint16_t w0 = S.points[ch][c];
                    int8_t s0 = (w0 != POINTS_NONE) ? (int8_t)(w0 >> 8) : 0;
                    int8_t s1 = s0;
                    if (c + 1 < COLS && S.points[ch][c + 1] != POINTS_NONE)
                        s1 = (int8_t)(S.points[ch][c + 1] >> 8);
                    double val = (double)s0 * (1.0 - frac) + (double)s1 * frac;
                    if (S.rec_hres || S.rec_avg) {
                        val = s0;
                    }
                    int y = CENTRE_Y - (int)lround(val * gain + pos);
                    y_hi = y_lo = y;
                    any = (w0 != POINTS_NONE);
                }
            } else {
                uint16_t w = S.points[ch][c];
                if (w != POINTS_NONE) {
                    int8_t smx = (int8_t)(w >> 8), smn = (int8_t)(w & 0xFF);
                    int ya = CENTRE_Y - (int)lround((double)smx * gain + pos);
                    int yb = CENTRE_Y - (int)lround((double)smn * gain + pos);
                    y_hi = ya < yb ? ya : yb;
                    y_lo = ya > yb ? ya : yb;
                    any = true;
                }
                (void)x_b;
            }
            if (any) {
                // Connect adjacent columns vertically so steep edges render continuously
                if (prev_y != -999) {
                    if (prev_y < y_hi) y_hi = prev_y;
                    if (prev_y > y_lo) y_lo = prev_y;
                }
                prev_y = (y_hi + y_lo) / 2;
                if (y_hi < GRID_Y + 1) y_hi = GRID_Y + 1;
                if (y_lo > GRID_Y + GRID_H - 2) y_lo = GRID_Y + GRID_H - 2;
                S.col_valid[ch][c] = true;
                S.col_top[ch][c] = (int16_t)y_hi;
                S.col_bot[ch][c] = (int16_t)y_lo;
                if (join_persist) {
                    if (!S.persist_valid[ch][c]) {
                        S.persist_valid[ch][c] = true;
                        S.persist_top[ch][c] = (int16_t)y_hi;
                        S.persist_bot[ch][c] = (int16_t)y_lo;
                    } else {
                        if (y_hi < S.persist_top[ch][c]) S.persist_top[ch][c] = (int16_t)y_hi;
                        if (y_lo > S.persist_bot[ch][c]) S.persist_bot[ch][c] = (int16_t)y_lo;
                    }
                }
            } else {
                S.col_valid[ch][c] = false;
                prev_y = -999;
            }
        }
    }
}

static void run_capture(bool forced) {
    uint16_t mode = S.acq_mode;
    bool one = (mode & MODE_ONE) || (mode & MODE_ILV);
    bool ilv = (mode & MODE_ILV) != 0;
    bool peak = (mode & MODE_PEAK) != 0;
    bool hres = (mode & MODE_HRES) != 0;
    bool avg = (mode & MODE_AVG) != 0;
    bool roll = (mode & MODE_ROLL) != 0;
    bool seg = (mode & MODE_SEG) != 0;
    bool auto_on = (mode & MODE_AUTO) != 0;
    bool wide = hres || avg;

    uint32_t div = S.acq_div ? S.acq_div : 1;
    uint32_t pre = S.acq_pre;
    uint32_t post = S.acq_post;
    uint32_t words = pre + post;
    if (words < 16) words = 16;
    if (words > RING_WORDS) words = RING_WORDS;

    uint32_t uv = wide ? 1 : (one || peak) ? 2 : 1;
    uint32_t uw = (peak || wide) && !one ? 2 : 1;
    uint32_t len = words * uv / uw;
    uint8_t shift = (uint8_t)(S.acq_shift & 0x3F);
    uint32_t nsum = avg ? 256U : hres ? (div * (one ? 1U : 2U)) : 1U;
    double sample_rate_hz = 125e6 * (ilv ? 2.0 : 1.0) / (double)div;
    double dt_s = 1.0 / sample_rate_hz;
    if (hres && !one) dt_s *= 2.0;

    double t_trig = S.sim_time_s;
    double t_span = (double)len * dt_s;
    bool real = find_trigger_time(&t_trig, t_span, S.cap_seq++);
    if (!real && !auto_on && !forced && !roll) {
        S.acq_state = ST_ARMED;
        return;
    }

    uint32_t pre_vals = pre * uv / uw;
    double t0 = t_trig - (double)pre_vals * dt_s;
    if (roll) {
        t0 = S.roll_time_s;
        S.roll_count = (S.roll_count + 16U) & 0x7FFFFFFFU;
    }

    unsigned units = words / uw;
    for (unsigned u = 0; u < units; u++) {
        uint32_t waddr = (u * uw) & (RING_WORDS - 1);
        if (wide) {
            int8_t c0 = sample_count(0, t0 + (double)u * dt_s, S.cap_seq);
            int8_t c1 = sample_count(1, t0 + (double)u * dt_s, S.cap_seq);
            int16_t s0 = (int16_t)(((int32_t)c0 * (int32_t)nsum) >> shift);
            int16_t s1 = (int16_t)(((int32_t)c1 * (int32_t)nsum) >> shift);
            S.mem[waddr] = (uint16_t)s0;
            if (uw == 2) S.mem[(waddr + 1) & (RING_WORDS - 1)] = (uint16_t)s1;
        } else if (uw == 2) {
            double ta = t0 + (double)u * dt_s;
            double tb = t0 + ((double)u + 0.5) * dt_s;
            int8_t a0 = sample_count(0, ta, S.cap_seq), b0 = sample_count(0, tb, S.cap_seq);
            int8_t a1 = sample_count(1, ta, S.cap_seq), b1 = sample_count(1, tb, S.cap_seq);
            int8_t mx0 = a0 > b0 ? a0 : b0, mn0 = a0 < b0 ? a0 : b0;
            int8_t mx1 = a1 > b1 ? a1 : b1, mn1 = a1 < b1 ? a1 : b1;
            S.mem[waddr] = (uint16_t)((uint8_t)mn0 | ((uint8_t)mn1 << 8));
            S.mem[(waddr + 1) & (RING_WORDS - 1)] = (uint16_t)((uint8_t)mx0 | ((uint8_t)mx1 << 8));
        } else if (uv == 1) {
            double t = t0 + (double)u * dt_s;
            int8_t c0 = sample_count(0, t, S.cap_seq);
            int8_t c1 = sample_count(1, t, S.cap_seq);
            S.mem[waddr] = (uint16_t)((uint8_t)c0 | ((uint8_t)c1 << 8));
        } else {
            double ta = t0 + (double)(u * 2U) * dt_s;
            double tb = t0 + (double)(u * 2U + 1U) * dt_s;
            int8_t a0 = sample_count(0, ta, S.cap_seq);
            int8_t b0 = sample_count(0, tb, S.cap_seq);
            if (peak) {
                int8_t mx = a0 > b0 ? a0 : b0, mn = a0 < b0 ? a0 : b0;
                S.mem[waddr] = (uint16_t)((uint8_t)mn | ((uint8_t)mx << 8));
            } else {
                S.mem[waddr] = (uint16_t)((uint8_t)a0 | ((uint8_t)b0 << 8));
            }
        }
    }

    S.rec_len = len;
    S.rec_one = one;
    S.rec_ilv = ilv;
    S.rec_peak = peak;
    S.rec_hres = hres;
    S.rec_roll = roll;
    S.rec_avg = avg;
    S.rec_div = div;
    S.rec_shift = shift;
    S.rec_filter = S.acq_shift;
    S.rec_pre = pre;
    S.has_record = true;
    S.real_trig = real || forced;
    S.acq_sub = 0;
    S.acq_frac = 0;
    S.acq_place = 0;
    S.records++;
    S.acq_state = ST_DONE | ST_READY | (S.real_trig ? ST_REAL : 0U);
    if (seg) {
        uint8_t n = (uint8_t)(S.reg[R_SEG_SETUP] & 0xFFU);
        if (n < 1) n = 1;
        S.rec_seg_count++;
        if (S.rec_seg_held < n) S.rec_seg_held++;
        S.rec_seg_newest = (uint8_t)((S.rec_seg_newest + 1U) % (n + 1U));
    }
    S.trc_drawn = true;
    bool join = (S.trc_ctrl & CTRL_LIVE) != 0;
    compute_measurements(len, sample_rate_hz, one, peak, hres, avg, nsum, shift, join);
    build_trace_columns(S.persist_on);
}

void sim_fpga_init(void) {
    memset(&S, 0, sizeof S);
    patch_dirty = true;
    xy = false;
    S.rng = 0x12345678U;
    uart_build_bits(uart_bits, &uart_nbits);
    i2c_build_wave(i2c_sda, i2c_scl, &i2c_nsteps);

    S.reg[R_ID0] = SCOPE_HW_ID0_IS;
    S.reg[R_ID1] = SCOPE_HW_ID1_IS;
    S.reg[R_READY] = 1U;
    S.reg[R_VERSION] = 1U;
    S.reg[R_BUILD0] = 0x0001U;
    S.reg[R_BUILD1] = 0x51A0U;
    S.reg[SCOPE_HW_FEATURES] = SCOPE_HW_FEATURES_USED;
    S.reg[R_TRG_HYST] = 12U;
    S.reg[R_FREQ_GATE] = 100U;
    S.freq_gate = 100U;
    S.backlight = 800U;
    S.layers = 3U;
    S.trc_gain[0] = S.trc_gain[1] = 0x0100U;
    S.trc_gain_w[0] = S.trc_gain_w[1] = 0x0100U;
    S.trc_step = S.trc_step_w = 65536U;
    S.preset = SIM_SIG_SINE_SQ;
    for (unsigned s = 0; s < 2; s++) {
        for (unsigned c = 0; c < COLS; c++) S.ref_data[s][c] = REF_NONE;
    }
    for (int ch = 0; ch < 2; ch++) {
        for (unsigned c = 0; c < COLS; c++) S.points[ch][c] = POINTS_NONE;
    }
}

void sim_fpga_set_preset(enum sim_signal_preset p) {
    if (p >= SIM_SIG_COUNT) p = SIM_SIG_SINE_SQ;
    S.preset = p;
    S.fext_valid = false;
    memset(S.persist_valid, 0, sizeof S.persist_valid);
    if (S.running) S.waiting_next = true;
}

enum sim_signal_preset sim_fpga_preset(void) { return S.preset; }

const char *sim_fpga_preset_name(enum sim_signal_preset p) {
    static const char *const names[SIM_SIG_COUNT] = {
        "Sine+Sq", "UART 115k", "I2C 100k", "Glitch", "AWG Loop", "Patchbay",
    };
    return p < SIM_SIG_COUNT ? names[p] : "?";
}

void sim_fpga_step(uint32_t now_ms) {
    // Smoothly advance simulated analog time
    double dt_ms = (S.last_frame_ms == 0) ? 16.0 : (double)(now_ms - S.last_frame_ms);
    if (dt_ms < 0.0) dt_ms = 0.0;
    if (dt_ms > 100.0) dt_ms = 100.0;
    S.sim_time_s += dt_ms / 1000.0;
    S.roll_time_s += dt_ms / 1000.0;
    S.last_frame_ms = now_ms;

    if (S.running && (S.waiting_next || (S.acq_mode & MODE_REPEAT) || (S.acq_mode & MODE_ROLL) || S.acq_state == ST_ARMED)) {
        // Trigger captures at ~25 Hz (or immediately when armed for the first time)
        if (S.waiting_next || now_ms - S.last_cap_ms >= 35U) {
            S.waiting_next = false;
            S.last_cap_ms = now_ms;
            run_capture(false);
        }
    }
}

void fpga_bus_init(void) {}
bool fpga_wait_ready(uint32_t timeout_ms) { (void)timeout_ms; return true; }
volatile uint16_t *fpga_reg(uint8_t index) { return &S.reg[index]; }

void fpga_write(uint8_t index, uint16_t value) {
    if ((index >= R_GEN_STEP0 && index <= R_GEN_ON) || index == R_GEN_AMP ||
        index == R_GEN_OFFSET || index == R_GEN_RANGE) patch_dirty = true;
    S.reg[index] = value;
    switch (index) {
    case R_LCD_DATA:
        if (S.ui_writing && S.ui_pos + 1 < LCD_BYTES) {
            S.ui_frame[S.ui_pos++] = (uint8_t)(value & 0xFFU);
            S.ui_frame[S.ui_pos++] = (uint8_t)(value >> 8);
        }
        break;
    case R_LCD_WRITE:
        S.ui_writing = (value & 1U) != 0;
        if (S.ui_writing) S.ui_pos = 0;
        break;
    case R_LAYERS:
        S.layers = value;
        break;
    case R_UNLOCK:
        if ((value & 0xFF00U) == 0x5A00U && (value & 0xFFU) == 1U) {
            S.unlocked = true;
            S.reg[R_STATUS] = 3U;
        } else {
            S.unlocked = false;
            S.open_mask = 0;
            S.reg[R_STATUS] = 1U;
        }
        break;
    case R_OPEN:
        if (S.unlocked) S.open_mask = value & 0x1EU;
        break;
    case R_ACQ_CMD:
        if (value & 1U) { // CMD_START
            S.running = true;
            S.waiting_next = true;
            S.cap_start_ms = board_millis();
            S.acq_state = ST_ARMED;
            S.fext_valid = false;
        }
        if (value & 2U) { // CMD_STOP
            S.running = false;
            S.waiting_next = false;
        }
        if (value & 4U) { // CMD_FORCE
            run_capture(true);
        }
        break;
    case R_ACQ_MODE: S.acq_mode = value; break;
    case R_ACQ_DIV0: case R_ACQ_DIV1: S.acq_div = u32_rd(R_ACQ_DIV0); break;
    case R_ACQ_PRE: S.acq_pre = value; break;
    case R_ACQ_POST: S.acq_post = value; break;
    case R_ACQ_SHIFT: S.acq_shift = value; break;
    case R_RD_POS:
        S.rd_raw = (value & 0x8000U) != 0;
        S.rd_pos = value & 0x7FFFU;
        break;
    case R_TRACE_START0:
        S.trc_start_w = (S.trc_start_w & 0xFFFF0000U) | value;
        break;
    case R_TRACE_START1:
        S.trc_start_w = (S.trc_start_w & 0x0000FFFFU) | ((uint32_t)value << 16);
        break;
    case R_TRACE_STEP:
        S.trc_step_w = (S.trc_step_w & 0x000000FFU) | ((uint32_t)value << 8);
        break;
    case R_TRACE_STEP_FINE:
        S.trc_step_w = (S.trc_step_w & 0xFFFFFF00U) | (value & 0xFFU);
        break;
    case R_TRACE_GAIN_A: S.trc_gain_w[0] = value; break;
    case R_TRACE_GAIN_B: S.trc_gain_w[1] = value; break;
    case R_TRACE_POS_A: S.trc_pos_w[0] = (int16_t)value; break;
    case R_TRACE_POS_B: S.trc_pos_w[1] = (int16_t)value; break;
    case R_TRACE_INTERP: S.trc_interp_w = value & 3U; break;
    case R_TRACE_CTRL:
        S.trc_ctrl_w = value;
        S.trc_ctrl = value;
        S.trc_start = S.trc_start_w;
        S.trc_step = S.trc_step_w;
        S.trc_gain[0] = S.trc_gain_w[0];
        S.trc_gain[1] = S.trc_gain_w[1];
        S.trc_pos[0] = S.trc_pos_w[0];
        S.trc_pos[1] = S.trc_pos_w[1];
        S.trc_interp = S.trc_interp_w;
        S.fext_valid = false;
        if (S.has_record) {
            double rate = 125e6 * (S.rec_ilv ? 2.0 : 1.0) / (double)(S.rec_div ? S.rec_div : 1);
            compute_measurements(S.rec_len, rate, S.rec_one, S.rec_peak, S.rec_hres, S.rec_avg,
                                 S.rec_avg ? 256U : S.rec_hres ? (S.rec_div * (S.rec_one ? 1U : 2U)) : 1U,
                                 S.rec_shift, false);
            build_trace_columns(S.persist_on);
        }
        S.trc_drawn = true;
        break;
    case R_TRACE_PERSIST:
        S.persist_on = (value & 1U) != 0;
        if ((value & 2U) || !S.persist_on) memset(S.persist_valid, 0, sizeof S.persist_valid);
        break;
    case R_REF_SHOW: S.ref_show = value & 3U; break;
    case R_REF_IDX: S.ref_idx = value & 0x3FFU; break;
    case R_REF_DATA: {
        unsigned slot = (S.ref_idx >> 9) & 1U;
        unsigned col = S.ref_idx & 0x1FFU;
        if (col < COLS) S.ref_data[slot][col] = value;
        if (col >= COLS - 1) S.ref_idx = (uint16_t)((slot ^ 1U) << 9);
        else S.ref_idx++;
        break;
    }
    case R_MEAS_IDX: S.meas_idx = value & 0x7FU; break;
    case R_POINTS_IDX: S.points_idx = value & 0x3FFU; break;
    case R_FREQ_GATE: S.freq_gate = value; break;
    case R_GEN_TABLE_RST: S.gen_pos = 0; break;
    case R_GEN_TABLE: S.gen_table[S.gen_pos++ & 8191U] = value & 0x3FFFU; break;
    case R_GEN_STEP2:
        S.gen_step = (uint64_t)S.reg[R_GEN_STEP0] | ((uint64_t)S.reg[R_GEN_STEP1] << 16) | ((uint64_t)value << 32);
        break;
    case R_GEN_LOW2:
        S.gen_half_lo = (uint64_t)S.reg[R_GEN_LOW0] | ((uint64_t)S.reg[R_GEN_LOW1] << 16) | ((uint64_t)value << 32);
        break;
    case R_GEN_HIGH2:
        S.gen_half_hi = (uint64_t)S.reg[R_GEN_HIGH0] | ((uint64_t)S.reg[R_GEN_HIGH1] << 16) | ((uint64_t)value << 32);
        break;
    case R_BACKLIGHT: S.backlight = value > 1000U ? 1000U : value; break;
    default: break;
    }
    if (index >= 0xC0 && index <= 0xCD) S.palette[index - 0xC0] = value;
}

uint16_t fpga_read(uint8_t index) {
    switch (index) {
    case R_ID0: return SCOPE_HW_ID0_IS;
    case R_ID1: return SCOPE_HW_ID1_IS;
    case R_READY: return 1U;
    case R_VERSION: return 1U;
    case R_BUILD0: return 0x0001U;
    case R_BUILD1: return 0x51A0U;
    case R_STATUS: return S.unlocked ? 3U : 1U;
    case R_OPEN: return S.open_mask;
    case SCOPE_HW_FEATURES: return SCOPE_HW_FEATURES_USED;
    case R_ACQ_STATUS: return S.acq_state;
    case R_ACQ_RECORDS: return S.records;
    case R_ACQ_FRAC: return S.acq_frac;
    case R_ACQ_SUB0: return (uint16_t)(S.acq_sub & 0xFFFFU);
    case R_ACQ_SUB1: return (uint16_t)(S.acq_sub >> 16);
    case R_ACQ_COUNT0: return (uint16_t)(S.roll_count & 0xFFFFU);
    case R_ACQ_COUNT1: return (uint16_t)(S.roll_count >> 16);
    case R_ACQ_PLACE:
        return (uint16_t)(((uint16_t)S.acq_place & 0x7FFU) | (S.real_trig ? 0x8000U : 0U));
    case R_SEG_DONE:
        return (uint16_t)(S.rec_seg_held | ((uint16_t)S.rec_seg_newest << 8));
    case R_SEG_COUNT0: return (uint16_t)(S.rec_seg_count & 0xFFFFU);
    case R_SEG_COUNT1: return (uint16_t)(S.rec_seg_count >> 16);
    case R_FE_ATT: return S.reg[R_FE_ATT] & 3U; // never busy
    case R_TRACE_CTRL:
        return (uint16_t)((S.trc_ctrl & 0x0FU) | (S.has_record ? 0x20U : 0U) |
                          (S.trc_drawn ? CTRL_DRAWN : 0U) | (S.trc_ctrl & CTRL_LIVE));
    case R_RD_DATA: {
        uint16_t w = S.mem[S.rd_pos & (RING_WORDS - 1)];
        S.rd_pos = (uint16_t)((S.rd_pos + 1U) & (RING_WORDS - 1));
        return w;
    }
    case R_MEAS_SEQ: return S.meas_seq;
    case R_MEAS_DATA: {
        unsigned idx = S.meas_idx;
        S.meas_idx = (uint16_t)((idx + 1U) & 0x7FU);
        if (idx < MEAS_WORDS) return S.meas_buf[0][idx];
        if (idx >= 32 && idx < 32 + MEAS_WORDS) return S.meas_buf[1][idx - 32];
        if (idx >= 64 && idx < 80) {
            int ch = idx >= 72 ? 1 : 0;
            unsigned o = idx & 7U;
            switch (o) {
            case 0: return S.ctr_seq[ch];
            case 1: return (uint16_t)(S.ctr_edges[ch] & 0xFFFFU);
            case 2: return (uint16_t)(S.ctr_edges[ch] >> 16);
            case 3: return (uint16_t)(S.ctr_clocks[ch] & 0xFFFFU);
            case 4: return (uint16_t)(S.ctr_clocks[ch] >> 16);
            default: return 0;
            }
        }
        return 0;
    }
    case R_POINTS_DATA: {
        unsigned ch = (S.points_idx >> 9) & 1U;
        unsigned col = S.points_idx & 0x1FFU;
        uint16_t w = col < COLS ? S.points[ch][col] : POINTS_NONE;
        S.points_idx = (uint16_t)((ch << 9) | ((col + 1U) & 0x1FFU));
        return w;
    }
    default: return S.reg[index];
    }
}

// ---- LCD interface (replaces src/lcd.c) ----

void lcd_init(void) {
    static const uint16_t def_pal[14] = {
        0x3A0C, 0x10A3, 0xFF20, 0x6E3E, 0x07E0, 0xCE9B, 0xF8E0,
        0x4A69, 0x2187, 0x7431, 0xFBE4, 0x17DE, 0xB9F7, 0x9CD3,
    };
    lcd_palette(def_pal, 14);
}

void lcd_palette(const uint16_t *rgb565, int n) {
    for (int i = 0; i < n && i < 14; i++) {
        S.palette[i] = rgb565[i];
        S.reg[0xC0 + i] = rgb565[i];
    }
}

void lcd_backlight(uint16_t duty) { S.backlight = duty > 1000U ? 1000U : duty; }
uint8_t *lcd_frame(void) { return S.ui_frame; }
void lcd_frame_begin(void) { fpga_write(R_LCD_WRITE, 1); }
void lcd_frame_end(void) { fpga_write(R_LCD_WRITE, 0); }
void lcd_frame_rows(const uint8_t *rows, unsigned bytes) {
    for (unsigned i = 0; i + 1 < bytes; i += 2) {
        fpga_write(R_LCD_DATA, (uint16_t)(rows[i] | ((uint16_t)rows[i + 1] << 8)));
    }
}
void lcd_flush(void) {
    lcd_frame_begin();
    lcd_frame_rows(S.ui_frame, sizeof S.ui_frame);
    lcd_frame_end();
}

// ---- Compositor ----

static uint32_t rgb565_to_argb(uint16_t c) {
    uint32_t r = (c >> 11) & 31U, g = (c >> 5) & 63U, b = c & 31U;
    r = (r << 3) | (r >> 2);
    g = (g << 2) | (g >> 4);
    b = (b << 3) | (b >> 2);
    return 0xFF000000U | (r << 16) | (g << 8) | b;
}

static uint32_t dim_argb(uint32_t argb) {
    uint32_t r = ((argb >> 16) & 0xFFU) / 3U;
    uint32_t g = ((argb >> 8) & 0xFFU) / 3U;
    uint32_t b = (argb & 0xFFU) / 3U;
    return 0xFF000000U | (r << 16) | (g << 8) | b;
}

void sim_fpga_render(uint32_t *argb) {
    uint32_t pal[16];
    pal[0] = 0xFF000000U;
    pal[1] = 0xFFFFFFFFU;
    pal[2] = 0xFF000000U;
    for (int i = 0; i < 13; i++) pal[3 + i] = rgb565_to_argb(S.palette[i]);
    uint32_t c_edge = rgb565_to_argb(S.palette[13]); // CD
    uint32_t c_dot = pal[UI_FRAME];
    uint32_t c_ch1 = pal[UI_CH1];
    uint32_t c_ch2 = pal[UI_CH2];
    uint32_t c_ch1_dim = dim_argb(c_ch1);
    uint32_t c_ch2_dim = dim_argb(c_ch2);
    uint32_t c_ref = pal[UI_VIOLET];
    bool trace_on = (S.layers & 2U) != 0;
    bool grid_on = (S.trc_ctrl & CTRL_GRID) != 0;
    bool thin = (S.trc_interp & 2U) != 0;
    int pen = thin ? 0 : 1; // 1 px or 3 px

    // Pair samples from the same acquisition word, never two independent
    // extrema. Peak, average and high-resolution formats retain the time view.
    static uint8_t dots[SIM_LCD_H][SIM_LCD_W];
    bool paired = xy && S.has_record && !S.rec_one && !S.rec_peak && !S.rec_avg && !S.rec_hres;
    if (paired) {
        memset(dots,0,sizeof dots);
        for (unsigned j=0; j<S.rec_len && j<RING_WORDS; ++j) {
            int px=161+(int8_t)S.mem[j], py=120-(int8_t)(S.mem[j]>>8);
            if (py<=GRID_Y || py>=GRID_Y+GRID_H-1) continue;
            dots[py][px]=2;
            if (!dots[py+1][px]) dots[py+1][px]=1;
            if (!dots[py][px+1]) dots[py][px+1]=1;
        }
    }
    for (int y = 0; y < SIM_LCD_H; y++) {
        for (int x = 0; x < SIM_LCD_W; x++) {
            uint8_t byte = S.ui_frame[y * (SIM_LCD_W / 2) + (x >> 1)];
            uint8_t v = (x & 1) ? (byte & 0x0FU) : (byte >> 4);
            if (v != 0) {
                argb[y * SIM_LCD_W + x] = pal[v];
                continue;
            }
            uint32_t bg = 0xFF000000U;
            if (trace_on && x >= GRID_X && x < GRID_X + GRID_W && y >= GRID_Y && y < GRID_Y + GRID_H) {
                int gx = x - GRID_X - 1, gy = y - GRID_Y - 1;
                if (grid_on) {
                    bool border = (x == GRID_X || x == GRID_X + GRID_W - 1 ||
                                   y == GRID_Y || y == GRID_Y + GRID_H - 1);
                    bool div = (gx >= 0 && gy >= 0 && ((gx % 25 == 0 && gy % 5 == 0) || (gy % 25 == 0 && gx % 5 == 0)));
                    bool cross = (gx == 150 || gy == 100);
                    if (border) bg = c_edge;
                    else if (div || (cross && ((gx + gy) % 5 == 0))) bg = c_dot;
                }
                int col = x - COL_X0;
                if (paired) {
                    if (dots[y][x]) bg = dots[y][x]==2 ? 0xff67ffe1U : 0xff207866U;
                } else if (col >= 0 && col < (int)COLS) {
                    // Persistence band (dimmed)
                    if (S.persist_on) {
                        if (S.persist_valid[1][col] && y >= S.persist_top[1][col] && y <= S.persist_bot[1][col])
                            bg = c_ch2_dim;
                        if (S.persist_valid[0][col] && y >= S.persist_top[0][col] && y <= S.persist_bot[0][col])
                            bg = c_ch1_dim;
                    }
                    // Reference slots (0 and 1)
                    for (unsigned slot = 0; slot < 2; slot++) {
                        if (!((S.ref_show >> slot) & 1U)) continue;
                        uint16_t rw = S.ref_data[slot][col];
                        int rt = rw >> 8, rb = rw & 0xFF;
                        if (rt <= rb && y >= rt && y <= rb) bg = c_ref;
                    }
                    // Live traces (CH2 behind CH1)
                    if (S.col_valid[1][col] && y >= S.col_top[1][col] - pen && y <= S.col_bot[1][col] + pen)
                        bg = c_ch2;
                    if (S.col_valid[0][col] && y >= S.col_top[0][col] - pen && y <= S.col_bot[0][col] + pen)
                        bg = c_ch1;
                }
            }
            argb[y * SIM_LCD_W + x] = bg;
        }
    }
}

const uint8_t *sim_fpga_ui_frame(void) { return S.ui_frame; }
const uint16_t *sim_fpga_palette(void) { return S.palette; }
uint16_t sim_fpga_backlight(void) { return S.backlight; }

void sim_fpga_gen_info(struct sim_gen_info *out) {
    out->on = S.reg[R_GEN_ON] != 0;
    out->engine = S.reg[R_GEN_ENGINE] & 0xFU;
    out->freq_hz = gen_freq_hz_calc();
    out->amp_reg = S.reg[R_GEN_AMP];
    out->range_reg = S.reg[R_GEN_RANGE];
    out->offset_reg = S.reg[R_GEN_OFFSET];
}
