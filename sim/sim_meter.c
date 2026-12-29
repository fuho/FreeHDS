// Simulated U15 multimeter implementing src/meter.h against real src/meterfmt.c.
#include "meter.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "board.h"

static struct {
    enum meter_func target, resume_func;
    bool suspended, diode_on;
    bool autorange;
    uint8_t range;
    uint32_t frames;
    uint32_t last_ms;
    uint32_t rng;
    struct meter_decoded last_d;
    uint8_t raw[METER_FRAME_LEN];
    struct meter_session session;
} M;

static uint32_t mrng(void) {
    M.rng ^= M.rng << 13;
    M.rng ^= M.rng >> 17;
    M.rng ^= M.rng << 5;
    return M.rng;
}

static void fill_reading(enum meter_func f, struct meter_decoded *d) {
    memset(d, 0, sizeof *d);
    double j = ((double)((int)(mrng() & 15U) - 7)) * 0.001;
    d->fn = meterfmt_func_fn(f);
    d->range = M.range;
    d->autorange = M.autorange;
    d->valid = true;
    d->func = f;

    switch (f) {
    case METER_DCV:
        d->value = 3.312 + j * 1.5;
        d->decimals = 3; d->unit = "V"; d->scale = 1.0; d->range_label = "20V";
        snprintf(d->text, sizeof d->text, "%.3f", d->value);
        break;
    case METER_ACV:
        d->ac = true; d->value = 1.204 + j * 2.0;
        d->decimals = 3; d->unit = "V"; d->scale = 1.0; d->range_label = "20V";
        snprintf(d->text, sizeof d->text, "%.3f", d->value);
        break;
    case METER_DCMV:
        d->value = 0.0482 + j * 0.0005;
        d->decimals = 2; d->unit = "mV"; d->scale = 1e-3; d->range_label = "200mV";
        snprintf(d->text, sizeof d->text, "%.2f", d->value * 1000.0);
        break;
    case METER_ACMV:
        d->ac = true; d->value = 0.0315 + j * 0.0006;
        d->decimals = 2; d->unit = "mV"; d->scale = 1e-3; d->range_label = "200mV";
        snprintf(d->text, sizeof d->text, "%.2f", d->value * 1000.0);
        break;
    case METER_OHM:
        d->value = 1002.4 + j * 80.0;
        d->decimals = 3; d->unit = "kOHM"; d->scale = 1e3; d->range_label = "2k\xCE\xA9";
        snprintf(d->text, sizeof d->text, "%.3f", d->value / 1000.0);
        break;
    case METER_CONT:
        d->value = 0.12 + fabs(j) * 3.0;
        d->decimals = 2; d->unit = "OHM"; d->scale = 1.0; d->range_label = " ";
        snprintf(d->text, sizeof d->text, "%.2f", d->value);
        break;
    case METER_DIODE:
        d->value = 0.618 + j * 0.5;
        d->decimals = 3; d->unit = "V"; d->scale = 1.0; d->range_label = " ";
        snprintf(d->text, sizeof d->text, "%.3f", d->value);
        break;
    case METER_CAP:
        d->value = 47.2e-6 + j * 0.2e-6;
        d->decimals = 2; d->unit = "uF"; d->scale = 1e-6; d->range_label = "200uF";
        snprintf(d->text, sizeof d->text, "%.2f", d->value * 1e6);
        break;
    case METER_FREQ:
        d->freq = true; d->value = 1000.0 + j * 4.0;
        d->decimals = 1; d->unit = "Hz"; d->scale = 1.0; d->range_label = " ";
        snprintf(d->text, sizeof d->text, "%.1f", d->value);
        break;
    case METER_DCA:
        d->value = 0.415 + j * 2.0;
        d->decimals = 3; d->unit = "A"; d->scale = 1.0; d->range_label = "10A";
        snprintf(d->text, sizeof d->text, "%.3f", d->value);
        break;
    case METER_ACA:
        d->ac = true; d->value = 0.282 + j * 2.0;
        d->decimals = 3; d->unit = "A"; d->scale = 1.0; d->range_label = "10A";
        snprintf(d->text, sizeof d->text, "%.3f", d->value);
        break;
    case METER_DCMA:
        d->value = 0.01240 + j * 0.0002;
        d->decimals = 2; d->unit = "mA"; d->scale = 1e-3; d->range_label = "200mA";
        snprintf(d->text, sizeof d->text, "%.2f", d->value * 1000.0);
        break;
    case METER_ACMA:
        d->ac = true; d->value = 0.00912 + j * 0.0002;
        d->decimals = 2; d->unit = "mA"; d->scale = 1e-3; d->range_label = "200mA";
        snprintf(d->text, sizeof d->text, "%.2f", d->value * 1000.0);
        break;
    default:
        d->valid = false; d->unit = "?"; d->range_label = " ";
        strcpy(d->text, "---");
        break;
    }
    d->count = (uint16_t)llround(fabs(d->value / (d->scale ? d->scale : 1.0)) * pow(10.0, d->decimals));
}

static void push_frame(uint32_t now) {
    fill_reading(M.target, &M.last_d);
    M.frames++;
    M.last_ms = now;
    if (!M.session.autohold) meterfmt_session_feed(&M.session, &M.last_d);
    else meterfmt_session_feed_auto(&M.session, &M.last_d, now);
}

void meter_init(bool start) {
    memset(&M, 0, sizeof M);
    M.rng = 0x9E3779B9U;
    M.target = M.resume_func = METER_DCV;
    M.autorange = true;
    M.suspended = !start;
    meterfmt_session_reset(&M.session, METER_FUNC_COUNT);
    if (start) push_frame(board_millis());
}

void meter_poll(void) {
    if (M.suspended) return;
    uint32_t now = board_millis();
    if (!M.frames || now - M.last_ms >= 300U) {
        push_frame(now);
    }
}

void meter_gateware_again(void) {}

void meter_suspend(void) {
    if (M.suspended) return;
    M.resume_func = (M.target == METER_FREQ) ? METER_ACV : M.target;
    M.target = METER_DCV;
    M.suspended = true;
}

void meter_resume(void) {
    if (!M.suspended) return;
    M.suspended = false;
    M.target = M.resume_func;
    meterfmt_session_restart(&M.session, METER_FUNC_COUNT);
    push_frame(board_millis());
}

void meter_set_resume(enum meter_func f) {
    M.resume_func = (f >= METER_FUNC_COUNT || meterfmt_is_current(f)) ? METER_DCV :
                    (f == METER_FREQ ? METER_ACV : f);
}

enum meter_func meter_saved_func(void) { return M.suspended ? M.resume_func : M.target; }
bool meter_is_current(enum meter_func f) { return meterfmt_is_current(f); }
bool meter_freq_enabled(void) { return METER_FREQ_ENABLE != 0; }

bool meter_select(enum meter_func f, bool allow_current) {
    if (f >= METER_FUNC_COUNT || M.suspended) return false;
    if (meter_is_current(f) && !allow_current) return false;
    M.target = f;
    meterfmt_session_restart(&M.session, M.session.func);
    push_frame(board_millis());
    return true;
}

bool meter_range_step(void) {
    if (M.suspended) return false;
    M.autorange = false;
    M.range = (uint8_t)((M.range + 1U) & 7U);
    meterfmt_session_clear_stats(&M.session);
    return true;
}

bool meter_autorange(void) {
    if (M.suspended) return false;
    M.autorange = true;
    return true;
}

bool meter_manual(void) {
    if (M.suspended) return false;
    M.autorange = false;
    return true;
}

bool meter_seek_range(uint8_t range) {
    if (M.suspended || range > 7U) return false;
    M.autorange = false;
    M.range = range;
    return true;
}

bool meter_latest(struct meter_reading *r) {
    if (!M.frames) return false;
    memset(r->raw, 0, sizeof r->raw);
    r->seq = M.frames;
    r->d = M.last_d;
    return true;
}

uint32_t meter_fed(struct meter_decoded *d) {
    *d = M.last_d;
    return M.frames;
}

void meter_session(struct meter_session *s) { *s = M.session; }
void meter_hold(bool on) { meterfmt_session_hold(&M.session, on); }
bool meter_rel(bool on) { return meterfmt_session_rel(&M.session, on); }
void meter_clear_stats(void) { meterfmt_session_clear_stats(&M.session); }
void meter_autohold(bool on) { meterfmt_session_autohold(&M.session, on); }
void meter_autohold_release(void) { meterfmt_session_autohold_release(&M.session); }
void meter_set_diode_beep(bool on) { M.diode_on = on; }
bool meter_diode_beep(void) { return M.diode_on; }

void meter_stats(struct meter_stats *s) {
    memset(s, 0, sizeof *s);
    s->frames = M.frames;
}

enum meter_link meter_link(void) { return M.suspended ? METER_LINK_STARTING : METER_LINK_OK; }
enum meter_func meter_target(void) { return M.target; }
bool meter_busy(void) { return false; }
bool meter_failed(void) { return false; }
const char *meter_func_name(enum meter_func f) { return meterfmt_func_name(f); }
