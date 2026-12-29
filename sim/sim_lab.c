// Desktop-only signal routing and measurements, independent of the embedded menu.
#include "sim_lab.h"
#include "sim_fpga.h"
#include "gen.h"
#include "scope.h"
#include "scope_ui.h"
#include "timebase.h"
#include <cairo.h>
#include <math.h>
#include <stdio.h>
#include <stdarg.h>

enum { W = 792, H = 586 };
enum action {
    NONE,
    OUTPUT,
    FIT,
    XY,
    SHAPE,
    FREQ_DOWN,
    FREQ_UP,
    AMP_DOWN,
    AMP_UP,
    RC,
    RL,
    RLC,
    TONE,
    R_DOWN,
    R_UP,
    L_DOWN,
    L_UP,
    C_DOWN,
    C_UP,
    RATIO,
    DEG_DOWN,
    DEG_UP
};
static const int ratio[][2] = {{1, 1}, {1, 2}, {2, 3}, {3, 4}, {1, 3}};
static int ratio_i = 2, degrees = 90;
static double resistance = 1000, inductance = 10, capacitance = 150; // ohm, mH, nF
static enum circuit_type kind;
static SDL_Window *window;
static SDL_Renderer *renderer;
static SDL_Texture *texture;
static cairo_surface_t *surface;
static enum action hover;
static uint64_t last;
static struct hit {
    double x, y, w, h;
    enum action id;
} hits[32];
static unsigned nhit;
#define LEN(a) (sizeof(a) / sizeof((a)[0]))
#define PI 3.141592653589793
enum {
    BG = 0x10161E,
    PLOT = 0x091016,
    CARD = 0x19232F,
    BORDER = 0x344351,
    WHITE = 0xF0F5F8,
    GREY = 0xA3B4C4,
    GOLD = 0xFFD05E,
    MINT = 0x54E2C2,
    BLUE = 0x8ABFFF
};

static void route(void) {
    sim_patch_set(kind, resistance, inductance * 1e-3, capacitance * 1e-9, ratio[ratio_i][0], ratio[ratio_i][1],
                  degrees);
}

void lab_xy(bool on) {
    if (on) {
        scope_set_display(2, true);
        scope_set_acq(SCOPE_ACQ_SAMPLE);
        scope_ui_redraw();
    }
    sim_xy_set(on);
}

static void lab_fit(void) {
    const struct circuit *s = sim_patch();
    scope_run(true);
    scope_set_display(2, true);
    scope_set_acq(SCOPE_ACQ_SAMPLE);
    for (int ch = 1; ch <= 2; ch++) {
        scope_set_probe(ch, 1);
        scope_set_input(ch, SCOPE_IN_DC);
        scope_set_pos(ch, 0);
        int r = 0;
        while (r < 9 && 3.6 * scope_range_mv(r) < 1000 * s->peak)
            r++;
        scope_set_range_ch(ch, r);
    }
    unsigned tb = 0;
    double span = (kind == PATCH_TONE ? s->x_cycles : 2) / s->hz;
    while (tb + 1 < TIMEBASE_COUNT && 12 * timebase_seconds(tb) < span)
        tb++;
    scope_set_timebase(tb);
    scope_set_trigger_mv(0);
    scope_ui_redraw();
}

void lab_connect(void) {
    route();
    if (gen_present() && !gen_is_on())
        gen_output(true);
    lab_fit();
}

static double step(double value, int direction, double lo, double hi) {
    // 1, 1.5, 2.2, 3.3, 4.7, 6.8 in each decade.
    const double m[] = {1, 1.5, 2.2, 3.3, 4.7, 6.8};
    double best = direction > 0 ? hi : lo;
    for (double d = 0.1; d <= 1e8; d *= 10)
        for (unsigned i = 0; i < LEN(m); i++) {
            double n = d * m[i];
            if (direction > 0 && n > value * 1.00001 && n < best)
                best = n;
            if (direction < 0 && n < value * 0.99999 && n > best)
                best = n;
        }
    return fmax(lo, fmin(best, hi));
}

static void act(enum action id) {
    int delta =
        (id == R_DOWN || id == L_DOWN || id == C_DOWN || id == DEG_DOWN || id == FREQ_DOWN || id == AMP_DOWN) ? -1 : 1;
    switch (id) {
    case RC:
    case RL:
    case RLC:
    case TONE:
        kind = (enum circuit_type)(id - RC);
        break;
    case OUTPUT:
        if (gen_present())
            gen_output(!gen_is_on());
        break;
    case XY:
        lab_xy(!sim_xy());
        return;
    case FIT:
        route();
        lab_fit();
        return;
    case SHAPE:
        gen_load((enum gen_shape)((gen_shape_now() + 1) % (GEN_ARB + 1)), gen_is_on());
        break;
    case FREQ_DOWN:
    case FREQ_UP:
        gen_set_out_freq(step(gen_out_freq(), delta, 1, gen_freq_max(gen_shape_now())));
        break;
    case AMP_DOWN:
    case AMP_UP:
        gen_set_amplitude(lround(step(gen_amplitude_mv(), delta, 10, gen_amp_max_mv())));
        break;
    case R_DOWN:
    case R_UP:
        resistance = step(resistance, delta, 10, 100000);
        break;
    case L_DOWN:
    case L_UP:
        inductance = step(inductance, delta, 0.1, 1000);
        break;
    case C_DOWN:
    case C_UP:
        capacitance = step(capacitance, delta, 1, 10000);
        break;
    case RATIO:
        ratio_i = (ratio_i + 1) % LEN(ratio);
        break;
    case DEG_DOWN:
    case DEG_UP:
        degrees = (degrees + 15 * delta + 360) % 360;
        break;
    default:
        return;
    }
    route();
}

static void color(cairo_t *cr, int rgb) {
    cairo_set_source_rgb(cr, ((rgb >> 16) & 255) / 255., ((rgb >> 8) & 255) / 255., (rgb & 255) / 255.);
}
static void box(cairo_t *cr, double x, double y, double w, double h, int fill, int edge) {
    double r = 7;
    cairo_new_sub_path(cr);
    cairo_arc(cr, x + w - r, y + r, r, -PI / 2, 0);
    cairo_arc(cr, x + w - r, y + h - r, r, 0, PI / 2);
    cairo_arc(cr, x + r, y + h - r, r, PI / 2, PI);
    cairo_arc(cr, x + r, y + r, r, PI, 1.5 * PI);
    cairo_close_path(cr);
    color(cr, fill);
    cairo_fill_preserve(cr);
    color(cr, edge);
    cairo_set_line_width(cr, 1);
    cairo_stroke(cr);
}
static void text(cairo_t *cr, double x, double y, int size, int ink, bool bold, bool center, const char *fmt, ...) {
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    cairo_select_font_face(cr, "Helvetica Neue", CAIRO_FONT_SLANT_NORMAL,
                           bold ? CAIRO_FONT_WEIGHT_BOLD : CAIRO_FONT_WEIGHT_NORMAL);
    cairo_set_font_size(cr, size);
    cairo_text_extents_t ext;
    cairo_text_extents(cr, buf, &ext);
    color(cr, ink);
    cairo_move_to(cr, center ? x - ext.x_advance / 2 : x, y);
    cairo_show_text(cr, buf);
}
static void button(cairo_t *cr, enum action id, int x, int y, int w, const char *label, bool selected) {
    hits[nhit++] = (struct hit){x, y, w, 32, id};
    box(cr, x, y, w, 32,
        selected      ? 0x173B38
        : hover == id ? 0x2D4154
                      : CARD,
        hover == id ? WHITE
        : selected  ? MINT
                    : BORDER);
    text(cr, x + w * 0.5, y + 21, 13, selected ? MINT : WHITE, true, true, "%s", label);
}
static void adjust(cairo_t *cr, int x, int y, int w, enum action down, const char *name, const char *value) {
    text(cr, x, y - 9, 11, GREY, true, false, "%s", name);
    button(cr, down, x, y, 32, "−", false);
    button(cr, down + 1, x + w - 32, y, 32, "+", false);
    text(cr, x + w / 2, y + 22, 16, WHITE, true, true, "%s", value);
}
static void line(cairo_t *cr, double x, double y, double xx, double yy) {
    cairo_move_to(cr, x, y);
    cairo_line_to(cr, xx, yy);
}
static void plot(cairo_t *cr, const struct circuit *s, int x, int w, bool xy) {
    int y = 300, h = 172;
    box(cr, x, y, w, h, PLOT, BORDER);
    cairo_save(cr);
    cairo_rectangle(cr, x + 2, y + 2, w - 4, h - 4);
    cairo_clip(cr);
    double cx = x + w / 2., cy = y + h / 2.;
    for (int i = -10; i <= 10; i++) {
        line(cr, cx + 22 * i, y, cx + 22 * i, y + h);
        line(cr, x, cy + 22 * i, x + w, cy + 22 * i);
    }
    color(cr, 0x1B2934);
    cairo_set_line_width(cr, 1);
    cairo_stroke(cr);
    line(cr, x, cy, x + w, cy);
    line(cr, cx, y, cx, y + h);
    color(cr, 0x425668);
    cairo_stroke(cr);
    double scale = 75 / fmax(s->peak, 0.001);
    for (int ch = 0; ch < (xy ? 1 : 2); ch++) {
        for (int j = 0; j <= 4096; j++) {
            double u = j / 4096., a, b;
            circuit_sample(s, u * (kind == PATCH_TONE ? s->x_cycles : 2), &a, &b);
            double px = xy ? cx + a * scale : x + u * w, py = cy - (ch || xy ? b : a) * scale;
            if (j == 0)
                cairo_move_to(cr, px, py);
            else
                cairo_line_to(cr, px, py);
        }
        color(cr, xy ? BLUE : ch ? MINT : GOLD);
        cairo_set_line_width(cr, 1.8);
        cairo_stroke(cr);
    }
    cairo_restore(cr);
}
static void draw(cairo_t *cr) {
    const struct circuit *s = sim_patch();
    nhit = 0;
    color(cr, BG);
    cairo_paint(cr);
    cairo_set_line_width(cr, 2.4);
    color(cr, MINT);
    for (int k = 0; k <= 36; k++)
        cairo_line_to(cr, 22 + k, 32 - 9 * sin(k * PI / 18));
    cairo_stroke(cr);
    text(cr, 71, 40, 23, WHITE, true, false, "Signal bench");
    text(cr, 240, 38, 12, GREY, false, false, "HDS200   /   SIMULATOR");
    button(cr, XY, 492, 17, 138, sim_xy() ? "Scope   X–Y" : "Scope   Time", sim_xy());
    button(cr, FIT, 642, 17, 128, "Fit scope", false);

    char buf[64];
    text(cr, 22, 80, 11, GOLD, true, false, "CH1    /    AWG");
    button(cr, OUTPUT, 22, 89, 112, !gen_present() ? "No AWG" : gen_is_on() ? "Output on" : "Output off", gen_is_on());
    const char *names[] = {"Sine", "Square", "Ramp", "Pulse", "Triangle", "Arbitrary"};
    text(cr, 151, 80, 11, GREY, true, false, "WAVEFORM");
    button(cr, SHAPE, 151, 89, 123, names[gen_shape_now()], false);
    snprintf(buf, sizeof buf, "%.5g Hz", s->hz);
    if (s->hz >= 999.99)
        snprintf(buf, sizeof buf, "%.5g kHz", s->hz / 1e3);
    if (s->hz >= 999999)
        snprintf(buf, sizeof buf, "%.5g MHz", s->hz / 1e6);
    adjust(cr, 298, 89, 221, FREQ_DOWN, "FREQUENCY", buf);
    snprintf(buf, sizeof buf, "%.3g Vpp", gen_amplitude_mv() / 1000.);
    adjust(cr, 543, 89, 227, AMP_DOWN, gen_load_ohm() ? "AMPLITUDE   /   50 Ω" : "AMPLITUDE   /   HIGH Z", buf);

    text(cr, 22, 155, 11, MINT, true, false, "CH2    /    ROUTE");
    const char *labels[] = {"RC   ·   across C", "RL   ·   across R", "RLC   ·   across C", "Second sine"};
    for (int i = 0; i < 4; i++)
        button(cr, RC + i, 155 + i * 156, 134, 147, labels[i], kind == (enum circuit_type)i);
    if (kind == PATCH_TONE) {
        text(cr, 22, 193, 11, GREY, true, false, "FREQUENCY RATIO    X : Y");
        snprintf(buf, sizeof buf, "%d  :  %d", s->x_cycles, s->y_cycles);
        button(cr, RATIO, 22, 202, 225, buf, false);
        snprintf(buf, sizeof buf, "%d°", degrees);
        adjust(cr, 281, 202, 225, DEG_DOWN, "SINE PHASE", buf);
        text(cr, 545, 193, 11, GREY, true, false, "SECOND SOURCE    /    1 Vpp");
        text(cr, 545, 224, 16, MINT, true, false, "%.5g Hz", s->hz * s->y_cycles / s->x_cycles);
    } else {
        snprintf(buf, sizeof buf, "%.3g Ω", resistance);
        if (resistance >= 1000)
            snprintf(buf, sizeof buf, "%.3g kΩ", resistance / 1000);
        adjust(cr, 22, 202, 225, R_DOWN, "RESISTANCE", buf);
        if (kind != PATCH_RL) {
            snprintf(buf, sizeof buf, "%.3g nF", capacitance);
            if (capacitance >= 1000)
                snprintf(buf, sizeof buf, "%.3g µF", capacitance / 1000);
            adjust(cr, 281, 202, 225, C_DOWN, "CAPACITANCE", buf);
        }
        if (kind != PATCH_RC) {
            snprintf(buf, sizeof buf, "%.3g mH", inductance);
            adjust(cr, kind == PATCH_RL ? 281 : 545, 202, 225, L_DOWN, "INDUCTANCE", buf);
        }
        if (kind != PATCH_RLC) {
            text(cr, 545, 193, 11, GREY, true, false, "CUTOFF FREQUENCY");
            text(cr, 545, 224, 16, MINT, true, false, "%.5g Hz",
                 1 / (2 * PI * (kind == PATCH_RC ? s->r * s->c : s->l / s->r)));
        }
    }

    text(cr, 22, 282, 14, WHITE, true, false, "Time");
    text(cr, 75, 282, 12, GOLD, true, false, "CH1  Input");
    text(cr, 165, 282, 12, MINT, true, false, "CH2  Output");
    text(cr, 348, 282, 12, GREY, false, false, "%.4g ms span", 1000 * (kind == PATCH_TONE ? s->x_cycles : 2) / s->hz);
    text(cr, 484, 282, 14, WHITE, true, false, "X–Y");
    text(cr, 536, 282, 12, GREY, false, false, "CH1 horizontal    /    CH2 vertical");
    plot(cr, s, 22, 440, false);
    plot(cr, s, 484, 286, true);
    const char *metrics[] = {"CH1 RMS", "CH2 RMS", "GAIN", "PHASE"};
    for (int i = 0; i < 4; i++) {
        int x = 22 + 192 * i;
        text(cr, x, 499, 11, GREY, true, false, "%s", metrics[i]);
        if (i < 2)
            snprintf(buf, sizeof buf, "%.4g V", s->rms[i]);
        else if (!s->valid_phase)
            snprintf(buf, sizeof buf, "—");
        else if (i == 2)
            snprintf(buf, sizeof buf, "%+.2f dB", s->gain);
        else
            snprintf(buf, sizeof buf, "%+.1f°", s->phase);
        text(cr, x, 526, 21, i == 0 ? GOLD : i == 1 ? MINT : WHITE, true, false, "%s", buf);
    }
    struct sim_gen_info g;
    sim_fpga_gen_info(&g);
    if (g.on && g.amp_reg == 0xffff)
        text(cr, 22, 565, 12, GOLD, true, false,
             "Amplitude DAC at limit   ·   Plots still show ideal requested levels");
    else
        text(cr, 22, 565, 12, GREY, false, false,
             "Ideal high-Z nodes   ·   Total RMS   ·   Gain and phase at the fundamental");
    text(cr, 580, 565, 12, sim_fpga_preset() == SIM_SIG_PATCH ? MINT : GOLD, true, false, "%s",
         sim_fpga_preset() == SIM_SIG_PATCH ? "Connected to scope" : "Detached   ·   Fit to connect");
}

static enum action hit(double x, double y) {
    for (unsigned i = 0; i < nhit; i++) {
        struct hit h = hits[i];
        if (x >= h.x && x < h.x + h.w && y >= h.y && y < h.y + h.h)
            return h.id;
    }
    return NONE;
}

void lab_close(void) {
    if (surface)
        cairo_surface_destroy(surface);
    if (texture)
        SDL_DestroyTexture(texture);
    if (renderer)
        SDL_DestroyRenderer(renderer);
    if (window)
        SDL_DestroyWindow(window);
    surface = NULL;
    texture = NULL;
    renderer = NULL;
    window = NULL;
    hover = NONE;
}

// Keep the scope visible when both windows fit on the same display.
static void place_beside(SDL_Window *scope) {
    SDL_Rect bounds;
    int x, y, w, h;
    if (!scope || !SDL_GetDisplayUsableBounds(SDL_GetDisplayForWindow(scope), &bounds) ||
        !SDL_GetWindowPosition(scope, &x, &y) || !SDL_GetWindowSize(scope, &w, &h))
        return;
    int gap = 16, left = bounds.x, right = left + bounds.w;
    if (bounds.w < w + W + gap || bounds.h < H + 32)
        return;
    int panel = x + w + gap;
    if (panel + W > right) {
        if (x >= left + W + gap) {
            panel = x - W - gap;
        } else {
            x = left + (bounds.w - w - W - gap) / 2;
            SDL_SetWindowPosition(scope, x, y);
            panel = x + w + gap;
        }
    }
    SDL_SetWindowPosition(window, panel, bounds.y + (bounds.h - H + 32) / 2);
}

bool lab_toggle(SDL_Window *scope) {
    if (window) {
        lab_close();
        return false;
    }
    window = SDL_CreateWindow("HDS200  ·  Signal bench", W, H, SDL_WINDOW_HIGH_PIXEL_DENSITY);
    if (window)
        renderer = SDL_CreateRenderer(window, NULL);
    if (renderer)
        texture = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, W * 2, H * 2);
    surface = cairo_image_surface_create(CAIRO_FORMAT_ARGB32, W * 2, H * 2);
    if (!texture || cairo_surface_status(surface) != CAIRO_STATUS_SUCCESS) {
        fprintf(stderr, "Cannot open signal bench: %s\n", SDL_GetError());
        lab_close();
        return false;
    }
    place_beside(scope);
    lab_connect();
    last = 0;
    lab_render();
    return true;
}

bool lab_event(const SDL_Event *e) {
    if (!window || SDL_GetWindowFromEvent(e) != window)
        return false;
    if (e->type == SDL_EVENT_WINDOW_CLOSE_REQUESTED)
        lab_close();
    else if (e->type == SDL_EVENT_KEY_DOWN && !e->key.repeat) {
        if (e->key.key == SDLK_ESCAPE || e->key.key == SDLK_B)
            lab_close();
        else if (e->key.key == SDLK_X)
            act(XY);
        else if (e->key.key == SDLK_Q && (e->key.mod & (SDL_KMOD_GUI | SDL_KMOD_CTRL)))
            return false;
    } else if (e->type == SDL_EVENT_MOUSE_MOTION)
        hover = hit(e->motion.x, e->motion.y);
    else if (e->type == SDL_EVENT_WINDOW_MOUSE_LEAVE)
        hover = NONE;
    else if (e->type == SDL_EVENT_MOUSE_BUTTON_DOWN && e->button.button == SDL_BUTTON_LEFT)
        act(hit(e->button.x, e->button.y));
    return true;
}

static void paint(cairo_surface_t *target) {
    cairo_t *cr = cairo_create(target);
    cairo_scale(cr, 2, 2);
    draw(cr);
    cairo_destroy(cr);
    cairo_surface_flush(target);
}

void lab_render(void) {
    if (!window || (last && SDL_GetTicks() - last < 40))
        return;
    last = SDL_GetTicks();
    paint(surface);
    SDL_UpdateTexture(texture, NULL, cairo_image_surface_get_data(surface), cairo_image_surface_get_stride(surface));
    SDL_RenderTexture(renderer, texture, NULL, NULL);
    SDL_RenderPresent(renderer);
}

// Use the normal SDL window, renderer and click dispatcher with a dummy
// video driver for headless integration tests. No real input events are sent.
static bool click_at(int x, int y) {
    SDL_Event e = {0};
    e.type = SDL_EVENT_MOUSE_BUTTON_DOWN;
    e.button.windowID = SDL_GetWindowID(window);
    e.button.button = SDL_BUTTON_LEFT;
    e.button.x = x;
    e.button.y = y;
    return lab_event(&e);
}

bool lab_preview(const char *dir) {
    SDL_SetHintWithPriority(SDL_HINT_VIDEO_DRIVER, "dummy", SDL_HINT_OVERRIDE);
    if (!SDL_Init(SDL_INIT_VIDEO) || !lab_toggle(NULL)) {
        fprintf(stderr, "Headless SDL bench failed: %s\n", SDL_GetError());
        SDL_Quit();
        return false;
    }
    char path[1024];
    const struct circuit *s = sim_patch();
    bool ok = fabs(s->pp[0] - 1) < 1e-5 && fabs(s->rms[0] - sqrt(0.125)) < 1e-5 && fabs(s->gain + 2.76) < 0.01 &&
              fabs(s->phase + 43.3) < 0.05;
    ok &= click_at(72, 100) && !gen_is_on() && sim_patch()->peak == 0;
    ok &= click_at(72, 100) && gen_is_on();
    ok &= click_at(237, 218) && sim_patch()->r == 1500;
    ok &= click_at(37, 218) && sim_patch()->r == 1000;
    ok &= click_at(530, 33) && !sim_xy();
    ok &= click_at(530, 33) && sim_xy();
    ok &= click_at(506, 107) && fabs(sim_patch()->hz - 1500) < 0.01;
    ok &= click_at(316, 107) && fabs(sim_patch()->hz - 1000) < 0.01;
    ok &= click_at(750, 107) && fabs(sim_patch()->pp[0] - 1.5) < 1e-5;
    ok &= click_at(564, 107) && fabs(sim_patch()->pp[0] - 1) < 1e-5;
    for (int i = 1; i <= GEN_ARB + 1; i++) {
        ok &= click_at(180, 107) && gen_shape_now() == (enum gen_shape)(i % (GEN_ARB + 1));
        ok &= isfinite(sim_patch()->rms[1]);
    }
    sim_fpga_set_preset(SIM_SIG_UART);
    ok &= click_at(700, 33) && sim_fpga_preset() == SIM_SIG_PATCH;
    for (int i = 0; i < 4; i++) {
        ok &= click_at(170 + i * 156, 145) && sim_patch()->type == (enum circuit_type)i;
        paint(surface);
        snprintf(path, sizeof path, "%s/patch-%s.png", dir, ((const char *[]){"rc", "rl", "rlc", "tone"})[i]);
        ok &= cairo_surface_write_to_png(surface, path) == CAIRO_STATUS_SUCCESS;
    }
    ok &= click_at(100, 218) && sim_patch()->x_cycles == 3 && sim_patch()->y_cycles == 4;
    ok &= click_at(490, 218) && sim_patch()->degrees == 105;
    SDL_Event close = {0};
    close.type = SDL_EVENT_WINDOW_CLOSE_REQUESTED;
    close.window.windowID = SDL_GetWindowID(window);
    ok &= lab_event(&close) && !window;
    lab_close();
    SDL_Quit();
    printf("Signal bench controls and measurements: %s\n", ok ? "passed" : "failed");
    return ok;
}
