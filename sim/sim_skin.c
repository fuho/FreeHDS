// Photorealistic OWON HDS200-series transparent floating device skin (Cairo + lossless studio PNG).
#include "sim_skin.h"

#include <SDL3/SDL_stdinc.h>
#include <cairo.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "keys.h"
#include "sim_fpga.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const struct sim_model_skin MODELS[] = {
    {"HDS272S",  "70MHz",  "HDS272S_1",  true,  false},
    {"HDS272",   "70MHz",  "HDS272_1",   false, false},
    {"HDS242S",  "40MHz",  "HDS242S_1",  true,  false},
    {"HDS242",   "40MHz",  "HDS242_1",   false, false},
    {"HDS25S",   "25MHz",  "HDS2-25S_1", true,  false},
    {"HDS25",    "25MHz",  "HDS2-25_1",  false, false},
    {"HDS2102S", "100MHz", "HDS272S_1",  true,  true},
    {"HDS2202S", "200MHz", "HDS272S_1",  true,  true},
};
#define NUM_MODELS ((int)(sizeof MODELS / sizeof MODELS[0]))

// Exact physical button rects measured in 1515 x 3118 device space
static const struct sim_btn_def BTNS[19] = {
    {KEY_F1,        224, 1370, 197, 133, 36, false, "F1 · Scale / hold: Probe",      "1"},
    {KEY_F2,        511, 1370, 196, 134, 36, false, "F2 · Position / hold: Home",    "2"},
    {KEY_F3,        798, 1371, 196, 133, 36, false, "F3 · Trigger / hold: 50%",      "3"},
    {KEY_F4,       1084, 1373, 197, 132, 36, false, "F4 · Analyze / Cursors",        "4"},

    {KEY_MODE,      224, 1602, 198, 146, 36, false, "Mode · Meter / hold: Gen",      "M"},
    {KEY_CH12,      511, 1602, 197, 148, 36, false, "CH1/2 · Toggle CH2",            "C"},
    {KEY_HOR,       798, 1602, 197, 152, 36, false, "HOR · Timebase",                "H"},
    {KEY_BACK,     1084, 1602, 198, 153, 36, false, "Back / Exit menu",              "Esc"},

    {KEY_SYSTEM,    224, 1825, 198, 145, 36, false, "System · Settings",             "S"},
    {KEY_MEASURE,  1084, 1825, 198, 155, 36, false, "Measure / Range",               "E"},

    {KEY_SAVE,      224, 2047, 198, 143, 36, false, "Save · Screenshot PNG",         "P"},
    {KEY_AUTO,     1084, 2049, 198, 150, 36, false, "Auto Setup",                    "A"},

    {KEY_UP,        659, 1784, 185,  99, 46, true,  "Up (hold to repeat)",           "↑"},
    {KEY_DOWN,      657, 2102, 186,  99, 46, true,  "Down (hold to repeat)",         "↓"},
    {KEY_LEFT,      541, 1900, 102, 185, 46, true,  "Left (hold to repeat)",         "←"},
    {KEY_RIGHT,     860, 1900, 101, 185, 46, true,  "Right (hold to repeat)",        "→"},

    {SIM_KEY_POWER, 248, 2263, 152, 121, 28, false, "Power (hold 1s off / 0.4s on)", "—"},
    {KEY_TRIG,      651, 2268, 201, 156, 38, false, "Trig / Δ · Edge slope",         "T"},
    {KEY_PLAY,     1080, 2258, 198, 138, 36, false, "Run/Stop / hold: Gen output",   "Space"},
};

static cairo_surface_t *g_body;
static int g_body_w, g_body_h, g_body_stride;
static const uint8_t *g_body_data;

int sim_skin_model_count(void) { return NUM_MODELS; }

const struct sim_model_skin *sim_skin_model_info(int idx) {
    if (idx < 0 || idx >= NUM_MODELS) idx = 0;
    return &MODELS[idx];
}

int sim_skin_find_model(const char *name) {
    if (!name || !name[0]) return 0;
    for (int i = 0; i < NUM_MODELS; i++) {
        if (SDL_strcasecmp(MODELS[i].name, name) == 0) return i;
    }
    return 0;
}

const char *sim_skin_key_hint(int key) {
    for (int i = 0; i < 19; i++) {
        if (BTNS[i].key == key) return BTNS[i].label;
    }
    return NULL;
}

bool sim_skin_init(const char *body_png_path) {
    sim_skin_shutdown();
    g_body = cairo_image_surface_create_from_png(body_png_path);
    if (cairo_surface_status(g_body) != CAIRO_STATUS_SUCCESS) {
        fprintf(stderr, "sim_skin: failed to load %s: %s\n",
                body_png_path, cairo_status_to_string(cairo_surface_status(g_body)));
        cairo_surface_destroy(g_body);
        g_body = NULL;
        return false;
    }
    g_body_w = cairo_image_surface_get_width(g_body);
    g_body_h = cairo_image_surface_get_height(g_body);
    g_body_stride = cairo_image_surface_get_stride(g_body);
    g_body_data = cairo_image_surface_get_data(g_body);
    return true;
}

void sim_skin_shutdown(void) {
    if (g_body) {
        cairo_surface_destroy(g_body);
        g_body = NULL;
        g_body_data = NULL;
        g_body_w = g_body_h = g_body_stride = 0;
    }
}

static bool pt_in_rect(const struct sim_rect *r, int x, int y) {
    return x >= r->x && x < r->x + r->w && y >= r->y && y < r->y + r->h;
}

bool sim_skin_point_on_body(const struct sim_layout *L, int px, int py) {
    if (!g_body_data || !pt_in_rect(&L->dev, px, py)) return false;
    int bx = (int)(((double)(px - L->dev.x) / (double)L->dev.w) * (double)g_body_w);
    int by = (int)(((double)(py - L->dev.y) / (double)L->dev.h) * (double)g_body_h);
    if (bx < 0 || bx >= g_body_w || by < 0 || by >= g_body_h) return false;
    uint32_t p = ((const uint32_t *)(g_body_data + by * g_body_stride))[bx];
    return ((p >> 24) & 0xFFU) > 16U;
}

static void rounded_rect_path(cairo_t *cr, double x, double y, double w, double h, double r) {
    if (r > w * 0.5) r = w * 0.5;
    if (r > h * 0.5) r = h * 0.5;
    cairo_new_sub_path(cr);
    cairo_arc(cr, x + w - r, y + r, r, -M_PI * 0.5, 0);
    cairo_arc(cr, x + w - r, y + h - r, r, 0, M_PI * 0.5);
    cairo_arc(cr, x + r, y + h - r, r, M_PI * 0.5, M_PI);
    cairo_arc(cr, x + r, y + r, r, M_PI, M_PI * 1.5);
    cairo_close_path(cr);
}

static void btn_path(cairo_t *cr, const struct sim_btn_def *b, double dx, double dy, double sx, double sy) {
    double x = dx + b->x * sx;
    double y = dy + b->y * sy;
    double w = b->w * sx;
    double h = b->h * sy;
    if (b->is_oval) {
        cairo_save(cr);
        cairo_translate(cr, x + w * 0.5, y + h * 0.5);
        cairo_scale(cr, w * 0.5, h * 0.5);
        cairo_new_sub_path(cr);
        cairo_arc(cr, 0, 0, 1.0, 0, 2.0 * M_PI);
        cairo_close_path(cr);
        cairo_restore(cr);
    } else {
        rounded_rect_path(cr, x, y, w, h, b->r * sx);
    }
}

void sim_skin_layout(int win_w, int win_h, double dpi, enum sim_dd_kind dd, struct sim_layout *L) {
    memset(L, 0, sizeof *L);
    if (dpi < 1.0) dpi = 1.0;
    L->win_w = win_w;
    L->win_h = win_h;
    L->dpi = dpi;
    L->hud_zone_h = (int)lround(38.0 * dpi);

    int pad_x = (int)lround(16.0 * dpi);
    int pad_bot = (int)lround(18.0 * dpi);
    int avail_w = win_w - pad_x * 2;
    int avail_h = win_h - L->hud_zone_h - pad_bot;
    if (avail_w < 100) avail_w = 100;
    if (avail_h < 200) avail_h = 200;

    double aspect = SIM_DEV_W / SIM_DEV_H;
    int dw = avail_w;
    int dh = (int)lround((double)dw / aspect);
    if (dh > avail_h) {
        dh = avail_h;
        dw = (int)lround((double)dh * aspect);
    }
    L->dev.x = (win_w - dw) / 2;
    L->dev.y = L->hud_zone_h + (avail_h - dh) / 2;
    L->dev.w = dw;
    L->dev.h = dh;

    double sx = (double)dw / SIM_DEV_W;
    double sy = (double)dh / SIM_DEV_H;

    // Active LCD sits flush inside the dark matte glass cutout
    L->lcd.x = L->dev.x + (int)lround(206.0 * sx);
    L->lcd.y = L->dev.y + (int)lround(349.0 * sy);
    L->lcd.w = (int)lround(1104.0 * sx);
    L->lcd.h = (int)lround(850.0 * sy);

    // Always-active bezel model dropdown hitbox
    L->bezel_model.x = L->dev.x + (int)lround(582.0 * sx);
    L->bezel_model.y = L->dev.y + (int)lround(224.0 * sy);
    L->bezel_model.w = (int)lround(378.0 * sx);
    L->bezel_model.h = (int)lround(100.0 * sy);

    // Physical buttons
    for (int i = 0; i < 19; i++) {
        L->btns[i].x = L->dev.x + (int)lround(BTNS[i].x * sx);
        L->btns[i].y = L->dev.y + (int)lround(BTNS[i].y * sy);
        L->btns[i].w = (int)lround(BTNS[i].w * sx);
        L->btns[i].h = (int)lround(BTNS[i].h * sy);
    }

    // Compact centered floating top HUD pill (shown on top hover / right-click / dropdown)
    int ph = (int)lround(30.0 * dpi);
    int gap = (int)lround(5.0 * dpi);
    int pad_p = (int)lround(5.0 * dpi);
    int cw = (int)lround(22.0 * dpi);
    int mw = (int)lround(134.0 * dpi);
    int sw = (int)lround(96.0 * dpi);
    int hw = (int)lround(24.0 * dpi);
    int max_pw = win_w - (int)lround(20.0 * dpi);
    int pw = pad_p * 2 + cw + gap + mw + gap + sw + gap + hw;
    if (pw > max_pw) {
        int shrink = pw - max_pw;
        mw -= shrink * 6 / 10;
        sw -= shrink - shrink * 6 / 10;
        if (mw < (int)lround(96.0 * dpi)) mw = (int)lround(96.0 * dpi);
        if (sw < (int)lround(72.0 * dpi)) sw = (int)lround(72.0 * dpi);
        pw = pad_p * 2 + cw + gap + mw + gap + sw + gap + hw;
    }
    int px = (win_w - pw) / 2;
    int py = (L->hud_zone_h - ph) / 2;
    int bh = ph - (int)lround(6.0 * dpi);
    int by = py + (ph - bh) / 2;

    L->hud_pill  = (struct sim_rect){px, py, pw, ph};
    L->btn_close = (struct sim_rect){px + pad_p, py + (ph - cw) / 2, cw, cw};
    L->btn_model = (struct sim_rect){L->btn_close.x + cw + gap, by, mw, bh};
    L->btn_sig   = (struct sim_rect){L->btn_model.x + mw + gap, by, sw, bh};
    L->btn_help  = (struct sim_rect){L->btn_sig.x + sw + gap, by, hw, bh};

    // Floating dropdown geometry
    L->dd_item_h = (int)lround(28.0 * dpi);
    int pad_dd = (int)lround(6.0 * dpi);
    if (dd == SIM_DD_MODEL_TOP) {
        int w = (int)lround(212.0 * dpi);
        int h = NUM_MODELS * L->dd_item_h + pad_dd * 2;
        int x = L->btn_model.x;
        if (x + w > win_w - 8) x = win_w - w - 8;
        if (x < 8) x = 8;
        L->dd_box = (struct sim_rect){x, L->hud_pill.y + L->hud_pill.h + (int)lround(4.0 * dpi), w, h};
    } else if (dd == SIM_DD_MODEL_BEZEL) {
        int w = (int)lround(212.0 * dpi);
        int h = NUM_MODELS * L->dd_item_h + pad_dd * 2;
        int x = L->bezel_model.x;
        if (x + w > win_w - 8) x = win_w - w - 8;
        if (x < 8) x = 8;
        int y = L->bezel_model.y + L->bezel_model.h + (int)lround(4.0 * dpi);
        if (y + h > win_h - 8) y = win_h - h - 8;
        L->dd_box = (struct sim_rect){x, y, w, h};
    } else if (dd == SIM_DD_SIGNAL) {
        int w = (int)lround(156.0 * dpi);
        int h = SIM_SIG_COUNT * L->dd_item_h + pad_dd * 2;
        int x = L->btn_sig.x;
        if (x + w > win_w - 8) x = win_w - w - 8;
        if (x < 8) x = 8;
        L->dd_box = (struct sim_rect){x, L->hud_pill.y + L->hud_pill.h + (int)lround(4.0 * dpi), w, h};
    }
}

struct sim_hit sim_skin_hit_test(const struct sim_layout *L, enum sim_dd_kind dd, bool show_hud, int px, int py) {
    // 1. Open dropdown takes priority
    if (dd != SIM_DD_NONE) {
        if (pt_in_rect(&L->dd_box, px, py)) {
            int pad_dd = (int)lround(6.0 * L->dpi);
            int idx = (py - (L->dd_box.y + pad_dd)) / L->dd_item_h;
            if (dd == SIM_DD_SIGNAL) {
                if (idx >= 0 && idx < SIM_SIG_COUNT) return (struct sim_hit){SIM_HIT_DD_SIGNAL, idx};
            } else {
                if (idx >= 0 && idx < NUM_MODELS) return (struct sim_hit){SIM_HIT_DD_MODEL, idx};
            }
            return (struct sim_hit){SIM_HIT_NONE, 0};
        }
    }

    // 2. Floating top HUD pill controls (only when visible)
    if (show_hud) {
        if (pt_in_rect(&L->btn_close, px, py)) return (struct sim_hit){SIM_HIT_BAR_CLOSE, 0};
        if (pt_in_rect(&L->btn_model, px, py)) return (struct sim_hit){SIM_HIT_BAR_MODEL, 0};
        if (pt_in_rect(&L->btn_sig, px, py))   return (struct sim_hit){SIM_HIT_BAR_SIGNAL, 0};
        if (pt_in_rect(&L->btn_help, px, py))  return (struct sim_hit){SIM_HIT_BAR_HELP, 0};
    }

    // 3. Bezel model badge (always active!)
    if (pt_in_rect(&L->bezel_model, px, py)) return (struct sim_hit){SIM_HIT_BEZEL_MODEL, 0};

    // 4. Physical buttons (with ellipse check for D-pad arrows)
    for (int i = 0; i < 19; i++) {
        const struct sim_rect *r = &L->btns[i];
        if (!pt_in_rect(r, px, py)) continue;
        if (BTNS[i].is_oval) {
            double cx = r->x + r->w * 0.5, cy = r->y + r->h * 0.5;
            double rx = r->w * 0.5, ry = r->h * 0.5;
            double nx = (px - cx) / rx, ny = (py - cy) / ry;
            if (nx * nx + ny * ny > 1.08) continue;
        }
        return (struct sim_hit){SIM_HIT_BTN, BTNS[i].key};
    }

    return (struct sim_hit){SIM_HIT_NONE, 0};
}

static void draw_bezel_branding(cairo_t *cr, const struct sim_layout *L, int model_idx) {
    const struct sim_model_skin *m = sim_skin_model_info(model_idx);
    double sx = (double)L->dev.w / SIM_DEV_W;
    double sy = (double)L->dev.h / SIM_DEV_H;
    double ox = (double)L->dev.x;
    double oy = (double)L->dev.y;

    cairo_save(cr);
    cairo_rectangle(cr, ox + 580.0 * sx, oy + 218.0 * sy, 748.0 * sx, 112.0 * sy);
    cairo_clip(cr);

    cairo_select_font_face(cr, "Helvetica Neue", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_NORMAL);
    cairo_set_font_size(cr, 68.0 * sx);
    cairo_set_source_rgb(cr, 218.0 / 255.0, 222.0 / 255.0, 226.0 / 255.0);
    cairo_move_to(cr, ox + 594.0 * sx, oy + 299.0 * sy);
    cairo_show_text(cr, m->name);

    cairo_text_extents_t ext;
    cairo_select_font_face(cr, "Helvetica Neue", CAIRO_FONT_SLANT_ITALIC, CAIRO_FONT_WEIGHT_BOLD);
    cairo_set_font_size(cr, 34.0 * sx);
    cairo_text_extents(cr, m->bw, &ext);
    cairo_set_source_rgb(cr, 206.0 / 255.0, 211.0 / 255.0, 218.0 / 255.0);
    cairo_move_to(cr, ox + 1310.0 * sx - (ext.x_bearing + ext.width), oy + 266.0 * sy);
    cairo_show_text(cr, m->bw);

    const char *sub = "Handheld oscilloscope";
    cairo_select_font_face(cr, "Helvetica Neue", CAIRO_FONT_SLANT_ITALIC, CAIRO_FONT_WEIGHT_NORMAL);
    cairo_set_font_size(cr, 30.5 * sx);
    cairo_text_extents(cr, sub, &ext);
    cairo_set_source_rgb(cr, 198.0 / 255.0, 204.0 / 255.0, 212.0 / 255.0);
    cairo_move_to(cr, ox + 1310.0 * sx - (ext.x_bearing + ext.width), oy + 301.0 * sy);
    cairo_show_text(cr, sub);

    cairo_restore(cr);
}

void sim_skin_render_static(uint32_t *argb, int stride_px, const struct sim_layout *L, int model_idx) {
    cairo_surface_t *surf = cairo_image_surface_create_for_data(
        (unsigned char *)argb, CAIRO_FORMAT_ARGB32, L->win_w, L->win_h, stride_px * 4);
    cairo_t *cr = cairo_create(surf);

    // Fully transparent canvas so the physical OWON chassis floats directly on the desktop
    cairo_save(cr);
    cairo_set_operator(cr, CAIRO_OPERATOR_CLEAR);
    cairo_paint(cr);
    cairo_restore(cr);

    // Soft exact-silhouette drop shadow (uses g_body alpha so chamfered corners have zero boxy halo)
    if (g_body) {
        static const struct { double ox, oy, a; } passes[] = {
            {-2.0,  2.5, 0.055}, { 2.0,  2.5, 0.055},
            {-3.5,  4.0, 0.045}, { 3.5,  4.0, 0.045},
            { 0.0,  5.5, 0.075}, { 0.0,  8.5, 0.060},
            {-5.0,  7.0, 0.032}, { 5.0,  7.0, 0.032},
            { 0.0, 12.0, 0.042},
        };
        double sx = (double)L->dev.w / (double)g_body_w;
        double sy = (double)L->dev.h / (double)g_body_h;
        for (size_t i = 0; i < sizeof passes / sizeof passes[0]; i++) {
            cairo_save(cr);
            cairo_translate(cr, L->dev.x + passes[i].ox * L->dpi, L->dev.y + passes[i].oy * L->dpi);
            cairo_scale(cr, sx, sy);
            cairo_set_source_rgba(cr, 0.0, 0.0, 0.0, passes[i].a);
            cairo_mask_surface(cr, g_body, 0, 0);
            cairo_restore(cr);
        }
    }

    // Photorealistic OWON HDS200 body image
    if (g_body) {
        cairo_save(cr);
        cairo_translate(cr, L->dev.x, L->dev.y);
        cairo_scale(cr, (double)L->dev.w / (double)g_body_w, (double)L->dev.h / (double)g_body_h);
        cairo_set_source_surface(cr, g_body, 0, 0);
        cairo_pattern_set_filter(cairo_get_source(cr), CAIRO_FILTER_BEST);
        cairo_paint(cr);
        cairo_restore(cr);
    }

    draw_bezel_branding(cr, L, model_idx);

    cairo_destroy(cr);
    cairo_surface_destroy(surf);
}

static void draw_play_led(cairo_t *cr, const struct sim_layout *L, bool green, bool pressed) {
    const struct sim_btn_def *b = &BTNS[18]; // KEY_PLAY
    double sx = (double)L->dev.w / SIM_DEV_W;
    double sy = (double)L->dev.h / SIM_DEV_H;
    double ox = (double)L->dev.x;
    double oy = (double)L->dev.y;
    // Camera looks slightly upward, so pressing moves the keycap slightly UP into the housing
    double shift_y = pressed ? -4.0 * sy : 0.0;
    double cx = ox + (b->x + b->w * 0.5) * sx;
    double cy = oy + (b->y + b->h * 0.5) * sy + shift_y;
    double rx = b->w * 0.55 * sx;

    double lr = green ? 0.14 : 0.96;
    double lg = green ? 0.92 : 0.19;
    double lb = green ? 0.34 : 0.17;

    // 1. Subtle outer silicone halo bleed
    cairo_save(cr);
    cairo_pattern_t *halo = cairo_pattern_create_radial(cx, cy, rx * 0.35, cx, cy, rx * 1.45);
    cairo_pattern_add_color_stop_rgba(halo, 0.0, lr, lg, lb, 0.36);
    cairo_pattern_add_color_stop_rgba(halo, 0.65, lr, lg, lb, 0.12);
    cairo_pattern_add_color_stop_rgba(halo, 1.0, lr, lg, lb, 0.0);
    cairo_set_source(cr, halo);
    cairo_arc(cr, cx, cy, rx * 1.45, 0, 2.0 * M_PI);
    cairo_fill(cr);
    cairo_pattern_destroy(halo);
    cairo_restore(cr);

    // 2. Translucent keycap backlight over real silicone key pixels
    cairo_save(cr);
    btn_path(cr, b, ox, oy, sx, sy);
    cairo_clip(cr);

    if (g_body) {
        cairo_save(cr);
        cairo_set_operator(cr, CAIRO_OPERATOR_OVER);
        if (pressed) {
            cairo_set_source_rgba(cr, 0.02, 0.02, 0.03, 0.58);
            cairo_paint(cr);
        }
        cairo_translate(cr, ox, oy + shift_y);
        cairo_scale(cr, (double)L->dev.w / (double)g_body_w, (double)L->dev.h / (double)g_body_h);
        cairo_set_source_surface(cr, g_body, 0, 0);
        cairo_pattern_set_filter(cairo_get_source(cr), CAIRO_FILTER_BEST);
        cairo_paint(cr);
        cairo_restore(cr);
    }

    cairo_pattern_t *mul = cairo_pattern_create_radial(cx, cy, rx * 0.08, cx, cy, rx * 1.15);
    if (green) {
        cairo_pattern_add_color_stop_rgba(mul, 0.0, 0.24, 1.0, 0.42, 0.96);
        cairo_pattern_add_color_stop_rgba(mul, 0.72, 0.12, 0.80, 0.28, 0.92);
        cairo_pattern_add_color_stop_rgba(mul, 1.0, 0.08, 0.52, 0.20, 0.86);
    } else {
        cairo_pattern_add_color_stop_rgba(mul, 0.0, 1.0, 0.24, 0.20, 0.96);
        cairo_pattern_add_color_stop_rgba(mul, 0.72, 0.88, 0.14, 0.12, 0.92);
        cairo_pattern_add_color_stop_rgba(mul, 1.0, 0.58, 0.08, 0.08, 0.86);
    }
    cairo_set_operator(cr, CAIRO_OPERATOR_ATOP);
    cairo_set_source(cr, mul);
    cairo_paint(cr);
    cairo_pattern_destroy(mul);

    // Multiply dark printed ▶/❚❚ glyph back on top so it stays razor-sharp
    if (g_body) {
        cairo_save(cr);
        cairo_set_operator(cr, CAIRO_OPERATOR_MULTIPLY);
        cairo_translate(cr, ox, oy + shift_y);
        cairo_scale(cr, (double)L->dev.w / (double)g_body_w, (double)L->dev.h / (double)g_body_h);
        cairo_set_source_surface(cr, g_body, 0, 0);
        cairo_pattern_set_filter(cairo_get_source(cr), CAIRO_FILTER_BEST);
        cairo_paint_with_alpha(cr, 0.95);
        cairo_restore(cr);
    }

    // 3. Soft internal LED glow via screen operator
    cairo_pattern_t *scr = cairo_pattern_create_radial(cx, cy, 0, cx, cy, rx * 0.88);
    cairo_pattern_add_color_stop_rgba(scr, 0.0, lr, lg, lb, 0.36);
    cairo_pattern_add_color_stop_rgba(scr, 1.0, lr, lg, lb, 0.0);
    cairo_set_operator(cr, CAIRO_OPERATOR_SCREEN);
    cairo_set_source(cr, scr);
    cairo_paint(cr);
    cairo_pattern_destroy(scr);

    if (pressed) {
        // Subtle shadow around the recessed bottom/perimeter lip
        cairo_set_operator(cr, CAIRO_OPERATOR_OVER);
        btn_path(cr, b, ox, oy, sx, sy);
        cairo_set_source_rgba(cr, 0.0, 0.0, 0.0, 0.45);
        cairo_set_line_width(cr, 2.8 * L->dpi);
        cairo_stroke(cr);
    }

    cairo_set_operator(cr, CAIRO_OPERATOR_OVER);
    btn_path(cr, b, ox, oy, sx, sy);
    cairo_set_source_rgba(cr, lr, lg, lb, 0.48);
    cairo_set_line_width(cr, 1.4 * L->dpi);
    cairo_stroke(cr);
    cairo_restore(cr);
}

static void draw_pressed_button(cairo_t *cr, const struct sim_layout *L, int key) {
    int idx = -1;
    for (int i = 0; i < 19; i++) {
        if (BTNS[i].key == key) { idx = i; break; }
    }
    if (idx < 0 || !g_body) return;
    const struct sim_btn_def *b = &BTNS[idx];
    double sx = (double)L->dev.w / SIM_DEV_W;
    double sy = (double)L->dev.h / SIM_DEV_H;
    double ox = (double)L->dev.x;
    double oy = (double)L->dev.y;
    // Camera angle shows the bottom skirt of the keys, so pressing moves UP slightly (-4.0)
    double shift_y = -4.0 * sy;

    cairo_save(cr);
    btn_path(cr, b, ox, oy, sx, sy);
    cairo_clip(cr);

    // Dark recessed housing well visible at the bottom edge as key moves up
    cairo_set_source_rgba(cr, 0.02, 0.02, 0.03, 0.62);
    cairo_paint(cr);

    // Real button crop shifted slightly upward
    cairo_save(cr);
    cairo_translate(cr, ox, oy + shift_y);
    cairo_scale(cr, (double)L->dev.w / (double)g_body_w, (double)L->dev.h / (double)g_body_h);
    cairo_set_source_surface(cr, g_body, 0, 0);
    cairo_pattern_set_filter(cairo_get_source(cr), CAIRO_FILTER_BEST);
    cairo_paint(cr);
    cairo_restore(cr);

    // Subtle darkening as it sinks into the bezel
    cairo_set_source_rgba(cr, 0.0, 0.0, 0.0, 0.14);
    cairo_paint(cr);

    // Recessed lip shadow around perimeter (heavier along the bottom edge)
    cairo_save(cr);
    btn_path(cr, b, ox, oy + 1.0 * sy, sx, sy);
    cairo_set_source_rgba(cr, 0.0, 0.0, 0.0, 0.44);
    cairo_set_line_width(cr, 3.0 * L->dpi);
    cairo_stroke(cr);
    cairo_restore(cr);

    cairo_restore(cr);
}

static void draw_hover_button(cairo_t *cr, const struct sim_layout *L, int key) {
    int idx = -1;
    for (int i = 0; i < 19; i++) {
        if (BTNS[i].key == key) { idx = i; break; }
    }
    if (idx < 0) return;
    double sx = (double)L->dev.w / SIM_DEV_W;
    double sy = (double)L->dev.h / SIM_DEV_H;
    cairo_save(cr);
    btn_path(cr, &BTNS[idx], (double)L->dev.x, (double)L->dev.y, sx, sy);
    cairo_set_source_rgba(cr, 1.0, 1.0, 1.0, 0.06);
    cairo_fill_preserve(cr);
    cairo_set_source_rgba(cr, 0.65, 0.82, 1.0, 0.35);
    cairo_set_line_width(cr, 1.4 * L->dpi);
    cairo_stroke(cr);
    cairo_restore(cr);
}

static void draw_chevron(cairo_t *cr, double cx, double cy, double sz, double r, double g, double b, double a) {
    cairo_set_source_rgba(cr, r, g, b, a);
    cairo_set_line_width(cr, sz * 0.36);
    cairo_set_line_cap(cr, CAIRO_LINE_CAP_ROUND);
    cairo_set_line_join(cr, CAIRO_LINE_JOIN_ROUND);
    cairo_move_to(cr, cx - sz, cy - sz * 0.45);
    cairo_line_to(cr, cx, cy + sz * 0.55);
    cairo_line_to(cr, cx + sz, cy - sz * 0.45);
    cairo_stroke(cr);
}

static void draw_pill_btn(cairo_t *cr, const struct sim_rect *r, double dpi, const char *text,
                          bool hover, bool active, bool has_chevron) {
    rounded_rect_path(cr, r->x + 0.5, r->y + 0.5, r->w - 1.0, r->h - 1.0, 6.0 * dpi);
    if (active)      cairo_set_source_rgba(cr, 0.22, 0.35, 0.54, 0.96);
    else if (hover)  cairo_set_source_rgba(cr, 0.22, 0.26, 0.33, 0.96);
    else             cairo_set_source_rgba(cr, 0.16, 0.18, 0.24, 0.92);
    cairo_fill_preserve(cr);
    cairo_set_source_rgba(cr, active ? 0.45 : hover ? 0.38 : 0.28,
                          active ? 0.66 : hover ? 0.44 : 0.33,
                          active ? 0.92 : hover ? 0.54 : 0.42, 0.92);
    cairo_set_line_width(cr, 0.9 * dpi);
    cairo_stroke(cr);

    cairo_select_font_face(cr, "Helvetica Neue", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_NORMAL);
    cairo_set_font_size(cr, 11.4 * dpi);
    cairo_text_extents_t ext;
    cairo_text_extents(cr, text, &ext);
    cairo_set_source_rgba(cr, 0.94, 0.96, 0.99, 0.96);
    double tx = has_chevron ? (r->x + 8.0 * dpi) : (r->x + (r->w - ext.width) * 0.5 - ext.x_bearing);
    double ty = r->y + (r->h + ext.height) * 0.5 - (ext.height + ext.y_bearing);
    cairo_move_to(cr, tx, ty);
    cairo_show_text(cr, text);

    if (has_chevron) {
        draw_chevron(cr, r->x + r->w - 11.0 * dpi, r->y + r->h * 0.5, 3.2 * dpi, 0.74, 0.80, 0.88, 0.90);
    }
}

static void draw_floating_hud(cairo_t *cr, const struct sim_layout *L, const struct sim_overlay_state *st) {
    if (!st->show_hud) return;
    double dpi = L->dpi;
    const struct sim_rect *p = &L->hud_pill;

    // Soft floating pill shadow
    rounded_rect_path(cr, p->x - 1.0 * dpi, p->y + 1.5 * dpi, p->w + 2.0 * dpi, p->h + 2.0 * dpi, 10.0 * dpi);
    cairo_set_source_rgba(cr, 0.0, 0.0, 0.0, 0.34);
    cairo_fill(cr);

    // Translucent dark-glass floating pill
    rounded_rect_path(cr, p->x + 0.5, p->y + 0.5, p->w - 1.0, p->h - 1.0, 9.0 * dpi);
    cairo_set_source_rgba(cr, 0.09, 0.105, 0.14, 0.92);
    cairo_fill_preserve(cr);
    cairo_set_source_rgba(cr, 0.32, 0.37, 0.46, 0.85);
    cairo_set_line_width(cr, 1.0 * dpi);
    cairo_stroke(cr);

    // Red macOS-style close dot (with × on hover)
    double ccx = L->btn_close.x + L->btn_close.w * 0.5;
    double ccy = L->btn_close.y + L->btn_close.h * 0.5;
    double cr_ = 6.2 * dpi;
    cairo_arc(cr, ccx, ccy, cr_, 0, 2.0 * M_PI);
    cairo_set_source_rgba(cr, st->hover_bar_close ? 1.0 : 0.92,
                          st->hover_bar_close ? 0.34 : 0.28,
                          st->hover_bar_close ? 0.30 : 0.25, 0.96);
    cairo_fill(cr);
    if (st->hover_bar_close) {
        double d = 2.6 * dpi;
        cairo_set_source_rgba(cr, 0.25, 0.04, 0.04, 0.95);
        cairo_set_line_width(cr, 1.3 * dpi);
        cairo_set_line_cap(cr, CAIRO_LINE_CAP_ROUND);
        cairo_move_to(cr, ccx - d, ccy - d);
        cairo_line_to(cr, ccx + d, ccy + d);
        cairo_move_to(cr, ccx + d, ccy - d);
        cairo_line_to(cr, ccx - d, ccy + d);
        cairo_stroke(cr);
    }

    const struct sim_model_skin *m = sim_skin_model_info(st->model_idx);
    char mtxt[64];
    snprintf(mtxt, sizeof mtxt, "%s · %s", m->name, m->bw);
    bool model_open = (st->dd == SIM_DD_MODEL_TOP || st->dd == SIM_DD_MODEL_BEZEL);
    draw_pill_btn(cr, &L->btn_model, dpi, mtxt, st->hover_bar_model, model_open, true);

    const char *sname = st->preset_name ? st->preset_name : sim_fpga_preset_name((enum sim_signal_preset)st->signal_idx);
    draw_pill_btn(cr, &L->btn_sig, dpi, sname, st->hover_bar_sig, st->dd == SIM_DD_SIGNAL, true);

    draw_pill_btn(cr, &L->btn_help, dpi, "?", st->hover_bar_help, st->show_help, false);
}

static void draw_dropdown(cairo_t *cr, const struct sim_layout *L, const struct sim_overlay_state *st) {
    if (st->dd == SIM_DD_NONE) return;
    double dpi = L->dpi;
    const struct sim_rect *d = &L->dd_box;
    int pad_dd = (int)lround(6.0 * dpi);

    for (int i = 3; i >= 1; i--) {
        double sp = i * 3.0 * dpi;
        rounded_rect_path(cr, d->x - sp * 0.4, d->y + i * 2.0 * dpi, d->w + sp * 0.8, d->h + sp * 0.5, 8.0 * dpi + sp * 0.3);
        cairo_set_source_rgba(cr, 0.0, 0.0, 0.0, 0.22 - i * 0.04);
        cairo_fill(cr);
    }

    rounded_rect_path(cr, d->x + 0.5, d->y + 0.5, d->w - 1.0, d->h - 1.0, 8.0 * dpi);
    cairo_set_source_rgba(cr, 0.125, 0.145, 0.185, 0.985);
    cairo_fill_preserve(cr);
    cairo_set_source_rgba(cr, 0.30, 0.35, 0.44, 0.95);
    cairo_set_line_width(cr, 1.0 * dpi);
    cairo_stroke(cr);

    int count = (st->dd == SIM_DD_SIGNAL) ? SIM_SIG_COUNT : NUM_MODELS;
    int selected = (st->dd == SIM_DD_SIGNAL) ? st->signal_idx : st->model_idx;

    for (int i = 0; i < count; i++) {
        double iy = d->y + pad_dd + i * L->dd_item_h;
        if (i == st->hover_dd_item) {
            rounded_rect_path(cr, d->x + 5.0 * dpi, iy + 1.0 * dpi, d->w - 10.0 * dpi, L->dd_item_h - 2.0 * dpi, 5.0 * dpi);
            cairo_set_source_rgba(cr, 0.22, 0.44, 0.82, 0.92);
            cairo_fill(cr);
        } else if (i == selected) {
            rounded_rect_path(cr, d->x + 5.0 * dpi, iy + 1.0 * dpi, d->w - 10.0 * dpi, L->dd_item_h - 2.0 * dpi, 5.0 * dpi);
            cairo_set_source_rgba(cr, 1.0, 1.0, 1.0, 0.06);
            cairo_fill(cr);
        }

        if (i == selected) {
            double cx = d->x + 15.0 * dpi, cy = iy + L->dd_item_h * 0.5;
            cairo_set_source_rgba(cr, i == st->hover_dd_item ? 1.0 : 0.45, i == st->hover_dd_item ? 1.0 : 0.78, 1.0, 0.95);
            cairo_set_line_width(cr, 1.7 * dpi);
            cairo_set_line_cap(cr, CAIRO_LINE_CAP_ROUND);
            cairo_set_line_join(cr, CAIRO_LINE_JOIN_ROUND);
            cairo_move_to(cr, cx - 3.6 * dpi, cy + 0.2 * dpi);
            cairo_line_to(cr, cx - 1.0 * dpi, cy + 3.0 * dpi);
            cairo_line_to(cr, cx + 4.0 * dpi, cy - 3.0 * dpi);
            cairo_stroke(cr);
        }

        double ty = iy + L->dd_item_h * 0.5 + 4.3 * dpi;
        cairo_select_font_face(cr, "Helvetica Neue", CAIRO_FONT_SLANT_NORMAL,
                               i == selected ? CAIRO_FONT_WEIGHT_BOLD : CAIRO_FONT_WEIGHT_NORMAL);
        cairo_set_font_size(cr, 12.2 * dpi);
        cairo_set_source_rgba(cr, 0.94, 0.96, 0.99, 0.96);

        if (st->dd == SIM_DD_SIGNAL) {
            cairo_move_to(cr, d->x + 28.0 * dpi, ty);
            cairo_show_text(cr, sim_fpga_preset_name((enum sim_signal_preset)i));
        } else {
            const struct sim_model_skin *m = &MODELS[i];
            cairo_move_to(cr, d->x + 28.0 * dpi, ty);
            cairo_show_text(cr, m->name);

            char meta[32];
            if (m->skin_only) snprintf(meta, sizeof meta, "%s · skin", m->bw);
            else if (!m->has_gen) snprintf(meta, sizeof meta, "%s · no AWG", m->bw);
            else snprintf(meta, sizeof meta, "%s", m->bw);

            cairo_select_font_face(cr, "Helvetica Neue", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_NORMAL);
            cairo_set_font_size(cr, 10.6 * dpi);
            cairo_text_extents_t ext;
            cairo_text_extents(cr, meta, &ext);
            cairo_set_source_rgba(cr, i == st->hover_dd_item ? 0.92 : 0.62,
                                  i == st->hover_dd_item ? 0.95 : 0.68,
                                  i == st->hover_dd_item ? 1.0 : 0.78, 0.92);
            cairo_move_to(cr, d->x + d->w - 12.0 * dpi - (ext.x_bearing + ext.width), ty - 0.3 * dpi);
            cairo_show_text(cr, meta);
        }
    }
}

static void draw_help_card(cairo_t *cr, const struct sim_layout *L) {
    static const char *const rows[][2] = {
        {"Drag body", "Move floating window"},
        {"Hover top / R-click", "Show controls pill"},
        {"Click bezel model", "Switch device skin"},
        {"Cmd+= / - / 0", "Resize window"},
        {"1 / 2 / 3 / 4", "F1 – F4 softkeys"},
        {"M (tap / 1s hold)", "Meter / Generator"},
        {"C / H / E / T", "CH1/2, HOR, Meas, Trig"},
        {"A / S / P", "Auto, System, Save PNG"},
        {"Arrows (hold)", "Adjust / navigate"},
        {"Space (tap / 1s hold)", "Run/Stop / Gen output"},
        {"Power (hold 1s)", "Off (0.4s hold: On)"},
        {"B / X", "Signal bench / X–Y view"},
        {"Tab / Cmd+Q", "Signal / Quit"},
        {"SCPI TCP", "127.0.0.1:5025"},
    };
    const int n = (int)(sizeof rows / sizeof rows[0]);
    double dpi = L->dpi;
    double cw = fmin(L->win_w - 32.0 * dpi, 326.0 * dpi);
    double rh = 22.0 * dpi;
    double ch = 50.0 * dpi + n * rh + 14.0 * dpi;
    double cx = (L->win_w - cw) * 0.5;
    double cy = L->hud_zone_h + (L->win_h - L->hud_zone_h - ch) * 0.45;

    rounded_rect_path(cr, cx, cy, cw, ch, 12.0 * dpi);
    cairo_set_source_rgba(cr, 0.09, 0.11, 0.145, 0.96);
    cairo_fill_preserve(cr);
    cairo_set_source_rgba(cr, 0.30, 0.36, 0.48, 0.92);
    cairo_set_line_width(cr, 1.2 * dpi);
    cairo_stroke(cr);

    cairo_select_font_face(cr, "Helvetica Neue", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_BOLD);
    cairo_set_font_size(cr, 13.5 * dpi);
    cairo_set_source_rgba(cr, 0.95, 0.97, 1.0, 0.98);
    cairo_move_to(cr, cx + 16.0 * dpi, cy + 28.0 * dpi);
    cairo_show_text(cr, "Controls & Shortcuts");

    cairo_set_source_rgba(cr, 0.25, 0.30, 0.40, 0.8);
    cairo_rectangle(cr, cx + 16.0 * dpi, cy + 38.0 * dpi, cw - 32.0 * dpi, 1.0 * dpi);
    cairo_fill(cr);

    for (int i = 0; i < n; i++) {
        double ry = cy + 58.0 * dpi + i * rh;
        cairo_select_font_face(cr, "Menlo", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_BOLD);
        cairo_set_font_size(cr, 10.2 * dpi);
        cairo_set_source_rgba(cr, 0.52, 0.78, 1.0, 0.95);
        cairo_move_to(cr, cx + 16.0 * dpi, ry);
        cairo_show_text(cr, rows[i][0]);

        cairo_select_font_face(cr, "Helvetica Neue", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_NORMAL);
        cairo_set_font_size(cr, 11.0 * dpi);
        cairo_text_extents_t ext;
        cairo_text_extents(cr, rows[i][1], &ext);
        cairo_set_source_rgba(cr, 0.85, 0.88, 0.93, 0.94);
        cairo_move_to(cr, cx + cw - 16.0 * dpi - (ext.x_bearing + ext.width), ry);
        cairo_show_text(cr, rows[i][1]);
    }
}

void sim_skin_render_overlay(uint32_t *argb, int stride_px, const struct sim_layout *L,
                             const struct sim_overlay_state *st) {
    cairo_surface_t *surf = cairo_image_surface_create_for_data(
        (unsigned char *)argb, CAIRO_FORMAT_ARGB32, L->win_w, L->win_h, stride_px * 4);
    cairo_t *cr = cairo_create(surf);

    cairo_save(cr);
    cairo_set_operator(cr, CAIRO_OPERATOR_CLEAR);
    cairo_paint(cr);
    cairo_restore(cr);

    if (st->active_key != 0 && !(st->power_on && st->active_key == KEY_PLAY)) {
        draw_pressed_button(cr, L, st->active_key);
    }

    if (st->power_on) draw_play_led(cr, L, st->led_green, st->active_key == KEY_PLAY);

    if (st->hover_key != 0 && st->hover_key != st->active_key) {
        draw_hover_button(cr, L, st->hover_key);
    }
    if (st->hover_bezel_model) {
        double dpi = L->dpi;
        rounded_rect_path(cr, L->bezel_model.x + 1.0, L->bezel_model.y + 1.0,
                          L->bezel_model.w - 2.0, L->bezel_model.h - 2.0, 5.0 * dpi);
        cairo_set_source_rgba(cr, 1.0, 1.0, 1.0, 0.06);
        cairo_fill_preserve(cr);
        cairo_set_source_rgba(cr, 0.65, 0.80, 1.0, 0.38);
        cairo_set_line_width(cr, 1.2 * dpi);
        cairo_stroke(cr);
        draw_chevron(cr, L->bezel_model.x + L->bezel_model.w - 11.0 * dpi,
                     L->bezel_model.y + L->bezel_model.h * 0.56, 3.8 * dpi, 0.86, 0.90, 0.96, 0.88);
    }

    draw_floating_hud(cr, L, st);

    if (st->show_help) draw_help_card(cr, L);
    if (st->dd != SIM_DD_NONE) draw_dropdown(cr, L, st);

    cairo_destroy(cr);
    cairo_surface_destroy(surf);
}

bool sim_skin_compose_png(const char *out_path, int win_w, int win_h, double dpi,
                          const uint32_t *lcd_argb, uint16_t backlight, const struct sim_overlay_state *st) {
    struct sim_layout L;
    sim_skin_layout(win_w, win_h, dpi, st->dd, &L);

    size_t n = (size_t)win_w * (size_t)win_h;
    uint32_t *stat = calloc(n, 4);
    uint32_t *over = calloc(n, 4);
    if (!stat || !over) { free(stat); free(over); return false; }

    sim_skin_render_static(stat, win_w, &L, st->model_idx);
    sim_skin_render_overlay(over, win_w, &L, st);

    cairo_surface_t *dst = cairo_image_surface_create_for_data(
        (unsigned char *)stat, CAIRO_FORMAT_ARGB32, win_w, win_h, win_w * 4);
    cairo_t *cr = cairo_create(dst);

    if (st->power_on && backlight > 0 && lcd_argb) {
        cairo_surface_t *ls = cairo_image_surface_create_for_data(
            (unsigned char *)lcd_argb, CAIRO_FORMAT_ARGB32, SIM_LCD_W, SIM_LCD_H, SIM_LCD_W * 4);
        cairo_save(cr);
        cairo_translate(cr, L.lcd.x, L.lcd.y);
        cairo_scale(cr, (double)L.lcd.w / (double)SIM_LCD_W, (double)L.lcd.h / (double)SIM_LCD_H);
        cairo_set_source_surface(cr, ls, 0, 0);
        cairo_pattern_set_filter(cairo_get_source(cr), CAIRO_FILTER_NEAREST);
        cairo_paint_with_alpha(cr, backlight >= 300 ? 1.0 : (double)backlight / 300.0);
        cairo_restore(cr);
        cairo_surface_destroy(ls);
    }

    cairo_surface_t *os = cairo_image_surface_create_for_data(
        (unsigned char *)over, CAIRO_FORMAT_ARGB32, win_w, win_h, win_w * 4);
    cairo_set_operator(cr, CAIRO_OPERATOR_OVER);
    cairo_set_source_surface(cr, os, 0, 0);
    cairo_paint(cr);
    cairo_surface_destroy(os);
    cairo_destroy(cr);

    cairo_status_t cst = cairo_surface_write_to_png(dst, out_path);
    cairo_surface_destroy(dst);
    free(stat);
    free(over);
    return cst == CAIRO_STATUS_SUCCESS;
}
