// Photorealistic OWON HDS200-series device skin, HiDPI Cairo HUD, dropdowns, and hit testing.
#ifndef SIM_SKIN_H
#define SIM_SKIN_H

#include <stdbool.h>
#include <stdint.h>

#define SIM_KEY_POWER (-1)

// Cropped studio device coordinate space (from 4000x4000 straight-on photograph).
#define SIM_DEV_W 1515.0
#define SIM_DEV_H 3118.0

struct sim_rect {
    int x, y, w, h;
};

struct sim_btn_def {
    int key;           // KEY_* from keys.h, or SIM_KEY_POWER
    double x, y, w, h; // in 1515 x 3118 device space
    double r;          // corner radius in device space
    bool is_oval;      // true for the 4 D-pad arrow buttons
    const char *label; // human-readable hint
    const char *shortcut;
};

struct sim_model_skin {
    const char *name;      // printed on bezel, e.g. "HDS272S"
    const char *bw;        // printed top-right, e.g. "70MHz"
    const char *rec_model; // string written to CAL_REC + 0x3C
    bool has_gen;          // physical "S" variant
    bool skin_only;        // true for 100/200 MHz (firmware still identifies as HDS272S)
};

enum sim_dd_kind {
    SIM_DD_NONE = 0,
    SIM_DD_MODEL_TOP,
    SIM_DD_MODEL_BEZEL,
    SIM_DD_SIGNAL,
};

enum sim_hit_kind {
    SIM_HIT_NONE = 0,
    SIM_HIT_BTN,          // value = key code (KEY_* or SIM_KEY_POWER)
    SIM_HIT_BEZEL_MODEL,  // toggle model dropdown anchored at bezel
    SIM_HIT_BAR_CLOSE,    // quit simulator window
    SIM_HIT_BAR_MODEL,    // toggle model dropdown anchored at top HUD pill
    SIM_HIT_BAR_SIGNAL,   // toggle signal dropdown
    SIM_HIT_BAR_HELP,     // toggle shortcuts help card
    SIM_HIT_DD_MODEL,     // value = model index
    SIM_HIT_DD_SIGNAL,    // value = preset index
};

struct sim_hit {
    enum sim_hit_kind kind;
    int value;
};

struct sim_layout {
    int win_w, win_h;     // physical pixel dimensions
    double dpi;           // physical / logical scale factor
    int hud_zone_h;       // transparent top margin reserved for hover-revealed HUD pill
    struct sim_rect dev;  // device bounding box in px
    struct sim_rect lcd;  // active 320x240 LCD rect in px
    struct sim_rect bezel_model;
    struct sim_rect hud_pill;
    struct sim_rect btn_close;
    struct sim_rect btn_model;
    struct sim_rect btn_sig;
    struct sim_rect btn_help;
    struct sim_rect dd_box;
    int dd_item_h;
    struct sim_rect btns[19];
};

struct sim_overlay_state {
    int model_idx;
    int signal_idx;
    bool power_on;
    bool led_green;
    bool scpi_up;
    bool show_hud;
    int active_key;         // KEY_* or SIM_KEY_POWER or 0
    int hover_key;          // KEY_* or SIM_KEY_POWER or 0
    bool hover_bezel_model;
    bool hover_bar_close;
    bool hover_bar_model;
    bool hover_bar_sig;
    bool hover_bar_help;
    enum sim_dd_kind dd;
    int hover_dd_item;      // -1 if none
    bool show_help;
    const char *preset_name;
};

int sim_skin_model_count(void);
const struct sim_model_skin *sim_skin_model_info(int idx);
int sim_skin_find_model(const char *name);

bool sim_skin_init(const char *body_png_path);
void sim_skin_shutdown(void);

void sim_skin_layout(int win_w, int win_h, double dpi, enum sim_dd_kind dd, struct sim_layout *L);
struct sim_hit sim_skin_hit_test(const struct sim_layout *L, enum sim_dd_kind dd, bool show_hud, int px, int py);

// Returns true when (px, py) lies on the opaque silhouette of the physical OWON device.
bool sim_skin_point_on_body(const struct sim_layout *L, int px, int py);

// Renders transparent canvas + soft silhouette drop shadow + device photo + bezel model typography.
// Cairo outputs premultiplied native-endian ARGB32 (matching SDL_PIXELFORMAT_ARGB8888 + PREMULTIPLIED blend).
void sim_skin_render_static(uint32_t *argb, int stride_px, const struct sim_layout *L, int model_idx);

// Renders transparent overlay (upward-depressed keys, Play/Pause LED glow, hover rim, optional floating HUD pill, dropdowns, help card).
void sim_skin_render_overlay(uint32_t *argb, int stride_px, const struct sim_layout *L, const struct sim_overlay_state *st);

// Composes static + 320x240 LCD (nearest-neighbor) + overlay directly to a transparent PNG file (for --smoke).
bool sim_skin_compose_png(const char *out_path, int win_w, int win_h, double dpi,
                          const uint32_t *lcd_argb, uint16_t backlight, const struct sim_overlay_state *st);

const char *sim_skin_key_hint(int key);

#endif
