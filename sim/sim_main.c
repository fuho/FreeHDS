// Interactive SDL3 frameless transparent desktop simulator for FreeHDS (OWON HDS200 series).
// Runs FreeHDS's real firmware UI, scope backend, decoders, generator, power hold UI, and SCPI parser
// inside a floating, photorealistic, HiDPI OWON HDS200-series device chassis (sim_skin.c).
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#include "sim_net.h"
#include <SDL3/SDL.h>

#include "autoset.h"
#include "board.h"
#include "cal.h"
#include "clock_scpi.h"
#include "debug_scpi.h"
#include "decode_scpi.h"
#include "deepread.h"
#include "frame.h"
#include "gen.h"
#include "gen_scpi.h"
#include "gen_ui.h"
#include "keyev.h"
#include "keys.h"
#include "lcd.h"
#include "menu_scpi.h"
#include "meter.h"
#include "meter_scpi.h"
#include "meter_ui.h"
#include "model.h"
#include "modes.h"
#include "osc_scpi.h"
#include "power_scpi.h"
#include "power_ui.h"
#include "powermgr.h"
#include "refs.h"
#include "refs_app.h"
#include "scheme.h"
#include "scope.h"
#include "scope_ui.h"
#include "scpi.h"
#include "selfcal.h"
#include "selfcal_hw.h"
#include "selfcal_scpi.h"
#include "sertrig.h"
#include "shots.h"
#include "shots_scpi.h"
#include "sim_fpga.h"
#include "sim_skin.h"
#include "sim_lab.h"
#include "trigout.h"
#include "ui/fonts.h"
#include "ui/gfx.h"
#include "usb.h"
#include "zoyi_scpi.h"

// Helpers in sim_platform.c
void sim_cal_init_default(void);
bool sim_cal_load_file(const char *path);
void sim_platform_set_ms(uint32_t ms);
void sim_platform_set_key(int key);
void sim_platform_set_power_key(bool down);
bool sim_platform_take_power_off(void);
bool sim_platform_led_green(void);
void sim_platform_set_verbose(bool v);
bool sim_save_argb_png(const char *path, const uint32_t *argb, int w, int h);

#define SIM_VERSION "0.26.0"
#define PWR_ON_HOLD_MS 400U
#define PWR_BOOT_MS 550U

enum sim_pwr_state {
    PWR_OFF = 0,
    PWR_BOOTING,
    PWR_ON,
};

static volatile uint32_t sim_inject_key;
static struct model sim_model;
static keyev_t sim_kev;
static int sim_model_idx = 0;
static enum sim_pwr_state sim_pwr_state = PWR_ON;
static bool sim_power_armed = true;
static uint32_t sim_pwr_on_since = 0;
static uint32_t sim_boot_until = 0;
static bool sim_static_dirty = true;
static bool sim_overlay_dirty = true;
static SDL_Window *g_win = NULL;

// Shared hit-test context for SDL_SetWindowHitTest
struct hit_ctx {
    struct sim_layout *L;
    enum sim_dd_kind *dd;
    bool *show_hud;
    bool *show_help;
    double *dpi;
};

static SDL_HitTestResult SDLCALL sim_window_hit_test(SDL_Window *win, const SDL_Point *area, void *data) {
    (void)win;
    struct hit_ctx *ctx = (struct hit_ctx *)data;
    int px = (int)lround((double)area->x * (*ctx->dpi));
    int py = (int)lround((double)area->y * (*ctx->dpi));
    if (*ctx->show_help) return SDL_HITTEST_NORMAL;
    struct sim_hit h = sim_skin_hit_test(ctx->L, *ctx->dd, *ctx->show_hud, px, py);
    if (h.kind != SIM_HIT_NONE) return SDL_HITTEST_NORMAL;
    if (*ctx->dd != SIM_DD_NONE) return SDL_HITTEST_NORMAL;
    if (sim_skin_point_on_body(ctx->L, px, py)) return SDL_HITTEST_DRAGGABLE;
    return SDL_HITTEST_NORMAL;
}

// ---- Tiny SCPI line execution capture ----

static size_t scpi_exec_capture(const char *line, char *out, size_t cap) {
    char tmp[512];
    strncpy(tmp, line, sizeof tmp - 1);
    tmp[sizeof tmp - 1] = 0;
    size_t n = strlen(tmp);
    while (n > 0 && (tmp[n - 1] == '\r' || tmp[n - 1] == '\n')) tmp[--n] = 0;
    if (n == 0) return 0;

    static char sbuf[65536];
    scpi_out_t sout = {.buf = sbuf, .cap = sizeof sbuf};
    if (!scpi_execute(tmp, n, &sout)) return 0;
    size_t pos = 0;
    if (sout.len > 0) {
        size_t k = sout.len < cap - 1 ? sout.len : cap - 1;
        memcpy(out, sout.buf, k);
        pos += k;
    }
    if (sout.ext && sout.ext_len > 0 && pos < cap - 1) {
        size_t k = sout.ext_len < cap - 1 - pos ? sout.ext_len : cap - 1 - pos;
        memcpy(out + pos, sout.ext, k);
        pos += k;
    }
    if (sout.more) sout.more(NULL, 0, NULL);
    if (pos == 0 || out[pos - 1] != '\n') {
        if (pos < cap - 1) out[pos++] = '\n';
    }
    out[pos] = 0;
    return pos;
}

// ---- Model / skin switching ----

static void sim_apply_model(int idx) {
    if (idx < 0 || idx >= sim_skin_model_count()) idx = 0;
    sim_model_idx = idx;
    const struct sim_model_skin *skin = sim_skin_model_info(idx);
    sim_cal_set_model(skin->rec_model);
    model_parse(CAL_REC, &sim_model);
    scpi_set_model(sim_model.name);
    gen_init();
    if (!sim_model.gen && modes_current() == MODE_GEN) {
        modes_set(MODE_SCOPE, board_millis());
    }
    if (g_win) {
        char title[96];
        snprintf(title, sizeof title, "OWON %s — FreeHDS", skin->name);
        SDL_SetWindowTitle(g_win, title);
    }
    sim_static_dirty = true;
    sim_overlay_dirty = true;
}

// ---- Firmware boot & single loop tick ----

static struct frame_hw sim_frame_hw = {NULL, NULL, 1};

static void sim_fw_boot(int model_idx, enum sim_signal_preset preset, const char *cal_path) {
    sim_cal_init_default();
    sim_model_idx = model_idx;
    if (cal_path) {
        if (sim_cal_load_file(cal_path)) {
            printf("sim: loaded calibration from %s\n", cal_path);
        } else {
            fprintf(stderr, "sim: rejected --cal %s (need a 0x674 record or a 512 KiB / 1 MiB dump)\n", cal_path);
            exit(EXIT_FAILURE);
        }
    } else {
        sim_cal_set_model(sim_skin_model_info(model_idx)->rec_model);
    }
    sim_platform_set_ms(0);
    sim_fpga_init();
    sim_fpga_set_preset(preset);
    lcd_init();
    frame_init(&sim_frame_hw);
    scope_init();
    gen_set_group(scope_gen_group());
    gen_init();
    selfcal_hw_init();

    scpi_init(usb_serial(), SIM_VERSION);
    model_parse(CAL_REC, &sim_model);
    scpi_set_model(sim_model.name);
    meter_scpi_register();
    zoyi_scpi_register(SIM_VERSION, &sim_inject_key);
    gen_scpi_register();
    modes_scpi_register();
    osc_scpi_register();
    menu_scpi_register();
    debug_scpi_register(NULL, 0, &sim_inject_key);
    power_scpi_register();
    clock_scpi_register();
    selfcal_scpi_register();
    shots_scpi_register();
    refs_scpi_register();
    sertrig_scpi_register();

    scope_settled();
    shots_init(&debug_screen_hw, (uint8_t *)deep_buffer(), scheme_palette, modes_palette_cd);
    refs_init();
    modes_init(MODE_SCOPE, SIM_VERSION);
    powermgr_init(0);
    powermgr_frame_shown();
    keyev_init(&sim_kev);

    printf("sim: model=%s gen=%d cal_check=0x%X\n",
           sim_model.name, sim_model.gen, cal_check(CAL_REC));
    fflush(stdout);
}

static void handle_key_event(const keyev_event_t *ev, uint32_t now) {
    if (ev->key != KEY_PLAY) zoyi_scpi_key();
    switch (ev->type) {
    case KEYEV_PRESS:
        powermgr_activity(now);
        modes_key(ev->key, now);
        break;
    case KEYEV_HOLD:
        powermgr_activity(now);
        modes_key_hold(ev->key, now);
        break;
    case KEYEV_REPEAT:
        powermgr_activity(now);
        modes_key_repeat(ev->key, ev->n, now);
        break;
    case KEYEV_RELEASE:
        if (!ev->muted) modes_key_release(ev->key, ev->n, now);
        break;
    default: break;
    }
}

static void sim_fw_tick(uint32_t now_ms, bool pwr_key_down) {
    sim_platform_set_ms(now_ms);
    sim_platform_set_power_key(pwr_key_down);

    if (sim_pwr_state == PWR_OFF) {
        if (pwr_key_down) {
            if (sim_pwr_on_since == 0) sim_pwr_on_since = now_ms ? now_ms : 1U;
            else if (now_ms - sim_pwr_on_since >= PWR_ON_HOLD_MS) {
                sim_pwr_state = PWR_BOOTING;
                sim_boot_until = now_ms + PWR_BOOT_MS;
                sim_power_armed = false;
                sim_pwr_on_since = 0;
                sim_overlay_dirty = true;
            }
        } else {
            sim_pwr_on_since = 0;
        }
        return;
    }

    if (sim_pwr_state == PWR_BOOTING) {
        if (!pwr_key_down) sim_power_armed = true;
        if (now_ms >= sim_boot_until) {
            sim_pwr_state = PWR_ON;
            powermgr_activity(now_ms);
            powermgr_light_again();
            enum app_mode m = modes_current();
            if (m == MODE_SCOPE) scope_ui_redraw();
            else if (m == MODE_METER) meter_ui_redraw();
            else gen_ui_redraw();
            modes_draw(now_ms);
            sim_overlay_dirty = true;
        }
        return;
    }

    // PWR_ON — run real firmware loop + real power-key hold-off sequence
    sim_fpga_step(now_ms);
    gen_poll();
    trigout_poll();
    sertrig_poll();
    modes_poll(now_ms);
    zoyi_scpi_poll(now_ms);

    uint32_t inj = sim_inject_key;
    if (inj) {
        if (keyev_inject(&sim_kev, (int)(inj & 0xFFU), inj >> 8, now_ms)) sim_inject_key = 0;
    }

    int k = keys_number(keys_code());
    keyev_event_t ev;
    while (keyev_poll(&sim_kev, k, now_ms, &ev)) handle_key_event(&ev, now_ms);

    if (modes_draw(now_ms)) powermgr_frame_shown();

    // Mirror FreeHDS/src/main.c lines 489–495 for real hardware power-key feel
    bool pkey = board_power_key();
    if (!pkey) sim_power_armed = true;
    if (pkey && sim_power_armed && shots_busy()) shots_abort();
    if (pkey && sim_power_armed) powermgr_activity(now_ms);
    if (power_ui_poll(pkey && sim_power_armed, now_ms, PM_HOLD_MS)) {
        autoset_cancel();
        selfcal_cancel();
        trigout_end();
        shots_abort();
        // Reset overlay without latching powermgr's file-static `blanked` flag forever
        power_ui_poll(false, now_ms, PM_HOLD_MS);
        board_power_off();
    }
    if (sim_platform_take_power_off()) {
        sim_pwr_state = PWR_OFF;
        sim_power_armed = false;
        sim_pwr_on_since = 0;
        sim_platform_set_key(0);
        sim_overlay_dirty = true;
    }
}

static int sdl_key_to_scope(SDL_Keycode sym) {
    switch (sym) {
    case SDLK_1: return KEY_F1;
    case SDLK_2: return KEY_F2;
    case SDLK_3: return KEY_F3;
    case SDLK_4: return KEY_F4;
    case SDLK_M: return KEY_MODE;
    case SDLK_C: return KEY_CH12;
    case SDLK_H: return KEY_HOR;
    case SDLK_ESCAPE:
    case SDLK_BACKSPACE: return KEY_BACK;
    case SDLK_S: return KEY_SYSTEM;
    case SDLK_P: return KEY_SAVE;
    case SDLK_UP: return KEY_UP;
    case SDLK_DOWN: return KEY_DOWN;
    case SDLK_LEFT: return KEY_LEFT;
    case SDLK_RIGHT: return KEY_RIGHT;
    case SDLK_E: return KEY_MEASURE;
    case SDLK_A: return KEY_AUTO;
    case SDLK_T: return KEY_TRIG;
    case SDLK_SPACE: return KEY_PLAY;
    default: return 0;
    }
}

static void resize_window_height(int new_lh) {
    if (!g_win) return;
    if (new_lh < 560) new_lh = 560;
    if (new_lh > 1200) new_lh = 1200;
    int dev_lh = new_lh - 38 - 18;
    int new_lw = (int)lround((double)dev_lh * (SIM_DEV_W / SIM_DEV_H)) + 32;
    SDL_SetWindowSize(g_win, new_lw, new_lh);
}

// ---- Headless smoke test (writes raw LCD + transparent full-device PNGs) ----

static void smoke_advance(uint32_t *ms, uint32_t dur_ms, bool pwr_down) {
    for (uint32_t i = 0; i < dur_ms; i += 20) {
        *ms += 20;
        sim_fw_tick(*ms, pwr_down);
    }
}

// Pipe transport for offline host-tool tests. The length includes embedded
// newlines in binary blocks. A setter gets length 0. No TCP or USB connection.
static int run_scpi_stdio(void) {
    char line[512];
    static char reply[65536];
    uint32_t ms = 0;
    smoke_advance(&ms, 600, false);
    puts("SCPI ready");
    fflush(stdout);
    while (fgets(line, sizeof line, stdin)) {
        if (!strchr(line, '\n')) return 1;
        size_t n = scpi_exec_capture(line, reply, sizeof reply);
        smoke_advance(&ms, 40, false);
        printf("%zu\n", n);
        if (fwrite(reply, 1, n, stdout) != n || fflush(stdout)) return 1;
    }
    return ferror(stdin) ? 1 : 0;
}

static int run_smoke(const char *out_dir) {
    if (!SDL_CreateDirectory(out_dir)) return 1;
    static uint32_t argb[SIM_LCD_W * SIM_LCD_H];
    char path[512], reply[1024];
    uint32_t ms = 0;

    // 1. Pure transparent floating HDS272S (no HUD chrome visible)
    smoke_advance(&ms, 600, false);
    sim_fpga_render(argb);
    snprintf(path, sizeof path, "%s/scope.png", out_dir);
    if (!sim_save_argb_png(path, argb, SIM_LCD_W, SIM_LCD_H)) return 1;

    struct sim_overlay_state st = {
        .model_idx = sim_model_idx,
        .signal_idx = (int)sim_fpga_preset(),
        .power_on = true,
        .led_green = modes_run_led(),
        .scpi_up = true,
        .show_hud = false,
        .hover_dd_item = -1,
    };
    snprintf(path, sizeof path, "%s/device_hds272s.png", out_dir);
    if (!sim_skin_compose_png(path, 960, 1920, 2.0, argb, sim_fpga_backlight(), &st)) return 1;

    // 2. SCPI checks
    scpi_exec_capture("*IDN?", reply, sizeof reply);
    printf("SCPI *IDN? -> %s", reply);
    scpi_exec_capture(":MEASure:CHANnel1:FREQuency?", reply, sizeof reply);
    printf("SCPI CH1:FREQ? -> %s", reply);

    // 3. Real Power hold-off progress box at 650 ms (Power key visibly depressed UPWARD)
    smoke_advance(&ms, 650, true);
    sim_fpga_render(argb);
    st.active_key = SIM_KEY_POWER;
    st.show_hud = false;
    snprintf(path, sizeof path, "%s/device_poweroff.png", out_dir);
    if (!sim_skin_compose_png(path, 960, 1920, 2.0, argb, sim_fpga_backlight(), &st)) return 1;

    // Release power before 1s to confirm cancel works, then switch to HDS25S + UART
    smoke_advance(&ms, 60, false);
    st.active_key = 0;

    sim_fpga_set_preset(SIM_SIG_UART);
    smoke_advance(&ms, 600, false);
    sim_fpga_render(argb);
    snprintf(path, sizeof path, "%s/scope_uart.png", out_dir);
    if (!sim_save_argb_png(path, argb, SIM_LCD_W, SIM_LCD_H)) return 1;

    // 4. HDS25S + Meter
    sim_apply_model(sim_skin_find_model("HDS25S"));
    modes_set(MODE_METER, ms);
    smoke_advance(&ms, 1000, false);
    sim_fpga_render(argb);
    snprintf(path, sizeof path, "%s/meter.png", out_dir);
    if (!sim_save_argb_png(path, argb, SIM_LCD_W, SIM_LCD_H)) return 1;
    scpi_exec_capture("*IDN?", reply, sizeof reply);
    printf("SCPI *IDN? (HDS25S) -> %s", reply);

    // 5. Back to HDS272S + AWG loopback + hover HUD + Model dropdown + F1 pressed UPWARD + red LED
    sim_apply_model(sim_skin_find_model("HDS272S"));
    modes_set(MODE_GEN, ms);
    gen_output(true);
    smoke_advance(&ms, 300, false);
    sim_fpga_set_preset(SIM_SIG_AWG_LOOP);
    modes_set(MODE_SCOPE, ms);
    smoke_advance(&ms, 600, false);
    sim_fpga_render(argb);

    st.model_idx = sim_model_idx;
    st.signal_idx = (int)sim_fpga_preset();
    st.led_green = false;
    st.active_key = KEY_F1;
    st.show_hud = true;
    st.hover_bar_model = true;
    st.dd = SIM_DD_MODEL_TOP;
    st.hover_dd_item = 2; // HDS242S hovered
    snprintf(path, sizeof path, "%s/device_dropdown.png", out_dir);
    if (!sim_skin_compose_png(path, 960, 1920, 2.0, argb, sim_fpga_backlight(), &st)) return 1;

    // 6. Test full power-off (hold > 1000 ms) and power-on (hold 400 ms + boot)
    smoke_advance(&ms, 1100, true);
    bool went_off = (sim_pwr_state == PWR_OFF);
    smoke_advance(&ms, 60, false);
    smoke_advance(&ms, 460, true);
    bool booting = (sim_pwr_state == PWR_BOOTING);
    smoke_advance(&ms, 600, false);
    bool woke_on = (sim_pwr_state == PWR_ON);
    printf("Power cycle test: off=%d booting=%d woke=%d\n", went_off, booting, woke_on);

    printf("smoke: wrote screenshots to %s/\n", out_dir);
    return went_off && booting && woke_on ? 0 : 1;
}

int main(int argc, char **argv) {
    const char *smoke_dir = NULL;
    uint16_t port = 5025;
    bool bench = false, xy_start = false, scpi_stdio = false;
    const char *cal_path = NULL;
    const char *model_name = "HDS272S";
    enum sim_signal_preset preset = SIM_SIG_SINE_SQ;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--scpi-stdio") == 0) scpi_stdio = true;
        else if (strcmp(argv[i], "--port") == 0) {
            char *end;
            if (++i == argc) return EXIT_FAILURE;
            long value = strtol(argv[i], &end, 10);
            if (end == argv[i] || *end || value < 0 || value > 65535) {
                fprintf(stderr, "sim: --port expects 0 to 65535\n");
                return EXIT_FAILURE;
            }
            port = (uint16_t)value;
        }
        else if (strcmp(argv[i], "--bench")==0) bench=true;
        else if (strcmp(argv[i], "--xy")==0) xy_start=true;
        else if (strcmp(argv[i], "--smoke") == 0 && i + 1 < argc) smoke_dir = argv[++i];
        else if (strcmp(argv[i], "--cal") == 0) {
            if (++i == argc) {
                fprintf(stderr, "sim: --cal requires a file\n");
                return EXIT_FAILURE;
            }
            cal_path = argv[i];
        }
        else if (strcmp(argv[i], "--model") == 0 && i + 1 < argc) model_name = argv[++i];
        else if (strcmp(argv[i], "--preset") == 0 && i + 1 < argc) preset = (enum sim_signal_preset)atoi(argv[++i]);
        else if (strcmp(argv[i], "-v") == 0) sim_platform_set_verbose(true);
    }

    if (scpi_stdio && cal_path && strcmp(cal_path, "-") == 0) {
        fprintf(stderr, "sim: --cal - and --scpi-stdio both need stdin\n");
        return EXIT_FAILURE;
    }
#ifdef _WIN32
    // Keep length-prefixed SCPI replies and calibration bytes intact on Windows.
    if (scpi_stdio || (cal_path && !strcmp(cal_path, "-"))) _setmode(_fileno(stdin), _O_BINARY);
    if (scpi_stdio) _setmode(_fileno(stdout), _O_BINARY);
#endif
    if (!scpi_stdio) {
        const char *base = SDL_GetBasePath();
        char path[2048];
        if (!base || SDL_snprintf(path, sizeof path, "%sassets/hds200_body.png", base) >= (int)sizeof path ||
            !sim_skin_init(path)) {
            fprintf(stderr, "sim: cannot load assets/hds200_body.png next to the executable\n");
            return 1;
        }
    }

    int start_model = sim_skin_find_model(model_name);
    sim_fw_boot(start_model, preset, cal_path);
    if (scpi_stdio) {
        int rc = run_scpi_stdio();
        sim_skin_shutdown();
        return rc;
    }
    if (preset==SIM_SIG_PATCH) bench=true;
    if (xy_start) lab_xy(true);
    if (smoke_dir && bench) {
        if (!SDL_CreateDirectory(smoke_dir)) return 1;
        lab_connect();
        uint32_t fb[SIM_LCD_W*SIM_LCD_H], ms=0;
        char path[1024];
        bool ok=gen_is_on();
        for (int i=0;i<2;i++) {
            sim_xy_set(i!=0);
            smoke_advance(&ms,600,false);
            sim_fpga_render(fb);
            snprintf(path,sizeof path,"%s/scope-%s.png",smoke_dir,i?"xy":"time");
            ok &= sim_save_argb_png(path,fb,SIM_LCD_W,SIM_LCD_H);
            if (i) {
                unsigned dots=0;
                for (int j=0;j<SIM_LCD_W*SIM_LCD_H;j++) dots+=fb[j]==0xff67ffe1U;
                printf("X-Y: %u visible sample positions\n",dots);
                ok &= dots>10;
            }
        }
        ok &= lab_preview(smoke_dir);
        sim_skin_shutdown();
        return ok ? 0 : 1;
    }
    if (smoke_dir) {
        int rc = run_smoke(smoke_dir);
        sim_skin_shutdown();
        return rc;
    }

    if (!SDL_Init(SDL_INIT_VIDEO)) {
        fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }

    SDL_Rect usable = {0, 0, 1440, 900};
    SDL_GetDisplayUsableBounds(SDL_GetPrimaryDisplay(), &usable);
    int default_lh = usable.h - 48;
    if (default_lh > 920) default_lh = 920;
    if (default_lh < 700) default_lh = 700;
    int dev_lh = default_lh - 38 - 18;
    int default_lw = (int)lround((double)dev_lh * (SIM_DEV_W / SIM_DEV_H)) + 32;

    char title[96];
    snprintf(title, sizeof title, "OWON %s — FreeHDS", sim_skin_model_info(sim_model_idx)->name);
    g_win = SDL_CreateWindow(
        title,
        default_lw, default_lh,
        SDL_WINDOW_BORDERLESS | SDL_WINDOW_TRANSPARENT | SDL_WINDOW_HIGH_PIXEL_DENSITY | SDL_WINDOW_RESIZABLE);
    if (!g_win) {
        fprintf(stderr, "SDL_CreateWindow failed: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }
    SDL_SetWindowMinimumSize(g_win, 320, 560);

    SDL_Renderer *ren = SDL_CreateRenderer(g_win, NULL);
    if (!ren) {
        fprintf(stderr, "SDL_CreateRenderer failed: %s\n", SDL_GetError());
        SDL_DestroyWindow(g_win);
        SDL_Quit();
        return 1;
    }
    SDL_SetRenderVSync(ren, 1);
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);

    SDL_Texture *lcd_tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, SIM_LCD_W, SIM_LCD_H);
    SDL_SetTextureScaleMode(lcd_tex, SDL_SCALEMODE_NEAREST);
    SDL_SetTextureBlendMode(lcd_tex, SDL_BLENDMODE_BLEND);

    SDL_Texture *static_tex = NULL;
    SDL_Texture *overlay_tex = NULL;
    uint32_t *static_buf = NULL;
    uint32_t *overlay_buf = NULL;
    int tex_w = 0, tex_h = 0;

    SDL_Cursor *cur_arrow = SDL_CreateSystemCursor(SDL_SYSTEM_CURSOR_DEFAULT);
    SDL_Cursor *cur_hand  = SDL_CreateSystemCursor(SDL_SYSTEM_CURSOR_POINTER);
    bool is_hand = false;

    static uint32_t lcd_fb[SIM_LCD_W * SIM_LCD_H];

    bool listening = sim_net_open(port);
    if (!listening) fprintf(stderr, "sim: 127.0.0.1:%u unavailable, continuing without TCP\n", (unsigned)port);
    if (bench) lab_toggle(g_win);

    bool quit = false;
    int held_kb_key = 0;
    int held_mouse_key = 0;
    int hover_key = 0;
    bool hover_bezel_model = false;
    bool hover_bar_close = false;
    bool hover_bar_model = false;
    bool hover_bar_sig = false;
    bool hover_bar_help = false;
    bool hud_pinned = false;
    bool hover_top_zone = false;
    bool show_hud = false;
    enum sim_dd_kind dd = SIM_DD_NONE;
    int hover_dd_item = -1;
    bool show_help = false;
    bool last_led_green = modes_run_led();
    enum sim_pwr_state last_pwr = sim_pwr_state;
    double dpi = 1.0;

    struct sim_layout L;
    memset(&L, 0, sizeof L);
    struct hit_ctx hctx = {&L, &dd, &show_hud, &show_help, &dpi};
    SDL_SetWindowHitTest(g_win, sim_window_hit_test, &hctx);

    while (!quit) {
        int out_w = 0, out_h = 0, log_w = 0, log_h = 0;
        SDL_GetWindowSizeInPixels(g_win, &out_w, &out_h);
        SDL_GetWindowSize(g_win, &log_w, &log_h);
        if (out_w < 1) out_w = 1;
        if (out_h < 1) out_h = 1;
        if (log_w < 1) log_w = 1;
        dpi = (double)out_w / (double)log_w;

        if (out_w != tex_w || out_h != tex_h) {
            tex_w = out_w;
            tex_h = out_h;
            if (static_tex) SDL_DestroyTexture(static_tex);
            if (overlay_tex) SDL_DestroyTexture(overlay_tex);
            free(static_buf);
            free(overlay_buf);
            static_tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, tex_w, tex_h);
            overlay_tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, tex_w, tex_h);
            SDL_SetTextureBlendMode(static_tex, SDL_BLENDMODE_BLEND_PREMULTIPLIED);
            SDL_SetTextureBlendMode(overlay_tex, SDL_BLENDMODE_BLEND_PREMULTIPLIED);
            static_buf = calloc((size_t)tex_w * (size_t)tex_h, 4);
            overlay_buf = calloc((size_t)tex_w * (size_t)tex_h, 4);
            sim_static_dirty = true;
            sim_overlay_dirty = true;
        }

        show_hud = (hover_top_zone || hud_pinned || dd == SIM_DD_MODEL_TOP || dd == SIM_DD_SIGNAL || show_help);
        sim_skin_layout(tex_w, tex_h, dpi, dd, &L);

        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            if (lab_event(&e)) { sim_overlay_dirty=true; continue; }
            if (e.type==SDL_EVENT_WINDOW_CLOSE_REQUESTED && SDL_GetWindowFromEvent(&e)==g_win) quit=true;
            if (e.type == SDL_EVENT_QUIT) {
                quit = true;
            } else if (e.type == SDL_EVENT_WINDOW_MOUSE_LEAVE) {
                if (hover_top_zone || hover_key || hover_bezel_model || hover_bar_close ||
                    hover_bar_model || hover_bar_sig || hover_bar_help || hover_dd_item != -1) {
                    hover_top_zone = false;
                    hover_key = 0;
                    hover_bezel_model = hover_bar_close = hover_bar_model = hover_bar_sig = hover_bar_help = false;
                    hover_dd_item = -1;
                    sim_overlay_dirty = true;
                }
            } else if (e.type == SDL_EVENT_KEY_DOWN && !e.key.repeat) {
                SDL_Keycode sym = e.key.key;
                bool cmd = (e.key.mod & (SDL_KMOD_GUI | SDL_KMOD_CTRL)) != 0;
                if (cmd && sym == SDLK_Q) {
                    quit = true;
                } else if (cmd && (sym == SDLK_EQUALS || sym == SDLK_PLUS)) {
                    int lw = 0, lh = 0;
                    SDL_GetWindowSize(g_win, &lw, &lh);
                    resize_window_height(lh + 64);
                } else if (cmd && sym == SDLK_MINUS) {
                    int lw = 0, lh = 0;
                    SDL_GetWindowSize(g_win, &lw, &lh);
                    resize_window_height(lh - 64);
                } else if (cmd && sym == SDLK_0) {
                    resize_window_height(default_lh);
                } else if (sym == SDLK_SLASH && (e.key.mod & SDL_KMOD_SHIFT)) {
                    show_help = !show_help;
                    dd = SIM_DD_NONE;
                    sim_overlay_dirty = true;
                } else if (sym == SDLK_ESCAPE && (dd != SIM_DD_NONE || show_help)) {
                    dd = SIM_DD_NONE;
                    show_help = false;
                    sim_overlay_dirty = true;
                } else if (sym == SDLK_B) {
                    lab_toggle(g_win);
                    sim_overlay_dirty=true;
                } else if (sym == SDLK_X) {
                    lab_xy(!sim_xy());
                } else if (sym == SDLK_TAB) {
                    enum sim_signal_preset next=(sim_fpga_preset()+1)%SIM_SIG_COUNT;
                    if (next==SIM_SIG_PATCH) lab_connect();
                    else sim_fpga_set_preset(next);
                    sim_overlay_dirty = true;
                } else {
                    int k = sdl_key_to_scope(sym);
                    if (k) { held_kb_key = k; sim_overlay_dirty = true; }
                }
            } else if (e.type == SDL_EVENT_KEY_UP) {
                int k = sdl_key_to_scope(e.key.key);
                if (k && k == held_kb_key) { held_kb_key = 0; sim_overlay_dirty = true; }
            } else if (e.type == SDL_EVENT_MOUSE_MOTION) {
                int mx = (int)lround(e.motion.x * dpi);
                int my = (int)lround(e.motion.y * dpi);
                bool ntop = (e.motion.y < 82.0f);
                if (ntop != hover_top_zone) {
                    hover_top_zone = ntop;
                    show_hud = (hover_top_zone || hud_pinned || dd == SIM_DD_MODEL_TOP || dd == SIM_DD_SIGNAL || show_help);
                    sim_overlay_dirty = true;
                }
                struct sim_hit h = sim_skin_hit_test(&L, dd, show_hud, mx, my);
                int nhk = 0, nhdd = -1;
                bool nhbm = false, nhbc = false, nhbar_m = false, nhbar_s = false, nhbar_h = false;
                if (h.kind == SIM_HIT_BTN) nhk = h.value;
                else if (h.kind == SIM_HIT_BEZEL_MODEL) nhbm = true;
                else if (h.kind == SIM_HIT_BAR_CLOSE) nhbc = true;
                else if (h.kind == SIM_HIT_BAR_MODEL) nhbar_m = true;
                else if (h.kind == SIM_HIT_BAR_SIGNAL) nhbar_s = true;
                else if (h.kind == SIM_HIT_BAR_HELP) nhbar_h = true;
                else if (h.kind == SIM_HIT_DD_MODEL || h.kind == SIM_HIT_DD_SIGNAL) nhdd = h.value;

                if (nhk != hover_key || nhdd != hover_dd_item || nhbm != hover_bezel_model ||
                    nhbc != hover_bar_close || nhbar_m != hover_bar_model ||
                    nhbar_s != hover_bar_sig || nhbar_h != hover_bar_help) {
                    hover_key = nhk;
                    hover_dd_item = nhdd;
                    hover_bezel_model = nhbm;
                    hover_bar_close = nhbc;
                    hover_bar_model = nhbar_m;
                    hover_bar_sig = nhbar_s;
                    hover_bar_help = nhbar_h;
                    sim_overlay_dirty = true;
                }

                bool want_hand = (h.kind != SIM_HIT_NONE);
                if (want_hand != is_hand) {
                    is_hand = want_hand;
                    SDL_SetCursor(is_hand ? cur_hand : cur_arrow);
                }
            } else if (e.type == SDL_EVENT_MOUSE_BUTTON_DOWN && e.button.button == SDL_BUTTON_RIGHT) {
                hud_pinned = !hud_pinned;
                sim_overlay_dirty = true;
            } else if (e.type == SDL_EVENT_MOUSE_BUTTON_DOWN && e.button.button == SDL_BUTTON_LEFT) {
                int px = (int)lround(e.button.x * dpi);
                int py = (int)lround(e.button.y * dpi);
                struct sim_hit h = sim_skin_hit_test(&L, dd, show_hud, px, py);

                if (show_help && h.kind != SIM_HIT_BAR_HELP) {
                    show_help = false;
                    sim_overlay_dirty = true;
                    continue;
                }

                switch (h.kind) {
                case SIM_HIT_BAR_CLOSE:
                    quit = true;
                    break;
                case SIM_HIT_DD_MODEL:
                    sim_apply_model(h.value);
                    dd = SIM_DD_NONE;
                    sim_overlay_dirty = true;
                    break;
                case SIM_HIT_DD_SIGNAL:
                    if (h.value==SIM_SIG_PATCH) lab_connect();
                    else sim_fpga_set_preset((enum sim_signal_preset)h.value);
                    dd = SIM_DD_NONE;
                    sim_overlay_dirty = true;
                    break;
                case SIM_HIT_BAR_MODEL:
                    dd = (dd == SIM_DD_MODEL_TOP) ? SIM_DD_NONE : SIM_DD_MODEL_TOP;
                    show_help = false;
                    hover_dd_item = -1;
                    sim_overlay_dirty = true;
                    break;
                case SIM_HIT_BEZEL_MODEL:
                    dd = (dd == SIM_DD_MODEL_BEZEL) ? SIM_DD_NONE : SIM_DD_MODEL_BEZEL;
                    show_help = false;
                    hover_dd_item = -1;
                    sim_overlay_dirty = true;
                    break;
                case SIM_HIT_BAR_SIGNAL:
                    dd = (dd == SIM_DD_SIGNAL) ? SIM_DD_NONE : SIM_DD_SIGNAL;
                    show_help = false;
                    hover_dd_item = -1;
                    sim_overlay_dirty = true;
                    break;
                case SIM_HIT_BAR_HELP:
                    show_help = !show_help;
                    dd = SIM_DD_NONE;
                    sim_overlay_dirty = true;
                    break;
                case SIM_HIT_BTN:
                    if (dd != SIM_DD_NONE) {
                        dd = SIM_DD_NONE;
                        sim_overlay_dirty = true;
                    } else {
                        held_mouse_key = h.value;
                        sim_overlay_dirty = true;
                    }
                    break;
                case SIM_HIT_NONE:
                    if (dd != SIM_DD_NONE) {
                        dd = SIM_DD_NONE;
                        sim_overlay_dirty = true;
                    }
                    break;
                }
            } else if (e.type == SDL_EVENT_MOUSE_BUTTON_UP && e.button.button == SDL_BUTTON_LEFT) {
                if (held_mouse_key != 0) {
                    held_mouse_key = 0;
                    sim_overlay_dirty = true;
                }
            }
        }

        int active_visual = held_mouse_key ? held_mouse_key : held_kb_key;
        int fw_key = (sim_pwr_state == PWR_ON && active_visual > 0) ? active_visual : 0;
        bool pwr_down = (active_visual == SIM_KEY_POWER);
        sim_platform_set_key(fw_key);
        sim_net_poll(scpi_exec_capture);
        sim_fw_tick((uint32_t)SDL_GetTicks(), pwr_down);

        bool led_now = modes_run_led();
        if (led_now != last_led_green || sim_pwr_state != last_pwr) {
            last_led_green = led_now;
            last_pwr = sim_pwr_state;
            sim_overlay_dirty = true;
        }

        show_hud = (hover_top_zone || hud_pinned || dd == SIM_DD_MODEL_TOP || dd == SIM_DD_SIGNAL || show_help);
        sim_skin_layout(tex_w, tex_h, dpi, dd, &L);

        if (sim_static_dirty && static_buf) {
            sim_skin_render_static(static_buf, tex_w, &L, sim_model_idx);
            SDL_UpdateTexture(static_tex, NULL, static_buf, tex_w * 4);
            sim_static_dirty = false;
        }

        if (sim_overlay_dirty && overlay_buf) {
            struct sim_overlay_state st = {
                .model_idx = sim_model_idx,
                .signal_idx = (int)sim_fpga_preset(),
                .power_on = (sim_pwr_state == PWR_ON),
                .led_green = led_now,
                .scpi_up = listening,
                .show_hud = show_hud,
                .active_key = active_visual,
                .hover_key = hover_key,
                .hover_bezel_model = hover_bezel_model,
                .hover_bar_close = hover_bar_close,
                .hover_bar_model = hover_bar_model,
                .hover_bar_sig = hover_bar_sig,
                .hover_bar_help = hover_bar_help,
                .dd = dd,
                .hover_dd_item = hover_dd_item,
                .show_help = show_help,
            };
            sim_skin_render_overlay(overlay_buf, tex_w, &L, &st);
            SDL_UpdateTexture(overlay_tex, NULL, overlay_buf, tex_w * 4);
            sim_overlay_dirty = false;
        }

        // Clear with alpha=0 so desktop shows seamlessly around the physical device
        SDL_SetRenderDrawColor(ren, 0, 0, 0, 0);
        SDL_RenderClear(ren);
        SDL_RenderTexture(ren, static_tex, NULL, NULL);

        uint16_t bl = sim_fpga_backlight();
        if (sim_pwr_state == PWR_ON && bl > 0) {
            sim_fpga_render(lcd_fb);
            SDL_UpdateTexture(lcd_tex, NULL, lcd_fb, SIM_LCD_W * 4);
            uint8_t a = bl >= 300 ? 255 : (uint8_t)(bl * 255U / 300U);
            SDL_SetTextureAlphaMod(lcd_tex, a);
            SDL_FRect dst_lcd = {(float)L.lcd.x, (float)L.lcd.y, (float)L.lcd.w, (float)L.lcd.h};
            SDL_RenderTexture(ren, lcd_tex, NULL, &dst_lcd);
        }

        SDL_RenderTexture(ren, overlay_tex, NULL, NULL);
        SDL_RenderPresent(ren);
        lab_render();
        SDL_Delay(12);
    }

    sim_net_close();
    lab_close();
    SDL_DestroyCursor(cur_arrow);
    SDL_DestroyCursor(cur_hand);
    if (static_tex) SDL_DestroyTexture(static_tex);
    if (overlay_tex) SDL_DestroyTexture(overlay_tex);
    free(static_buf);
    free(overlay_buf);
    SDL_DestroyTexture(lcd_tex);
    SDL_DestroyRenderer(ren);
    SDL_DestroyWindow(g_win);
    SDL_Quit();
    sim_skin_shutdown();
    return 0;
}
