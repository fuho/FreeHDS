// Platform shims, synthetic HDS272S calibration record, PNG screenshot saving, and
// hardware-free module stubs for the FreeHDS desktop simulator.
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <SDL3/SDL_filesystem.h>

#include "battery.h"
#include "beep.h"
#include "board.h"
#include "boardmap.h"
#include "cal.h"
#include "clock.h"
#include "clock_scpi.h"
#include "dataflash.h"
#include "debug_scpi.h"
#include "dflash_etest.h"
#include "fpga_bench.h"
#include "fpga_bench_scpi.h"
#include "gateware.h"
#include "gateware_ui.h"
#include "gwfault.h"
#include "gwfault_hw.h"
#include "gwinstall.h"
#include "keys.h"
#include "loader_mgr.h"
#include "log.h"
#include "logs_app.h"
#include "modes.h"
#include "png_enc.h"
#include "power_scpi.h"
#include "powermgr.h"
#include "refs.h"
#include "refs_app.h"
#include "res.h"
#include "scope.h"
#include "scope_ui.h"
#include "scpi.h"
#include "selfcal.h"
#include "selfcal_hw.h"
#include "selfcal_scpi.h"
#include "settings.h"
#include "shots.h"
#include "shots_scpi.h"
#include "sim_fpga.h"
#include "uart_scpi.h"
#include "ui/gfx.h"
#include "ui_time.h"
#include "usb.h"

// ---- Synthetic HDS272S calibration record (passes cal_check() and model_parse()) ----

uint8_t sim_cal_rec[CAL_REC_LEN];

static void put16(uint32_t off, uint16_t v) {
    sim_cal_rec[off] = (uint8_t)(v & 0xFFU);
    sim_cal_rec[off + 1] = (uint8_t)(v >> 8);
}

static void put32(uint32_t off, uint32_t v) {
    put16(off, (uint16_t)(v & 0xFFFFU));
    put16(off + 2, (uint16_t)(v >> 16));
}

void sim_cal_init_default(void) {
    memset(sim_cal_rec, 0, sizeof sim_cal_rec);
    memcpy(sim_cal_rec + 0x00, "HDS200", 6);
    memcpy(sim_cal_rec + 0x3C, "HDS272S_1", 9);
    sim_cal_rec[0x7C] = 1; // panel type 0
    sim_cal_rec[0x7E] = 1; // multiplicative flatness
    sim_cal_rec[0x1EA] = 0x12;

    // Front-end trims and position DAC endpoints (-75 / +75 counts)
    static const uint16_t trim1[10] = {0x3B5, 0x3AA, 0x3B3, 0x3AC, 0x3B5, 0x3AE, 0x3B3, 0x3AF, 0x3AC, 0x3A7};
    static const uint16_t trim2[10] = {0x3AA, 0x3AD, 0x3AD, 0x3AC, 0x3A8, 0x3AB, 0x3B0, 0x3AC, 0x3AA, 0x39F};
    for (uint32_t k = 0; k < 10; k++) {
        put16(0x282 + 2 * k, trim1[k]);
        put16(0x2A2 + 2 * k, trim2[k]);
        put16(0x202 + 2 * k, 0x3C00);
        put16(0x242 + 2 * k, 0x3900);
        put16(0x222 + 2 * k, 0x3F00);
        put16(0x262 + 2 * k, 0x3C00);
    }
    put16(0x4B0, (uint16_t)(int16_t)-9);
    put16(0x4B8, (uint16_t)(int16_t)-9);
    put16(0x668, (uint16_t)(int16_t)-15);

    // Generator calibration (2 ranges covering 20 mVpp .. 5 Vpp)
    put16(0x46A, 2);
    put16(0x46C, 0x0A8C);
    put16(0x46E, 0x2000);
    put16(0x476, 20);   put16(0x478, 220);
    put16(0x47A, 1500); put16(0x47C, 16000);
    put16(0x47E, 1501); put16(0x480, 5000);
    put16(0x482, 5000); put16(0x484, 16600);
    // Offset calibration points: -2500 mV .. +2500 mV
    put32(0x4A0, (uint32_t)-2500);
    put32(0x4A4, 3400);
    put32(0x4A8, 2500);
    put32(0x4AC, 10440);
}

void sim_cal_set_model(const char *rec_model_str) {
    memset(sim_cal_rec + 0x3C, 0, 20);
    if (rec_model_str) {
        size_t n = strlen(rec_model_str);
        if (n > 19) n = 19;
        memcpy(sim_cal_rec + 0x3C, rec_model_str, n);
    }
}

bool sim_cal_load_file(const char *path) {
    if (strcmp(path, "-") == 0) {
        return fread(sim_cal_rec, 1, CAL_REC_LEN, stdin) == CAL_REC_LEN &&
               getchar() == EOF && !ferror(stdin);
    }
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    bool ok = false;
    if (sz == (long)CAL_REC_LEN) {
        ok = fread(sim_cal_rec, 1, CAL_REC_LEN, f) == CAL_REC_LEN;
    } else if (sz == 512 * 1024) {
        fseek(f, 0x7D800, SEEK_SET);
        ok = fread(sim_cal_rec, 1, CAL_REC_LEN, f) == CAL_REC_LEN;
    } else if (sz == 1024 * 1024) {
        fseek(f, 0xFD000, SEEK_SET);
        ok = fread(sim_cal_rec, 1, CAL_REC_LEN, f) == CAL_REC_LEN;
    }
    fclose(f);
    return ok;
}

// ---- Board clock, LED, logging ----

static uint32_t sim_now_ms;
static bool sim_led_green = true;
static uint16_t sim_key_code = KEYS_IDLE;
static bool sim_pwr_key_down;
static bool sim_pwr_off_req;
static bool sim_verbose;

void sim_platform_set_ms(uint32_t ms) { sim_now_ms = ms; }
void sim_platform_set_key(int key) {
    // Store raw key code encoded as 0x1000 | key so keys_number() decodes directly
    sim_key_code = key > 0 ? (uint16_t)(0x1000U | (unsigned)key) : KEYS_IDLE;
}
void sim_platform_set_power_key(bool down) { sim_pwr_key_down = down; }
bool sim_platform_take_power_off(void) {
    bool v = sim_pwr_off_req;
    sim_pwr_off_req = false;
    return v;
}
bool sim_platform_led_green(void) { return sim_led_green; }
void sim_platform_set_verbose(bool v) { sim_verbose = v; }

void board_power_hold(void) {}
void board_power_off(void) { sim_pwr_off_req = true; }
bool board_power_key(void) { return sim_pwr_key_down; }
void board_run_led_init(bool running) { sim_led_green = running; }
void board_run_led(bool running) { sim_led_green = running; }
void board_watchdog_feed(void) {}
void board_tick_start(void) {}
uint32_t board_millis(void) { return sim_now_ms; }
void board_idle(void) {}

void keys_init(void) {}
void keys_tick(void) {}
uint16_t keys_code(void) { return sim_key_code; }
int keys_number(uint16_t code) {
    if (code == KEYS_IDLE) return 0;
    return (int)(code & 0xFFU);
}

void log_printf(const char *fmt, ...) {
    if (!sim_verbose) return;
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "[fw] ");
    vfprintf(stderr, fmt, ap);
    fprintf(stderr, "\n");
    va_end(ap);
}

// ---- UI timing & beep ----

void ui_time_begin(int screen) { (void)screen; }
void ui_time_end(int screen) { (void)screen; }

void beep_key(uint32_t now) { (void)now; }
void beep_play(const uint16_t *seq, unsigned n, uint32_t now) { (void)seq; (void)n; (void)now; }
void beep_poll(uint32_t now) { (void)now; }
void beep_stop(void) {}
void beep_set(bool on) { (void)on; }
bool beep_busy(void) { return false; }
bool beep_enabled(void) { return false; }

// ---- Battery (simulated USB charging at 82%, 4050 mV) ----

void battery_init(void) {}
void battery_poll(uint32_t now_ms) { (void)now_ms; }
int battery_mv(void) { return 4050; }
int battery_raw(void) { return 2510; }
int battery_percent(void) { return 82; }
int battery_pc3_raw(void) { return 1800; }
uint32_t battery_mcu_sum(void) { return 0; }
int battery_mv_to_percent(int mv) {
    if (mv >= 4150) return 100;
    if (mv <= 3500) return 0;
    return (mv - 3500) * 100 / 650;
}
bool battery_charging(void) { return true; }

// ---- USB / UART SCPI links ----

bool usb_clock_init(void) { return true; }
bool usb_init(void) { return true; }
void usb_poll(void) {}
bool usb_detach(void) { return true; }
bool usb_configured(void) { return true; }
bool usb_tx_busy(void) { return false; }
const char *usb_serial(void) { return "SIM272S000001"; }

void uart_link_init(void) {}
void uart_link_poll(void) {}
void uart_link_stop_tx(void) {}
bool uart_scpi_busy(void) { return false; }
bool uart_scpi_take_loader_request(void) { return false; }
void uart_scpi_poll(bool may_read) { (void)may_read; }
void uart_scpi_last_activity(uint32_t *ms) { if (ms) *ms = 0; }
uint32_t uart_scpi_idle_ms(void) { return 999999U; }
uint32_t uart_scpi_lines(void) { return 0; }
bool uart_scpi_host_recent(uint32_t now_ms) { (void)now_ms; return false; }

// ---- Resource gates (always free in simulator) ----

bool res_replying(void) { return false; }
bool res_usb_may_read(void) { return true; }
bool res_uart_may_read(void) { return true; }
bool res_save_may_start(void) { return true; }
bool res_readback_may_start(void) { return true; }
bool res_record_may_read(void) { return true; }
bool res_wave_may_read(void) { return true; }
bool res_decode_may_run(void) { return true; }
bool res_acq_may_hold(void) { return true; }
bool res_may_draw(void) { return true; }
bool res_flash_may_write(void) { return true; }

// ---- Settings ----

static uint32_t sim_last_scpi_ms;
enum app_mode settings_init(enum app_mode boot) { (void)sim_last_scpi_ms; return boot; }
void settings_poll(uint32_t now, bool quiet) { (void)now; (void)quiet; }
void settings_flush(void) {}
void settings_defaults(void) {}
void settings_text(struct tw *w) { (void)w; }
size_t settings_dflash_report(char *buf, size_t cap) {
    return (size_t)snprintf(buf, cap, "state=sim,chip=virtual");
}

// ---- Screenshots (saves real PNG files to sim/shots/) ----

static char shot_msg[32];
static bool shot_msg_pending;
static uint32_t shot_seq;
static struct { uint32_t seq, ms; char screen[12]; uint32_t bytes; } shot_list[SHOT_KEEP];
static unsigned shot_n;

static void write_u32_be(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static uint32_t crc32_png(uint32_t crc, const uint8_t *buf, size_t len) {
    crc = ~crc;
    for (size_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320U & (-(int32_t)(crc & 1U)));
    }
    return ~crc;
}

static void png_chunk(FILE *f, const char type[4], const uint8_t *data, uint32_t len) {
    uint8_t hdr[8];
    write_u32_be(hdr, len);
    memcpy(hdr + 4, type, 4);
    fwrite(hdr, 1, 8, f);
    if (len) fwrite(data, 1, len, f);
    uint32_t c = crc32_png(0, hdr + 4, 4);
    if (len) c = crc32_png(c, data, len);
    uint8_t cb[4];
    write_u32_be(cb, c);
    fwrite(cb, 1, 4, f);
}

// Tiny uncompressed RGB PNG writer (zero external dependencies beyond libc).
bool sim_save_argb_png(const char *path, const uint32_t *argb, int w, int h) {
    FILE *f = fopen(path, "wb");
    if (!f) return false;
    static const uint8_t sig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
    fwrite(sig, 1, 8, f);
    uint8_t ihdr[13];
    write_u32_be(ihdr, (uint32_t)w);
    write_u32_be(ihdr + 4, (uint32_t)h);
    ihdr[8] = 8; // bit depth
    ihdr[9] = 2; // RGB
    ihdr[10] = 0; ihdr[11] = 0; ihdr[12] = 0;
    png_chunk(f, "IHDR", ihdr, 13);

    size_t row_bytes = 1 + (size_t)w * 3;
    size_t raw_len = row_bytes * (size_t)h;
    uint8_t *raw = malloc(raw_len);
    if (!raw) { fclose(f); return false; }
    for (int y = 0; y < h; y++) {
        uint8_t *r = raw + (size_t)y * row_bytes;
        r[0] = 0; // filter none
        for (int x = 0; x < w; x++) {
            uint32_t p = argb[y * w + x];
            r[1 + x * 3] = (uint8_t)((p >> 16) & 0xFFU);
            r[2 + x * 3] = (uint8_t)((p >> 8) & 0xFFU);
            r[3 + x * 3] = (uint8_t)(p & 0xFFU);
        }
    }

    // Wrap raw deflate stored blocks + Adler-32 in zlib stream
    size_t nblocks = (raw_len + 65534) / 65535;
    size_t zcap = 2 + nblocks * 5 + raw_len + 4;
    uint8_t *z = malloc(zcap);
    if (!z) { free(raw); fclose(f); return false; }
    size_t zp = 0;
    z[zp++] = 0x78; z[zp++] = 0x01; // zlib header (no compression)
    size_t off = 0;
    while (off < raw_len) {
        size_t chunk = raw_len - off;
        if (chunk > 65535) chunk = 65535;
        bool last = (off + chunk == raw_len);
        z[zp++] = last ? 1 : 0;
        z[zp++] = (uint8_t)(chunk & 0xFFU);
        z[zp++] = (uint8_t)(chunk >> 8);
        uint16_t nlen = (uint16_t)~chunk;
        z[zp++] = (uint8_t)(nlen & 0xFFU);
        z[zp++] = (uint8_t)(nlen >> 8);
        memcpy(z + zp, raw + off, chunk);
        zp += chunk;
        off += chunk;
    }
    uint32_t s1 = 1, s2 = 0;
    for (size_t i = 0; i < raw_len; i++) {
        s1 = (s1 + raw[i]) % 65521U;
        s2 = (s2 + s1) % 65521U;
    }
    write_u32_be(z + zp, (s2 << 16) | s1);
    zp += 4;
    png_chunk(f, "IDAT", z, (uint32_t)zp);
    png_chunk(f, "IEND", NULL, 0);
    free(z);
    free(raw);
    fclose(f);
    return true;
}

void shots_init(const struct scrpng_hw *hw, uint8_t *buf, const uint16_t *pal13, uint16_t (*pal_cd)(void)) {
    (void)hw; (void)buf; (void)pal13; (void)pal_cd;
}
bool shots_request(const char *screen, uint32_t now_ms) {
    SDL_CreateDirectory("shots");
    shot_seq++;
    static uint32_t argb[SIM_LCD_W * SIM_LCD_H];
    sim_fpga_render(argb);
    char path[64];
    snprintf(path, sizeof path, "shots/shot_%03u_%s.png", shot_seq, screen ? screen : "OSC");
    bool ok = sim_save_argb_png(path, argb, SIM_LCD_W, SIM_LCD_H);
    if (ok) {
        if (shot_n < SHOT_KEEP) {
            shot_list[shot_n].seq = shot_seq;
            shot_list[shot_n].ms = now_ms;
            strncpy(shot_list[shot_n].screen, screen ? screen : "OSC", 8);
            shot_n++;
        }
        snprintf(shot_msg, sizeof shot_msg, "Saved %u/%u", shot_n, SHOT_KEEP);
    } else {
        snprintf(shot_msg, sizeof shot_msg, "Save failed");
    }
    shot_msg_pending = true;
    return ok;
}
bool shots_busy(void) { return false; }
void shots_request_id(uint32_t *seq, uint32_t *ms) { *seq = shot_seq; *ms = sim_now_ms; }
bool shots_has(uint32_t seq) { (void)seq; return false; }
bool shots_active(void) { return false; }
void shots_poll(uint32_t now_ms) { (void)now_ms; }
void shots_abort(void) {}
bool shots_take_message(char *buf, size_t cap) {
    if (!shot_msg_pending) return false;
    shot_msg_pending = false;
    strncpy(buf, shot_msg, cap - 1);
    buf[cap - 1] = 0;
    return true;
}
unsigned shots_count(void) { return shot_n; }
uint32_t shots_signature(void) { return shot_seq; }
bool shots_info(unsigned n, struct shot_info *i) {
    if (n < 1 || n > shot_n) return false;
    memset(i, 0, sizeof *i);
    i->seq = shot_list[n - 1].seq;
    i->ms = shot_list[n - 1].ms;
    strcpy(i->screen, shot_list[n - 1].screen);
    return true;
}
bool shots_verify(unsigned n) { (void)n; return true; }
bool shots_stream_begin(unsigned n) { (void)n; return false; }
uint32_t shots_stream_len(void) { return 0; }
bool shots_read(uint32_t off, void *buf, size_t len) { (void)off; (void)buf; (void)len; return false; }
void shots_stream_end(void) {}
bool shots_clear(void) { shot_n = 0; return true; }
size_t shots_status(char *buf, size_t cap) {
    return (size_t)snprintf(buf, cap, "state=idle,count=%u", shot_n);
}

// ---- In-memory Reference slots R1-R4 ----

static struct { bool valid; struct ref_info info; int8_t pts[REF_POINTS]; } sim_refs[REF_SLOTS];
static uint32_t ref_seq, ref_sig;

void refs_init(void) {}
bool refs_valid(unsigned n) { return n < REF_SLOTS && sim_refs[n].valid; }
bool refs_info(unsigned n, struct ref_info *i) {
    if (n >= REF_SLOTS || !sim_refs[n].valid) return false;
    *i = sim_refs[n].info;
    return true;
}
enum ref_result refs_save(unsigned n, const struct ref_info *i, const int8_t *pts) {
    if (n >= REF_SLOTS) return REF_FAILED;
    sim_refs[n].valid = true;
    sim_refs[n].info = *i;
    sim_refs[n].info.seq = ++ref_seq;
    memcpy(sim_refs[n].pts, pts, REF_POINTS);
    ref_sig++;
    return REF_OK;
}
enum ref_result refs_clear(unsigned n) {
    if (n >= REF_SLOTS) return REF_FAILED;
    sim_refs[n].valid = false;
    ref_sig++;
    return REF_OK;
}
bool refs_read(unsigned n, unsigned off, int8_t *buf, unsigned len) {
    if (n >= REF_SLOTS || !sim_refs[n].valid || off + len > REF_POINTS) return false;
    memcpy(buf, sim_refs[n].pts + off, len);
    return true;
}
bool refs_active(void) { return false; }
void refs_poll(bool may_erase) { (void)may_erase; }
uint32_t refs_signature(void) { return ref_sig; }

// ---- Logs / Gateware / Loader / Debug / Misc stubs ----

static bool sim_mlog_on;
static unsigned sim_mlog_iv;
void logs_app_init(void) {}
void logs_app_saved(bool scope, uint32_t now) { (void)scope; (void)now; }
void logs_app_poll(uint32_t now, bool s, bool m) { (void)now; (void)s; (void)m; }
bool logs_app_meter_log(void) { return sim_mlog_on; }
bool logs_app_set_meter_log(bool on, uint32_t now) { (void)now; sim_mlog_on = on; return true; }
unsigned logs_app_interval(void) { return sim_mlog_iv; }
void logs_app_set_interval(unsigned i) { sim_mlog_iv = i; }
bool logs_app_take_message(char *buf, unsigned cap) { (void)buf; (void)cap; return false; }

void gateware_init(bool power_on) { (void)power_on; }
void gateware_poll(void) {}
bool gateware_busy(void) { return false; }
bool gateware_reload_due(void) { return false; }
void gateware_reload(void) {}
void gateware_ui_ask(void) {}
void gateware_ui_tell(const char *text) { (void)text; }
bool gateware_ui_writing(void) { return false; }
bool gateware_ui_shown(void) { return false; }
void gateware_ui_key(int key, uint32_t now) { (void)key; (void)now; }
void gateware_ui_poll(void) {}
void gwi_status(struct gwi_status *st) {
    if (st) *st = (struct gwi_status){.state = GWI_IDLE, .msg = ""};
}
void loader_mgr_about(char *out, unsigned size) {
    snprintf(out, size, "Sim (no flash)");
}

void gwfault_hw_init(void) {}
void gwfault_poll(uint32_t now) { (void)now; }
void gwfault_scpi_register(void) {}
void fpga_bench_end(void) {}
void loader_mgr_mailbox(uint32_t a, uint32_t b) { (void)a; (void)b; }
bool loader_mgr_ready(void) { return false; }
void loader_mgr_register(void) {}
void loader_mgr_poll(uint32_t now, bool q, int mv, bool usb) { (void)now; (void)q; (void)mv; (void)usb; }
void dflash_etest_poll(void) {}
void debug_scpi_register(const volatile void *st, size_t sz, volatile uint32_t *inj) { (void)st; (void)sz; (void)inj; }
const struct scrpng_hw debug_screen_hw = {0};

// ---- Dataflash stub (for anything that queries df_info) ----
static struct df_info sim_df = {.state = DF_READY, .jedec = {0xC8, 0x40, 0x17}};
const struct df_info *df_info(void) { return &sim_df; }
const char *df_state_name(enum df_state s) { (void)s; return "sim"; }
