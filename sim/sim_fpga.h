// Fast behavioral FreeHDS custom gateware + LCD compositor simulator.
#ifndef SIM_FPGA_H
#define SIM_FPGA_H

#include <stdbool.h>
#include <stdint.h>
#include "sim_circuit.h"

#define SIM_LCD_W 320
#define SIM_LCD_H 240

enum sim_signal_preset {
    SIM_SIG_SINE_SQ = 0,   // CH1: 1 kHz 2 Vpp sine, CH2: 2 kHz 1.5 Vpp square
    SIM_SIG_UART,          // CH1: 115200 8N1 ASCII "FreeHDS HDS272S\r\n" (0-3.3 V)
    SIM_SIG_I2C,           // CH1: SDA, CH2: SCL (100 kHz EEPROM write)
    SIM_SIG_GLITCH,        // CH1: 10 kHz sine + noise + occasional glitch pulse
    SIM_SIG_AWG_LOOP,      // CH1: live loopback of gen.c's 8192x14 DAC table
    SIM_SIG_PATCH,         // virtual bench routes the AWG to both channels
    SIM_SIG_COUNT
};

void sim_fpga_init(void);
const struct circuit *sim_patch(void);
void sim_patch_set(enum circuit_type type, double r, double l, double c, int x, int y, int degrees);
void sim_xy_set(bool on);
bool sim_xy(void);
void sim_fpga_set_preset(enum sim_signal_preset p);
enum sim_signal_preset sim_fpga_preset(void);
const char *sim_fpga_preset_name(enum sim_signal_preset p);

// Advances simulated acquisitions, triggers, measurements, counters, and trace pass.
void sim_fpga_step(uint32_t now_ms);

// Renders the composed 320x240 ARGB8888 image (UI layer over FPGA traces/graticule/refs).
void sim_fpga_render(uint32_t *argb);

// Exposes the latest raw 4-bpp UI layer and palette for PNG export.
const uint8_t *sim_fpga_ui_frame(void);
const uint16_t *sim_fpga_palette(void);
uint16_t sim_fpga_backlight(void);

// Generator state snapshot (for the simulator side panel).
struct sim_gen_info {
    bool on;
    uint16_t engine;
    double freq_hz;
    uint16_t amp_reg, range_reg, offset_reg;
};
void sim_fpga_gen_info(struct sim_gen_info *out);

// Runtime model override in the synthetic calibration record (+0x3C).
void sim_cal_set_model(const char *rec_model_str);

#endif
