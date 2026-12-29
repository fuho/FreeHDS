// Simulator shim for src/fpga.h (placed ahead of FreeHDS/src in -I order).
#ifndef FPGA_H
#define FPGA_H

#include <stdbool.h>
#include <stdint.h>

#include "fpga_regs.h"

void fpga_bus_init(void);
bool fpga_wait_ready(uint32_t timeout_ms);
void fpga_write(uint8_t index, uint16_t value);
uint16_t fpga_read(uint8_t index);
volatile uint16_t *fpga_reg(uint8_t index);

#endif
