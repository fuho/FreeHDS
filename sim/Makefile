# Desktop SDL3 simulator Makefile for FreeHDS (HDS272S)
FW := ../src
ifeq ($(OS),Windows_NT)
PYTHON ?= python
CC := gcc
EXE := .exe
NET_LIBS := -lws2_32
else
PYTHON ?= python3
CC := cc
endif
SDL_CFLAGS := $(shell pkg-config --cflags sdl3)
SDL_LIBS := $(shell pkg-config --libs sdl3)
CAIRO_CFLAGS := $(shell pkg-config --cflags cairo)
CAIRO_LIBS := $(shell pkg-config --libs cairo)

CFLAGS := -O2 -std=c11 -Wall -Wextra -MMD -MP \
          -Ishims -I. -I$(FW) \
          -include shims/sim_env.h \
          -include shims/fpga.h \
          -DFLASH_FOR_APP -DSCPISIM=1 -DSCPI_MAX_TABLES=21 \
          -DMETER_FREQ_ENABLE=1 -DBATTERY_PB0_ENABLE=1 \
          $(SDL_CFLAGS) $(CAIRO_CFLAGS)
LDFLAGS := $(SDL_LIBS) $(CAIRO_LIBS) $(NET_LIBS) -lm

SIM_SRCS := \
  sim_net.c \
  sim_main.c \
  sim_fpga.c \
  sim_circuit.c \
  sim_lab.c \
  sim_meter.c \
  sim_platform.c \
  sim_skin.c

FW_SRCS := \
  $(FW)/modes.c \
  $(FW)/scope.c \
  $(FW)/scope_hw.c \
  $(FW)/scope_hw_fh.c \
  $(FW)/scope_hw_stock.c \
  $(FW)/scope_ui.c \
  $(FW)/scope_keys.c \
  $(FW)/keyev.c \
  $(FW)/led.c \
  $(FW)/frame.c \
  $(FW)/scheme.c \
  $(FW)/sysmenu.c \
  $(FW)/powermgr.c \
  $(FW)/clock.c \
  $(FW)/clock_scpi.c \
  $(FW)/power_scpi.c \
  $(FW)/power_ui.c \
  $(FW)/shots_scpi.c \
  $(FW)/selfcal.c \
  $(FW)/selfcal_hw.c \
  $(FW)/selfcal_scpi.c \
  $(FW)/selfcal_ui.c \
  $(FW)/autoset.c \
  $(FW)/refs_app.c \
  $(FW)/boardmap.c \
  $(FW)/cal.c \
  $(FW)/model.c \
  $(FW)/timebase.c \
  $(FW)/topbase.c \
  $(FW)/sinc.c \
  $(FW)/vdiv.c \
  $(FW)/screenfreq.c \
  $(FW)/ilv.c \
  $(FW)/ctrfilter.c \
  $(FW)/deepread.c \
  $(FW)/wav_calc.c \
  $(FW)/wake.c \
  $(FW)/gen.c \
  $(FW)/gen_ui.c \
  $(FW)/gen_scpi.c \
  $(FW)/genwave.c \
  $(FW)/genuser.c \
  $(FW)/trigout.c \
  $(FW)/sertrig.c \
  $(FW)/meterfmt.c \
  $(FW)/meterloop.c \
  $(FW)/meterclamp.c \
  $(FW)/meteralarm.c \
  $(FW)/meter_ui.c \
  $(FW)/meter_scpi.c \
  $(FW)/scpi.c \
  $(FW)/scpi_chan.c \
  $(FW)/oscfmt.c \
  $(FW)/osc_scpi.c \
  $(FW)/menu_scpi.c \
  $(FW)/zoyi_scpi.c \
  $(FW)/decode_scpi.c \
  $(FW)/crc32.c \
  $(FW)/decode/decode.c \
  $(FW)/decode/uart.c \
  $(FW)/decode/i2c.c \
  $(FW)/decode/spi.c \
  $(FW)/decode/lin.c \
  $(FW)/decode/can.c \
  $(FW)/decode/modbus.c \
  $(FW)/decode/onewire.c \
  $(FW)/decode/mdio.c \
  $(FW)/decode/ir.c \
  $(FW)/decode/ws2812.c \
  $(FW)/ui/gfx.c \
  $(FW)/ui/fonts.c \
  $(FW)/ui/fonts_text.c \
  $(FW)/ui/widgets.c \
  $(FW)/ui/menu.c \
  $(FW)/ui/menu_scope.c \
  $(FW)/ui/scope_screen.c \
  $(FW)/ui/meter_screen.c \
  $(FW)/ui/gen_screen.c

OBJS := $(patsubst %.c,build/%.o,$(notdir $(SIM_SRCS))) \
        $(patsubst $(FW)/%.c,build/fw_%.o,$(FW_SRCS))

TARGET := freehds-sim$(EXE)

.PHONY: all clean smoke

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) -o $@ $(OBJS) $(LDFLAGS)

build/%.o: %.c Makefile
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

build/fw_%.o: $(FW)/%.c Makefile
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

-include $(OBJS:.o=.d) build/test_circuit.d

smoke: $(TARGET)
	@mkdir -p out/check
	./$(TARGET) --smoke out/check

clean:
	rm -rf build $(TARGET) out/check out/bench

.PHONY: circuit-test
circuit-test: build/test_circuit.o build/sim_circuit.o
	$(CC) -o build/test_circuit$(EXE) $^ -lm
	./build/test_circuit$(EXE)

.PHONY: check
check: $(TARGET) circuit-test
	@mkdir -p out/check out/bench
	./$(TARGET) --smoke out/check
	./$(TARGET) --bench --smoke out/bench
	@printf "invalid" > out/check/invalid.cal
	@! ./$(TARGET) --cal out/check/invalid.cal --smoke out/check 2>out/check/cal-error.txt
	@grep -q 'rejected --cal' out/check/cal-error.txt
	$(PYTHON) -B test_scpi.py ./$(TARGET)

.PHONY: check-tcp
check-tcp: $(TARGET)
	$(PYTHON) -B test_scpi.py ./$(TARGET) --tcp
