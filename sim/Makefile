# Tandy 2000 / Tandy 2000HD MiSTer Core - Simulation & Verification Makefile
# Cross-platform: Linux, macOS (Homebrew), Windows (MSYS2 UCRT64 / WSL2)

UNAME_S := $(shell uname -s 2>/dev/null || echo Unknown)
ifneq (,$(findstring MINGW,$(UNAME_S))$(findstring MSYS,$(UNAME_S))$(findstring CYGWIN,$(UNAME_S)))
  IS_WINDOWS := 1
  EXEEXT     := .exe
  S80X86_ROM_DIR := $(shell cygpath -m "$(abspath ../rtl/s80x86)")
else
  IS_WINDOWS := 0
  EXEEXT     :=
  S80X86_ROM_DIR := $(abspath ../rtl/s80x86)
endif

VERILATOR  ?= verilator
TOP        := tandy2k_top
BUILD_DIR  := build
OBJ_DIR    := obj_dir
USE_SDL2   ?= auto
USE_IMGUI  ?= auto
USE_LIBPNG ?= auto
TRACE      ?= 0
PACING     ?= 0

# Auto-detect libpng via pkg-config; fall back to built-in zero-dependency PNG writer
ifeq ($(USE_LIBPNG),auto)
  HAVE_LIBPNG := $(shell pkg-config --exists libpng 2>/dev/null && echo 1 || echo 0)
else
  HAVE_LIBPNG := $(USE_LIBPNG)
endif

ifeq ($(HAVE_LIBPNG),1)
  PNG_CFLAGS  := -DUSE_LIBPNG $(shell pkg-config --cflags libpng)
  PNG_LDFLAGS := $(shell pkg-config --libs libpng)
else
  PNG_CFLAGS  :=
  PNG_LDFLAGS :=
endif

# Auto-detect SDL2 via pkg-config for real-time video, audio, and input (--gui)
ifeq ($(USE_SDL2),auto)
  HAVE_SDL2 := $(shell pkg-config --exists sdl2 2>/dev/null && echo 1 || echo 0)
else
  HAVE_SDL2 := $(USE_SDL2)
endif

ifeq ($(HAVE_SDL2),1)
  SDL2_CFLAGS  := -DUSE_SDL2 -DSDL_MAIN_HANDLED $(shell pkg-config --cflags sdl2)
  SDL2_LDFLAGS := $(shell pkg-config --libs sdl2)
else
  SDL2_CFLAGS  :=
  SDL2_LDFLAGS :=
endif

# Auto-enable vendored Dear ImGui overlay when SDL2 is enabled
ifeq ($(USE_IMGUI),auto)
  ifeq ($(HAVE_SDL2),1)
    HAVE_IMGUI := $(if $(wildcard third_party/imgui/imgui.h),1,0)
  else
    HAVE_IMGUI := 0
  endif
else
  HAVE_IMGUI := $(if $(filter 1,$(HAVE_SDL2)),$(USE_IMGUI),0)
endif

ifeq ($(HAVE_IMGUI),1)
  IMGUI_DIR    := third_party/imgui
  IMGUI_CFLAGS := -DUSE_IMGUI -I../$(IMGUI_DIR) -I../$(IMGUI_DIR)/backends
  IMGUI_SRCS   := \
	$(IMGUI_DIR)/imgui.cpp \
	$(IMGUI_DIR)/imgui_draw.cpp \
	$(IMGUI_DIR)/imgui_tables.cpp \
	$(IMGUI_DIR)/imgui_widgets.cpp \
	$(IMGUI_DIR)/backends/imgui_impl_sdl2.cpp \
	$(IMGUI_DIR)/backends/imgui_impl_sdlrenderer2.cpp
else
  IMGUI_CFLAGS :=
  IMGUI_SRCS   :=
endif

ifeq ($(TRACE),1)
  TRACE_VFLAGS := --trace
  TRACE_CFLAGS := -DUSE_TRACE
else
  TRACE_VFLAGS :=
  TRACE_CFLAGS :=
endif

ifeq ($(IS_WINDOWS),1)
  WIN_CFLAGS  := -std=c++17
  WIN_LDFLAGS := -lws2_32
else
  WIN_CFLAGS  :=
  WIN_LDFLAGS :=
endif

SIM_CFLAGS  := -O3 $(TRACE_CFLAGS) $(PNG_CFLAGS) $(SDL2_CFLAGS) $(IMGUI_CFLAGS) $(WIN_CFLAGS)
SIM_LDFLAGS := $(strip $(PNG_LDFLAGS) $(SDL2_LDFLAGS) $(WIN_LDFLAGS))

RTL_FILES := \
	../rtl/s80x86/config.v \
	../rtl/s80x86/FlagsEnum.sv \
	../rtl/s80x86/RegisterEnum.sv \
	../rtl/s80x86/MicrocodeTypes.sv \
	../rtl/s80x86/InstructionDefinitions.sv \
	../rtl/s80x86/Instruction.sv \
	$(wildcard ../rtl/s80x86/alu/*.sv) \
	../rtl/s80x86/Core.sv \
	../rtl/s80x86/CSIPSync.sv \
	../rtl/s80x86/Divider.sv \
	../rtl/s80x86/Fifo.sv \
	../rtl/s80x86/Flags.sv \
	../rtl/s80x86/ImmediateReader.sv \
	../rtl/s80x86/InsnDecoder.sv \
	../rtl/s80x86/IP.sv \
	../rtl/s80x86/JumpTest.sv \
	../rtl/s80x86/LoadStore.sv \
	../rtl/s80x86/LoopCounter.sv \
	../rtl/s80x86/MemArbiter.sv \
	../rtl/s80x86/Microcode.sv \
	../rtl/s80x86/ModRMDecode.sv \
	../rtl/s80x86/PosedgeToPulse.sv \
	../rtl/s80x86/Prefetch.sv \
	../rtl/s80x86/RegisterFile.sv \
	../rtl/s80x86/SegmentOverride.sv \
	../rtl/s80x86/SegmentRegisterFile.sv \
	../rtl/s80x86/TempReg.sv \
	../rtl/tandy2k_clocks.sv \
	../rtl/i80186_pcb.sv \
	../rtl/i80186_timing.sv \
	../rtl/i8259a.sv \
	../rtl/i8253_pit.sv \
	../rtl/i8255a_ppi.sv \
	../rtl/tandy2k_printer.sv \
	../rtl/i8251a_uart.sv \
	../rtl/i8272_fdc.sv \
	../rtl/tandy2k_hdc.sv \
	../rtl/tandy2k_kbd.sv \
	../rtl/tandy2k_clkmouse.sv \
	../rtl/tandy2k_video.sv \
	../rtl/tandy2k_ddram.sv \
	../rtl/tandy2k_top.sv

VERILATOR_FLAGS := \
	--cc --exe --build -j 0 \
	-Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-CASEINCOMPLETE -Wno-UNSIGNED \
	-Wno-PINCONNECTEMPTY -Wno-SYNCASYNCNET -Wno-DECLFILENAME \
	-Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-MULTITOP -Wno-BLKSEQ -Wno-GENUNNAMED \
	-DMICROCODE_ROM_PATH=\"$(S80X86_ROM_DIR)\" \
	-I../rtl/s80x86 -I../rtl/s80x86/alu \
	--top-module $(TOP)

SIM_BIN  := $(BUILD_DIR)/Vtandy2k_sim$(EXEEXT)
TEST_BIN := $(OBJ_DIR)/V$(TOP)$(EXEEXT)

all: sim test

$(SIM_BIN): $(RTL_FILES) sim_main.cpp sdl_frontend.hpp imgui_overlay.hpp $(IMGUI_SRCS)
	@mkdir -p $(BUILD_DIR)
	$(VERILATOR) $(VERILATOR_FLAGS) $(TRACE_VFLAGS) \
		--Mdir $(BUILD_DIR) \
		-GSIM_RAM_KB=896 \
		-GCPU_8MHZ_PACING=$(PACING) \
		-o Vtandy2k_sim$(EXEEXT) \
		-CFLAGS "$(SIM_CFLAGS)" \
		$(if $(SIM_LDFLAGS),-LDFLAGS "$(SIM_LDFLAGS)") \
		$(RTL_FILES) sim_main.cpp $(IMGUI_SRCS)

sim: $(SIM_BIN)

$(TEST_BIN): $(RTL_FILES) tb_tandy2k.cpp
	$(VERILATOR) $(VERILATOR_FLAGS) -O2 \
		--Mdir $(OBJ_DIR) \
		-GCPU_8MHZ_PACING=0 \
		-GFDC_MOTOR_TICK_CLKS=2000 \
		-GLPR_FLUSH_CLKS=20000 \
		$(RTL_FILES) tb_tandy2k.cpp

# The same tests with the CPU held to 8 MHz, as on MiSTer
PACED_DIR := $(OBJ_DIR)/paced
PACED_BIN := $(PACED_DIR)/V$(TOP)$(EXEEXT)

$(PACED_BIN): $(RTL_FILES) tb_tandy2k.cpp
	$(VERILATOR) $(VERILATOR_FLAGS) -O2 -CFLAGS -DPACED \
		--Mdir $(PACED_DIR) \
		-GCPU_8MHZ_PACING=1 \
		-GFDC_MOTOR_TICK_CLKS=2000 \
		-GLPR_FLUSH_CLKS=20000 \
		$(RTL_FILES) tb_tandy2k.cpp

KBD_DIR := $(OBJ_DIR)/kbd
KBD_BIN := $(KBD_DIR)/Vtandy2k_kbd$(EXEEXT)

$(KBD_BIN): ../rtl/tandy2k_kbd.sv tb_kbd.cpp
	$(VERILATOR) --cc --exe --build -j 0 -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-BLKSEQ -Wno-SYNCASYNCNET -O3 \
		-GCLK_HZ=5600000 -CFLAGS -O2 --Mdir $(KBD_DIR) --top-module tandy2k_kbd ../rtl/tandy2k_kbd.sv tb_kbd.cpp

UART_DIR := $(OBJ_DIR)/uart
UART_BIN := $(UART_DIR)/Vi8251a_uart$(EXEEXT)

$(UART_BIN): ../rtl/i8251a_uart.sv tb_uart.cpp
	$(VERILATOR) --cc --exe --build -j 0 -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET -O3 \
		-CFLAGS -O2 --Mdir $(UART_DIR) --top-module i8251a_uart ../rtl/i8251a_uart.sv tb_uart.cpp

FDC_DIR := $(OBJ_DIR)/fdc
FDC_BIN := $(FDC_DIR)/Vi8272_fdc$(EXEEXT)

$(FDC_BIN): ../rtl/i8272_fdc.sv tb_fdc.cpp
	$(VERILATOR) --cc --exe --build -j 0 -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-UNSIGNED -Wno-CASEINCOMPLETE -Wno-SYNCASYNCNET -O3 \
		-CFLAGS -O2 --Mdir $(FDC_DIR) --top-module i8272_fdc ../rtl/i8272_fdc.sv tb_fdc.cpp

CPU_DIR := $(OBJ_DIR)/cpu
CPU_BIN := $(CPU_DIR)/V$(TOP)$(EXEEXT)

$(CPU_BIN): $(RTL_FILES) tb_cpu.cpp
	$(VERILATOR) $(VERILATOR_FLAGS) -O3 -CFLAGS -O2 \
		--Mdir $(CPU_DIR) \
		-GCPU_8MHZ_PACING=1 \
		$(RTL_FILES) tb_cpu.cpp

test: test-kbd test-uart test-fdc test-cpu $(TEST_BIN)
	./$(TEST_BIN)

test-paced: $(PACED_BIN)
	./$(PACED_BIN)

# Keyboard alone, on a slower clock so that key repeat can be timed
test-kbd: $(KBD_BIN)
	./$(KBD_BIN)

# Serial chip alone: every character format, errors and breaks
test-uart: $(UART_BIN)
	./$(UART_BIN)

# Floppy controller alone: a transfer that is stopped late
test-fdc: $(FDC_BIN)
	./$(FDC_BIN)

# Instruction times with the 8 MHz pacing on (the other tests run without it)
test-cpu: $(CPU_BIN)
	./$(CPU_BIN)

clean:
	rm -rf $(BUILD_DIR) $(OBJ_DIR) microcode.bin

.PHONY: all sim test test-kbd test-uart test-fdc test-cpu test-paced clean
