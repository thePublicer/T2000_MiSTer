VERILATOR ?= verilator
TOP       := tandy2k_top
OBJ_DIR   := obj_dir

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
	../rtl/i8259a.sv \
	../rtl/i8253_pit.sv \
	../rtl/i8255a_ppi.sv \
	../rtl/i8251a_uart.sv \
	../rtl/i8272_fdc.sv \
	../rtl/tandy2k_hdc.sv \
	../rtl/tandy2k_kbd.sv \
	../rtl/tandy2k_clkmouse.sv \
	../rtl/tandy2k_video.sv \
	../rtl/tandy2k_ddram.sv \
	../rtl/tandy2k_top.sv

VERILATOR_FLAGS := \
	--cc --exe --build -j 0 -O2 \
	-Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-CASEINCOMPLETE -Wno-UNSIGNED \
	-Wno-PINCONNECTEMPTY -Wno-SYNCASYNCNET -Wno-DECLFILENAME \
	-Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-MULTITOP -Wno-BLKSEQ -Wno-GENUNNAMED \
	-I../rtl/s80x86 -I../rtl/s80x86/alu \
	-GCPU_8MHZ_PACING=0 \
	--top-module $(TOP)

all: test

$(OBJ_DIR)/V$(TOP): $(RTL_FILES) tb_tandy2k.cpp
	$(VERILATOR) $(VERILATOR_FLAGS) $(RTL_FILES) tb_tandy2k.cpp

test: $(OBJ_DIR)/V$(TOP)
	ln -sf ../rtl/s80x86/microcode.bin microcode.bin
	./$(OBJ_DIR)/V$(TOP)

clean:
	rm -rf $(OBJ_DIR) microcode.bin

.PHONY: all test clean
