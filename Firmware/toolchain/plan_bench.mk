# Isolated output-disabled RAM planning diagnostic. No racing application,
# RTOS startup, acquisition/drive initialization, persistence or UART-v1.
.DEFAULT_GOAL := all
override TARGET := HuiyaPlanBench
override BUILD_DIR := build/plan-bench
include Makefile
OPT := -O2
LDSCRIPT := toolchain/huiya_flash.ld
PLAN_BENCH_BUILD_ID := 0x$(shell sha256sum $(sort $(wildcard Core/Inc/*.h Core/Src/*.c toolchain/*.mk)) toolchain.lock.json | sha256sum | cut -c1-8)
C_DEFS += -DHUIYA_PLAN_BENCH -DHUIYA_PLAN_BENCH_BUILD_ID=$(PLAN_BENCH_BUILD_ID)
.PHONY: FORCE_PLAN_BENCH_ID
$(BUILD_DIR)/plan-bench-id.txt: FORCE_PLAN_BENCH_ID | $(BUILD_DIR)
	printf '%s\n' '$(PLAN_BENCH_BUILD_ID)' > $@.tmp
	cmp -s $@.tmp $@ || cp $@.tmp $@
	rm -f $@.tmp
$(BUILD_DIR)/plan_bench_board.o: $(BUILD_DIR)/plan-bench-id.txt
PLAN_BENCH_SOURCES := Core/Src/plan_bench.c Core/Src/plan_bench_board.c \
 Core/Src/board_safe.c Core/Src/diag_record.c Core/Src/planner_job.c \
 Core/Src/crc32.c Core/Src/route_record.c Core/Src/route_load.c \
 Core/Src/route_plan.c Core/Src/route_path.c Core/Src/route_retime.c \
 Core/Src/route_width.c Core/Src/route_straight.c Core/Src/route_smooth.c Core/Src/route_opt.c \
 Core/Src/route_memory.c Core/Src/route_follow.c Core/Src/route_guard.c \
 Core/Src/line_config.c
C_SOURCES += $(PLAN_BENCH_SOURCES)
vpath %.c $(sort $(dir $(PLAN_BENCH_SOURCES)))
ifneq ($(words $(notdir $(C_SOURCES))),$(words $(sort $(notdir $(C_SOURCES)))))
$(error Duplicate C source basenames in plan bench sources)
endif
PLAN_BENCH_OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(PLAN_BENCH_SOURCES:.c=.o)))
$(BUILD_DIR)/$(TARGET).elf: $(PLAN_BENCH_OBJECTS) $(LDSCRIPT) toolchain/plan_bench.mk
$(OBJECTS): toolchain/plan_bench.mk
$(PLAN_BENCH_OBJECTS): CFLAGS += -std=c11 -fstack-usage -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wdouble-promotion
$(BUILD_DIR)/plan_bench_board.o $(BUILD_DIR)/board_safe.o: C_INCLUDES := -ICore/Inc $(patsubst -I%,-isystem %,$(filter-out -ICore/Inc,$(C_INCLUDES)))
$(BUILD_DIR): | build
build:
	mkdir -p $@
