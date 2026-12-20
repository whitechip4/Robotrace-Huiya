# Handwritten wrapper: CubeMX owns Makefile; always build through this entry.
.DEFAULT_GOAL := all
RUNLOG ?= 0
FUSION_LOG ?= 0
ifneq ($(FUSION_LOG),0)
ifneq ($(FUSION_LOG),1)
$(error FUSION_LOG must be 0 or 1)
endif
endif
ifeq ($(FUSION_LOG),1)
ifneq ($(RUNLOG),1)
$(error FUSION_LOG requires RUNLOG=1)
endif
ifneq ($(origin UART_BAUD),undefined)
$(error FUSION_LOG uses the standard production baud rate)
endif
endif
ifneq ($(origin UART_BAUD),undefined)
ifneq ($(RUNLOG)/$(UART_BAUD),1/115200)
$(error UART_BAUD can only select the 115200 bit/s run-log comparison image)
endif
endif
ifeq ($(RUNLOG),1)
override TARGET := HuiyaRunLog
override BUILD_DIR := build/runlog
ifeq ($(FUSION_LOG),1)
override TARGET := HuiyaFusionLog
override BUILD_DIR := build/fusion-log
endif
ifeq ($(UART_BAUD),115200)
override TARGET := HuiyaRunLog115200
override BUILD_DIR := build/runlog-uart115200
endif
endif
include Makefile
# Production timing uses the same optimization as the measured profile.
# Diagnostics have their own wrapper and retain their debug configuration.
OPT := -O2
# CubeMX's full-flash script is a reference, not the production memory map.
LDSCRIPT := toolchain/huiya_flash.ld
include toolchain/sources.mk
C_DEFS += -DHUIYA_PRODUCTION
# One fixed rate per production image. Diagnostic images use the CubeMX rate.
UART_BAUD ?= 1000000
C_DEFS += -DHUIYA_UART_BAUD=$(UART_BAUD)
.PHONY: FORCE_UART_BAUD
$(BUILD_DIR)/uart-baud.txt: FORCE_UART_BAUD | $(BUILD_DIR)
	printf '%s\n' '$(UART_BAUD)' > $@.tmp
	cmp -s $@.tmp $@ || cp $@.tmp $@
	rm -f $@.tmp
$(BUILD_DIR)/usart.o: $(BUILD_DIR)/uart-baud.txt
# sqrtf becomes the vsqrt instruction instead of a Flash library call; nothing
# in the firmware reads errno from math functions.
CFLAGS += -fno-math-errno
USE_ITCM ?= 1
FOC_LUT ?= 1
TRACE ?= 0
C_DEFS += -DHUIYA_TRACE_ENABLED=$(TRACE)
# Tuning image: menu, run, log buffer and tlog capability are
# selected by HUIYA_TUNING_ENABLED alone; toolchain/tuning.mk fixes TUNING=1.
TUNING ?= 0
C_DEFS += -DHUIYA_TUNING_ENABLED=$(TUNING)
# F5 uses physical output inhibition. Enabling output requires the later
# F6/F7 change and the operator's approval.
FIRST_RUN_OUTPUT ?= 0
C_DEFS += -DHUIYA_FIRST_RUN_OUTPUT=$(FIRST_RUN_OUTPUT)
# Changing the make selection must rebuild the adapter even without a source
# edit; a stale object must never retain the earlier output permission.
.PHONY: FORCE_FIRST_RUN_OUTPUT
$(BUILD_DIR)/first-run-output.txt: FORCE_FIRST_RUN_OUTPUT | $(BUILD_DIR)
	printf '%s\n' '$(FIRST_RUN_OUTPUT)' > $@.tmp
	cmp -s $@.tmp $@ || cp $@.tmp $@
	rm -f $@.tmp
$(BUILD_DIR)/ui_board.o: $(BUILD_DIR)/first-run-output.txt
# Recompile the notification producer and consumer when the image option
# changes, including when a default build follows a disabled build.
ANCHOR_BEEP ?= 1
C_DEFS += -DHUIYA_ANCHOR_BEEP=$(ANCHOR_BEEP)
.PHONY: FORCE_ANCHOR_BEEP
$(BUILD_DIR)/anchor-beep.txt: FORCE_ANCHOR_BEEP | $(BUILD_DIR)
	printf '%s\n' '$(ANCHOR_BEEP)' > $@.tmp
	cmp -s $@.tmp $@ || cp $@.tmp $@
	rm -f $@.tmp
$(addprefix $(BUILD_DIR)/,run_step.o run_board.o ui_board.o): $(BUILD_DIR)/anchor-beep.txt
SLOW_BEEP ?= 1
C_DEFS += -DHUIYA_SLOW_BEEP=$(SLOW_BEEP)
.PHONY: FORCE_SLOW_BEEP
$(BUILD_DIR)/slow-beep.txt: FORCE_SLOW_BEEP | $(BUILD_DIR)
	printf '%s\n' '$(SLOW_BEEP)' > $@.tmp
	cmp -s $@.tmp $@ || cp $@.tmp $@
	rm -f $@.tmp
$(addprefix $(BUILD_DIR)/,run_step.o run_board.o ui_board.o): $(BUILD_DIR)/slow-beep.txt
ifeq ($(RUNLOG),1)
ifneq ($(TUNING),0)
$(error RUNLOG and TUNING are separate images)
endif
ifneq ($(TRACE),0)
$(error RUNLOG and TRACE are separate images)
endif
endif
C_DEFS += -DHUIYA_RUNLOG_ENABLED=$(RUNLOG)
C_DEFS += -DHUIYA_FUSION_LOG_ENABLED=$(FUSION_LOG)
# the second run's record-only pose trace (run_step.h) is
# built for the run-log image only, which reads it; the others stay as before.
POSE_TRACE := $(if $(filter 1,$(RUNLOG)),$(if $(filter 1,$(FUSION_LOG)),0,1),0)
C_DEFS += -DHUIYA_POSE_TRACE=$(POSE_TRACE)
C_DEFS += -DHUIYA_USE_ITCM=$(USE_ITCM) -DHUIYA_FOC_LUT=$(FOC_LUT)
# CPU load meter: off by default, because
# its per-switch and per-interrupt work changed the measured image.
LOAD_METER ?= 0
C_DEFS += -DHUIYA_LOAD_METER_ENABLED=$(LOAD_METER)
# FOC interrupt timeline: per-sample DWT stamps read
# over SWD. toolchain/tuning.mk turns it on for the tuning image.
FOC_TIMELINE ?= 0
C_DEFS += -DHUIYA_FOC_TIMELINE=$(FOC_TIMELINE)
# Source fingerprint of every image: saved with the
# first-run record and shown in STATUS TIMING FLASH. Identity only; the full
# ELF SHA-256 is attached by the PC tools. Carriage returns are dropped so a
# CRLF and an LF checkout give the same id. The image kind
# (first-run, tuning, run-log, trace) is not part of it.
FIRMWARE_ID := 0x$(shell for f in $(sort $(wildcard Core/Inc/*.h Core/Src/*.c toolchain/*.mk)) toolchain.lock.json; do printf '%s ' "$$f"; tr -d '\r' < "$$f" | sha256sum; done | sha256sum | cut -c1-8)
C_DEFS += -DHUIYA_FIRMWARE_ID=$(FIRMWARE_ID)
.PHONY: FORCE_FIRMWARE_ID
$(BUILD_DIR)/firmware-id.txt: FORCE_FIRMWARE_ID | $(BUILD_DIR)
	printf '%s\n' '$(FIRMWARE_ID)' > $@.tmp
	cmp -s $@.tmp $@ || cp $@.tmp $@
	rm -f $@.tmp
$(BUILD_DIR)/run_board.o $(BUILD_DIR)/uart_runtime.o: $(BUILD_DIR)/firmware-id.txt
ifeq ($(TRACE),1)
# Diagnostic identity only. Full ELF SHA-256 is attached by the PC exporter.
TRACE_FIRMWARE_ID := $(FIRMWARE_ID)
C_DEFS += -DHUIYA_TRACE_FIRMWARE_ID=$(TRACE_FIRMWARE_ID)
.PHONY: FORCE_TRACE_ID
$(BUILD_DIR)/trace-id.txt: FORCE_TRACE_ID | $(BUILD_DIR)
	printf '%s\n' '$(TRACE_FIRMWARE_ID)' > $@.tmp
	cmp -s $@.tmp $@ || cp $@.tmp $@
	rm -f $@.tmp
$(BUILD_DIR)/trace_board.o: $(BUILD_DIR)/trace-id.txt
endif
# The UART parameter formatter uses finite float values with %.9g. Pinned
# newlib-nano omits that support unless explicitly selected at link time.
LDFLAGS += -u _printf_float
PRODUCTION_SOURCES := Core/Src/app.c Core/Src/app_board.c Core/Src/board_safe.c Core/Src/battery.c Core/Src/battery_notice.c \
 Core/Src/motor_cal.c Core/Src/param_board.c Core/Src/param_flash_board.c Core/Src/motor_angle_cal.c Core/Src/ground_move.c Core/Src/uart_board.c Core/Src/uart_runtime.c Core/Src/motor_board.c Core/Src/motor_bench.c Core/Src/drv8316_protocol.c Core/Src/device_board.c Core/Src/sensor_board.c Core/Src/runtime_board.c Core/Src/run_input_board.c Core/Src/ui_board.c Core/Src/fan_board.c Core/Src/fast_code.c Core/Src/load_board.c Core/Src/doctor_board.c Core/Src/record_flash_board.c
HUIYA_SOURCES += $(PRODUCTION_SOURCES)
HUIYA_SOURCES += Core/Src/watchdog_board.c
ifeq ($(TUNING),1)
HUIYA_SOURCES += $(HUIYA_TUNING_SOURCES) Core/Src/tune_board.c Core/Src/tune_run.c
else
HUIYA_SOURCES += Core/Src/run_board.c
endif
ifeq ($(RUNLOG),1)
HUIYA_SOURCES += Core/Src/tune_log.c Core/Src/run_log.c
endif
ifeq ($(FOC_TIMELINE),1)
HUIYA_SOURCES += Core/Src/foc_timeline.c
endif
C_SOURCES += $(HUIYA_SOURCES)
vpath %.c $(sort $(dir $(HUIYA_SOURCES)))

# The generated Makefile flattens object names. Fail instead of colliding.
ifneq ($(words $(notdir $(C_SOURCES))),$(words $(sort $(notdir $(C_SOURCES)))))
$(error Duplicate C source basenames in generated and handwritten sources)
endif
HUIYA_OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(HUIYA_SOURCES:.c=.o)))
# Prerequisites in the generated file were expanded before adding our sources.
$(BUILD_DIR)/$(TARGET).elf: $(HUIYA_OBJECTS) $(LDSCRIPT) toolchain/project.mk toolchain/sources.mk
$(HUIYA_OBJECTS): toolchain/project.mk toolchain/sources.mk
$(OBJECTS): toolchain/project.mk
$(BUILD_DIR)/watchdog_board.o: C_INCLUDES := -ICore/Inc $(patsubst -I%,-isystem %,$(filter-out -ICore/Inc,$(C_INCLUDES)))
ifeq ($(RUNLOG),1)
$(BUILD_DIR): | build
build:
	mkdir -p $@
endif
$(HUIYA_OBJECTS): CFLAGS += -std=c11 -fstack-usage -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wdouble-promotion

$(BUILD_DIR)/uart_runtime.o $(BUILD_DIR)/uart_board.o $(BUILD_DIR)/param_flash_board.o $(BUILD_DIR)/record_flash_board.o $(BUILD_DIR)/motor_board.o $(BUILD_DIR)/app_board.o $(BUILD_DIR)/board_safe.o $(BUILD_DIR)/device_board.o $(BUILD_DIR)/sensor_board.o $(BUILD_DIR)/runtime_board.o $(BUILD_DIR)/ui_board.o $(BUILD_DIR)/fan_board.o $(BUILD_DIR)/fast_code.o $(BUILD_DIR)/load_board.o $(BUILD_DIR)/doctor_board.o $(BUILD_DIR)/run_board.o $(BUILD_DIR)/foc_timeline.o $(BUILD_DIR)/tune_run.o: C_INCLUDES := -ICore/Inc $(patsubst -I%,-isystem %,$(filter-out -ICore/Inc,$(C_INCLUDES)))
