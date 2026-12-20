# Board bring-up image. CubeMX still owns every generated peripheral setting.
.DEFAULT_GOAL := all
override TARGET := HuiyaDiag
override BUILD_DIR := build/diagnostics
include Makefile
LDSCRIPT := toolchain/huiya_flash.ld
C_DEFS += -DHUIYA_DIAGNOSTICS

# Deliberately omit the racing application and its large route arrays.
DIAG_SOURCES := Core/Src/diag.c Core/Src/diag_app.c Core/Src/diag_board.c \
 Core/Src/optics_probe.c \
 Core/Src/lsm6dsv16x_protocol.c Core/Src/fault.c Core/Src/drv8316_protocol.c Core/Src/board_safe.c
C_SOURCES += $(DIAG_SOURCES)
vpath %.c $(sort $(dir $(DIAG_SOURCES)))

ifneq ($(words $(notdir $(C_SOURCES))),$(words $(sort $(notdir $(C_SOURCES)))))
$(error Duplicate C source basenames in diagnostic sources)
endif
DIAG_OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(DIAG_SOURCES:.c=.o)))
$(BUILD_DIR)/$(TARGET).elf: $(DIAG_OBJECTS) $(LDSCRIPT) toolchain/diagnostics.mk
$(OBJECTS): toolchain/diagnostics.mk
$(DIAG_OBJECTS): CFLAGS += -std=c11 -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wdouble-promotion
# Keep warnings in our adapters strict without attributing frozen CMSIS/LL
# inline-header warnings to this project.
$(BUILD_DIR)/diag_board.o $(BUILD_DIR)/diag_app.o $(BUILD_DIR)/board_safe.o $(BUILD_DIR)/optics_probe.o: C_INCLUDES := -ICore/Inc $(patsubst -I%,-isystem %,$(filter-out -ICore/Inc,$(C_INCLUDES)))

# The generated recipe uses mkdir without -p, so create its parent first.
$(BUILD_DIR): | build
build:
	mkdir -p $@
