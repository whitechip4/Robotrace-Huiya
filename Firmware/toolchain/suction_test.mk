.DEFAULT_GOAL := all
override TARGET := HuiyaSuction
override BUILD_DIR := build/suction-test
include Makefile
LDSCRIPT := toolchain/huiya_flash.ld
C_DEFS += -DHUIYA_SUCTION_TEST
PANEL_SOURCES := Core/Src/suction_test.c Core/Src/suction_hold.c Core/Src/diag_board.c
C_SOURCES += $(PANEL_SOURCES)
vpath %.c $(sort $(dir $(PANEL_SOURCES)))
PANEL_OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(PANEL_SOURCES:.c=.o)))
$(BUILD_DIR)/$(TARGET).elf: $(PANEL_OBJECTS) $(LDSCRIPT) toolchain/suction_test.mk
$(OBJECTS) $(PANEL_OBJECTS): toolchain/suction_test.mk
$(PANEL_OBJECTS): CFLAGS += -std=c11 -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes
$(BUILD_DIR)/diag_board.o $(BUILD_DIR)/suction_test.o: C_INCLUDES := -ICore/Inc $(patsubst -I%,-isystem %,$(filter-out -ICore/Inc,$(C_INCLUDES)))
$(BUILD_DIR): | build
build:
	mkdir -p $@
