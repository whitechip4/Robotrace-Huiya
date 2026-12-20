.DEFAULT_GOAL := all
override TARGET := HuiyaPanel
override BUILD_DIR := build/panel-demo
include Makefile
LDSCRIPT := toolchain/huiya_flash.ld
C_DEFS += -DHUIYA_PANEL_DEMO
PANEL_SOURCES := Core/Src/panel_demo.c Core/Src/panel_attitude.c Core/Src/panel_view.c Core/Src/diag_board.c Core/Src/gyro_cal.c Core/Src/lsm6dsv16x_protocol.c Core/Src/drv8316_protocol.c
C_SOURCES += $(PANEL_SOURCES)
vpath %.c $(sort $(dir $(PANEL_SOURCES)))
PANEL_OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(PANEL_SOURCES:.c=.o)))
$(BUILD_DIR)/$(TARGET).elf: $(PANEL_OBJECTS) $(LDSCRIPT) toolchain/panel_demo.mk
$(OBJECTS) $(PANEL_OBJECTS): toolchain/panel_demo.mk
$(PANEL_OBJECTS): CFLAGS += -std=c11 -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes
$(BUILD_DIR)/diag_board.o $(BUILD_DIR)/panel_demo.o: C_INCLUDES := -ICore/Inc $(patsubst -I%,-isystem %,$(filter-out -ICore/Inc,$(C_INCLUDES)))
$(BUILD_DIR): | build
build:
	mkdir -p $@
