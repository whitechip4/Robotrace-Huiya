# Minimal standalone indicator test; retain CubeMX clock and safe GPIO setup.
.DEFAULT_GOAL := all
override TARGET := HuiyaLed
override BUILD_DIR := build/led-test
include Makefile
LDSCRIPT := toolchain/huiya_flash.ld
C_DEFS += -DHUIYA_LED_TEST
C_SOURCES += Core/Src/led_test.c
vpath %.c Core/Src
$(BUILD_DIR)/$(TARGET).elf: $(BUILD_DIR)/led_test.o $(LDSCRIPT) toolchain/led_test.mk
$(OBJECTS) $(BUILD_DIR)/led_test.o: toolchain/led_test.mk
$(BUILD_DIR)/led_test.o: CFLAGS += -std=c11 -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes
$(BUILD_DIR)/led_test.o: C_INCLUDES := -ICore/Inc $(patsubst -I%,-isystem %,$(filter-out -ICore/Inc,$(C_INCLUDES)))
$(BUILD_DIR): | build
build:
	mkdir -p $@
