.DEFAULT_GOAL := all
override TARGET := HuiyaTiming
PROFILE_FOC ?= 1
PROFILE_DETAIL ?= 0
PROFILE_FAST_OPTICAL ?= 0
PROFILE_INJECTED ?= 0
PROFILE_MOTOR ?= 0
PROFILE_LUT ?= 0
PROFILE_DCACHE ?= 0
PROFILE_ITCM ?= 0
TIMING_VARIANT :=
ifeq ($(PROFILE_FOC),0)
TIMING_VARIANT := $(TIMING_VARIANT)-no-foc
endif
ifeq ($(PROFILE_DETAIL),1)
TIMING_VARIANT := $(TIMING_VARIANT)-detail
endif
ifeq ($(PROFILE_FAST_OPTICAL),1)
TIMING_VARIANT := $(TIMING_VARIANT)-fast-optical
endif
ifeq ($(PROFILE_INJECTED),1)
TIMING_VARIANT := $(TIMING_VARIANT)-injected
endif
override BUILD_DIR := build/timing-profile$(TIMING_VARIANT)
ifeq ($(PROFILE_MOTOR),1)
override BUILD_DIR := build/timing-profile$(TIMING_VARIANT)-motor
ifneq ($(PROFILE_INJECTED),1)
$(error PROFILE_MOTOR requires PROFILE_INJECTED=1)
endif
ifneq ($(PROFILE_FOC),0)
$(error PROFILE_MOTOR requires PROFILE_FOC=0 to avoid duplicate FOC)
endif
endif
ifeq ($(PROFILE_LUT),1)
TIMING_LUT_DIR := $(BUILD_DIR)-lut
override BUILD_DIR := $(TIMING_LUT_DIR)
endif
ifeq ($(PROFILE_DCACHE),1)
TIMING_CACHE_DIR := $(BUILD_DIR)-dcache
override BUILD_DIR := $(TIMING_CACHE_DIR)
endif
ifeq ($(PROFILE_ITCM),1)
TIMING_ITCM_DIR := $(BUILD_DIR)-itcm
override BUILD_DIR := $(TIMING_ITCM_DIR)
endif
USE_ITCM := $(PROFILE_ITCM)
FOC_LUT := $(PROFILE_LUT)
include toolchain/project.mk
OPT := -O2
C_DEFS += -DHUIYA_TIMING_PROFILE
# Detail records every component call and perturbs the 50 kHz service.
# Default keeps component ABI entries zero and samples outer sensor work 1/64.
C_DEFS += -DHUIYA_TIMING_FOC=$(PROFILE_FOC)
C_DEFS += -DHUIYA_TIMING_INJECTED=$(PROFILE_INJECTED)
C_DEFS += -DHUIYA_TIMING_MOTOR=$(PROFILE_MOTOR)
C_DEFS += -DHUIYA_TIMING_DCACHE=$(PROFILE_DCACHE)
ifeq ($(PROFILE_FAST_OPTICAL),1)
C_DEFS += -DHUIYA_TIMING_FAST_OPTICAL
endif
ifeq ($(PROFILE_DETAIL),1)
C_DEFS += -DHUIYA_TIMING_DETAIL
endif
C_SOURCES += Core/Src/timing_profile.c
TIMING_OBJECT := $(BUILD_DIR)/timing_profile.o
ifeq ($(PROFILE_ITCM),1)
TIMING_OBJECT += $(BUILD_DIR)/fast_code.o
endif
ifeq ($(PROFILE_LUT),1)
TIMING_OBJECT += $(BUILD_DIR)/foc_trig.o
endif
ifeq ($(PROFILE_MOTOR),1)
C_SOURCES += Core/Src/motor_probe.c Core/Src/foc_cases.c Core/Src/timing_work.c Core/Src/timing_stack.c
TIMING_OBJECT += $(addprefix $(BUILD_DIR)/,motor_probe.o motor_sample.o foc_cases.o timing_work.o timing_stack.o)
endif
$(BUILD_DIR)/$(TARGET).elf: $(TIMING_OBJECT) toolchain/timing_profile.mk
$(OBJECTS) $(HUIYA_OBJECTS) $(TIMING_OBJECT): toolchain/timing_profile.mk
$(TIMING_OBJECT): CFLAGS += -std=c11 -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes
$(TIMING_OBJECT): C_INCLUDES := -ICore/Inc $(patsubst -I%,-isystem %,$(filter-out -ICore/Inc,$(C_INCLUDES)))
$(BUILD_DIR): | build
build:
	mkdir -p $@
