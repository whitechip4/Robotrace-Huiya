# Separate opt-in tuning image. The normal production image
# keeps the tuning menu, the tuning run, the log buffer and the tlog capability
# out; only HUIYA_TUNING_ENABLED selects them, independently of TRACE.
override TARGET := HuiyaTuning
override BUILD_DIR := build/tuning
TUNING := 1
FOC_TIMELINE ?= 1
# Trigger-phase sweep: the
# injected trigger later by TRIGGER_SHIFT ticks and the run's highest compare
# RUN_MAX_COMPARE. Any other pair than 0/5320 builds a separately named image;
# pwm_window.h checks the window and refuses the values outside the tuning image.
TRIGGER_SHIFT ?= 0
RUN_MAX_COMPARE ?= 5320
TRIGGER_SWEEP := $(if $(filter-out 0/5320,$(TRIGGER_SHIFT)/$(RUN_MAX_COMPARE)),1,0)
ifeq ($(TRIGGER_SWEEP),1)
ifneq ($(shell printf '%s' '$(TRIGGER_SHIFT)/$(RUN_MAX_COMPARE)' | grep -xE '(0|[1-9][0-9]{0,3})/[1-9][0-9]{3}'),$(TRIGGER_SHIFT)/$(RUN_MAX_COMPARE))
$(error TRIGGER_SHIFT and RUN_MAX_COMPARE must be decimal ticks without leading zeros)
endif
# The sweep image carries no trace (pwm_window.h refuses it as well).
ifneq ($(filter-out 0,$(TRACE)),)
$(error The trigger sweep excludes TRACE)
endif
override TARGET := HuiyaTuningTrig$(TRIGGER_SHIFT)Max$(RUN_MAX_COMPARE)
override BUILD_DIR := build/tuning-trig$(TRIGGER_SHIFT)-max$(RUN_MAX_COMPARE)
endif
include toolchain/project.mk
ifeq ($(TRIGGER_SWEEP),1)
C_DEFS += -DHUIYA_TRIGGER_SHIFT_TICKS=$(TRIGGER_SHIFT)
C_DEFS += -DHUIYA_RUN_MAX_COMPARE=$(RUN_MAX_COMPARE)
$(OBJECTS) $(HUIYA_OBJECTS): toolchain/tuning.mk
endif
$(BUILD_DIR): | build
build:
	mkdir -p $@
