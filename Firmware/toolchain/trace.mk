# Separate opt-in debug image. The normal production image keeps tracing out.
override TARGET := HuiyaTrace
override BUILD_DIR := build/trace
TRACE := 1
include toolchain/project.mk
$(BUILD_DIR): | build
build:
	mkdir -p $@
