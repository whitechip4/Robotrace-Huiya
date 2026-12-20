# 通常像にだけ走行ログを追加。出力・停止・入力は通常像と同じ。
override TARGET := HuiyaRunLog
override BUILD_DIR := build/runlog
override RUNLOG := 1
include toolchain/project.mk
$(OBJECTS) $(HUIYA_OBJECTS): toolchain/runlog.mk
