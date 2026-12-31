# Host build of the masqiller Teensy firmware logic (no Teensy toolchain needed):
#   make -C test/host          unit tests (test_core) + gains.h identity check + Teensy main.cpp syntax check
#   make -C test/host fw_sil   the firmware on a pty (SIL with the ROS hardware plugin)
FW     := ../..
TD     := $(FW)/../teensy_drive/lib
PKG    := $(FW)/../..
WPI    := $(HOME)/swerve_metrics/masqiller_tests/pid/teensy/wheel_pi
BUILD  ?= build
CXX    ?= g++
INC    := -I$(FW)/lib/masq_core/src -I$(FW)/include -I$(TD)/masq_safety/src -I$(TD)/masq_link/src \
          -I$(TD)/masq_steer_enc/src -Isil
CXXFLAGS := -std=c++17 -O2 -g -Wall -Wextra $(INC)
CORE   := $(wildcard $(FW)/lib/masq_core/src/*.cpp) $(TD)/masq_safety/src/safety_core.cpp \
          $(TD)/masq_link/src/masq_link.cpp $(TD)/masq_steer_enc/src/stepper_encoder.cpp sil/sim_hal.cpp
HDRS   := $(wildcard $(FW)/lib/masq_core/src/*.h) sil/sim_hal.h
HOSTPROTO := $(PKG)/src/protocol.cpp

all: gains run run555 syntax

$(BUILD)/test_555: test_555.cpp $(CORE) $(HDRS) | $(BUILD)
	$(CXX) $(CXXFLAGS) -DMOTOR_VARIANT=4 -o $@ test_555.cpp $(CORE) -lm

$(BUILD)/test_555_default: test_555.cpp $(CORE) $(HDRS) | $(BUILD)
	$(CXX) $(CXXFLAGS) -o $@ test_555.cpp $(CORE) -lm

run555: $(BUILD)/test_555 $(BUILD)/test_555_default
	$(BUILD)/test_555
	$(BUILD)/test_555_default

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/test_core: test_core.cpp $(CORE) $(HDRS) $(HOSTPROTO) | $(BUILD)
	$(CXX) $(CXXFLAGS) -I$(PKG)/include -o $@ test_core.cpp $(CORE) $(HOSTPROTO) -lm

$(BUILD)/fw_sil: sil/fw_sil.cpp $(CORE) $(HDRS) | $(BUILD)
	$(CXX) $(CXXFLAGS) -o $@ sil/fw_sil.cpp $(CORE) -lm

fw_sil: $(BUILD)/fw_sil

run: $(BUILD)/test_core
	$(BUILD)/test_core

# lib/masq_core/src/gains.h is a copy of the wheel_pi gains (tuned in the sim): must stay identical
gains:
	@if [ -f $(WPI)/gains.h ]; then diff <(tail -n +2 $(FW)/lib/masq_core/src/gains.h) $(WPI)/gains.h >/dev/null \
	  && echo "gains.h: identical to wheel_pi" || { echo "gains.h differs from $(WPI)/gains.h"; exit 1; }; \
	  else echo "gains.h: wheel_pi source not found, skipped"; fi

# src/main.cpp (Teensy HAL) against minimal Arduino/Teensyduino stubs: syntax and types only
syntax:
	@if [ -f $(FW)/src/main.cpp ]; then $(CXX) -std=gnu++17 -fsyntax-only -Wall -Wextra -DARDUINO=10819 -DTEENSYDUINO=159 \
	  -Istubs $(INC) $(FW)/src/main.cpp $(TD)/masq_steer_enc/src/as5600_bus.cpp && echo "src/main.cpp: syntax OK (stubs)"; fi

clean:
	rm -rf $(BUILD)

.PHONY: all run run555 gains syntax fw_sil clean
SHELL := /bin/bash
