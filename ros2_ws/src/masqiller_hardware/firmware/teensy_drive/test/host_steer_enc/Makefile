# Host unit tests for lib/masq_steer_enc (steering / lift absolute encoders), no Teensy toolchain needed:
#   make -C test/host_steer_enc        build + run (unit tests + bit-exact replay of the Python sim reference)
#   make -C test/host_steer_enc vectors   regenerate vectors.txt from swerve_sim_env stepper_axis.py (python3)
FW    := ../..
BUILD ?= build
CXX   ?= g++
CXXFLAGS := -std=c++17 -O1 -g -Wall -Wextra -Werror -I$(FW)/lib/masq_steer_enc/src
LIB   := $(FW)/lib/masq_steer_enc/src/stepper_encoder.cpp

all: run syntax

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/test_stepper_encoder: test_stepper_encoder.cpp $(LIB) $(FW)/lib/masq_steer_enc/src/stepper_encoder.h | $(BUILD)
	$(CXX) $(CXXFLAGS) -o $@ test_stepper_encoder.cpp $(LIB) -lm

run: $(BUILD)/test_stepper_encoder
	$(BUILD)/test_stepper_encoder vectors.txt

vectors:
	python3 gen_vectors.py > vectors.txt

# the Arduino-only AS5600 / TCA9548A driver against minimal stubs (syntax and types only)
syntax:
	$(CXX) -std=gnu++17 -fsyntax-only -Wall -Wextra -Werror -DARDUINO=10819 -Istubs -I$(FW)/lib/masq_steer_enc/src \
	  $(FW)/lib/masq_steer_enc/src/as5600_bus.cpp && echo "as5600_bus.cpp: syntax OK (Arduino stubs)"

clean:
	rm -rf $(BUILD)

.PHONY: all run vectors syntax clean
