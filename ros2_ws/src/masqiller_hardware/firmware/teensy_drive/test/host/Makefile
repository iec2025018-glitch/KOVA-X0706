# Host unit tests for the Teensy drive-board firmware (no Teensy toolchain needed):
#   make -C test/host            build + run every test, then syntax-check src/main.cpp against Arduino stubs
#   make -C test/host BUILD=/some/dir
FW    := ../..
HW    := ../../../..
BUILD ?= build
CXX   ?= g++
CXXFLAGS := -std=c++17 -O1 -g -Wall -Wextra -Werror -I$(FW)/lib/masq_safety/src -I$(FW)/lib/masq_link/src -I$(FW)/include
SAFETY := $(FW)/lib/masq_safety/src/safety_core.cpp
LINK   := $(FW)/lib/masq_link/src/masq_link.cpp

all: run syntax

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/test_safety_core: test_safety_core.cpp $(SAFETY) | $(BUILD)
	$(CXX) $(CXXFLAGS) -o $@ test_safety_core.cpp $(SAFETY)

# cross-check against the host (ROS plugin) reference codec
$(BUILD)/test_link: test_link.cpp $(LINK) $(HW)/src/protocol.cpp | $(BUILD)
	$(CXX) $(CXXFLAGS) -I$(HW)/include -o $@ test_link.cpp $(LINK) $(HW)/src/protocol.cpp

run: $(BUILD)/test_safety_core $(BUILD)/test_link
	$(BUILD)/test_safety_core
	$(BUILD)/test_link

syntax:
	$(CXX) -std=gnu++17 -fsyntax-only -Wall -Wextra -Istubs -I$(FW)/lib/masq_safety/src -I$(FW)/lib/masq_link/src \
	  -I$(FW)/include $(FW)/src/main.cpp && echo "main.cpp: syntax OK (Arduino stubs)"

clean:
	rm -rf $(BUILD)

.PHONY: all run syntax clean
