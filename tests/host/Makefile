# CellGuard host build: firmware logic + fake HAL on the PC
# Author: Yongho Ahn <nanhosoft@gmail.com>
CXX ?= g++
FW := ../../firmware/CellGuardNano
BUILD := build
CXXFLAGS ?= -std=c++11 -O1 -g -Wall -Wextra -Werror -Wno-missing-field-initializers
CPPFLAGS := -I$(FW) -I.
SRCS := $(FW)/cg_crc16.cpp $(FW)/cg_protocol.cpp $(FW)/cg_measure.cpp $(FW)/cg_outputs.cpp $(FW)/cg_controller.cpp

.PHONY: all test sim clean
all: $(BUILD)/test_main $(BUILD)/nano_host_sim

$(BUILD)/test_main: test_main.cpp $(SRCS) fake_hal.h rig.h $(wildcard $(FW)/*.h)
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -o $@ test_main.cpp $(SRCS)

$(BUILD)/nano_host_sim: nano_host_sim.cpp $(SRCS) fake_hal.h rig.h $(wildcard $(FW)/*.h)
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -DCG_HOST_SIM_BUILD=1 -o $@ nano_host_sim.cpp $(SRCS)

test: $(BUILD)/test_main
	./$(BUILD)/test_main

sim: $(BUILD)/nano_host_sim

clean:
	rm -rf $(BUILD)
