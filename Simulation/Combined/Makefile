SHELL := /usr/bin/env bash

ARDUPILOT_DIR ?= $(HOME)/src/ardupilot
VENV_PYTHON   := $(ARDUPILOT_DIR)/.v_env/bin/python3
PYTHON        := $(if $(wildcard $(VENV_PYTHON)),$(VENV_PYTHON),python3)

CXX           := g++
CXXFLAGS      := -O3 -std=c++17 -Wall -Wextra
LDFLAGS       := -lpthread -lrt

BUILD_DIR     := build
TARGET        := $(BUILD_DIR)/mujoco_physics_bridge
SRC           := mujoco_physics_bridge.cpp
TERRAIN_BIN   := $(BUILD_DIR)/utah_terrain.bin

# Auto-detect MuJoCo headers and shared library from the active virtualenv
MJ_PKG        := $(shell $(PYTHON) -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))" 2>/dev/null)
MJ_SO         := $(firstword $(wildcard $(MJ_PKG)/libmujoco.so*))

SPEEDUP       ?= 1
HEADLESS      ?= 0

.PHONY: all compile rebuild run test clean reset-eeprom

all: compile

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)/sitl_quad $(BUILD_DIR)/sitl_rover $(BUILD_DIR)/logs

$(TARGET): $(SRC) | $(BUILD_DIR)
	@if [ -z "$(MJ_PKG)" ] || [ -z "$(MJ_SO)" ]; then \
		echo "Error: Could not find MuJoCo Python package in $(PYTHON)"; \
		exit 1; \
	fi
	@echo "[BUILD] Compiling $(TARGET) against $(MJ_SO)..."
	$(CXX) $(CXXFLAGS) $(SRC) -I"$(MJ_PKG)/include" "$(MJ_SO)" -Wl,-rpath,"$(MJ_PKG)" $(LDFLAGS) -o $(TARGET)

$(TERRAIN_BIN): generate_utah_terrain.py | $(BUILD_DIR)
	@echo "[BUILD] Generating $(TERRAIN_BIN)..."
	$(PYTHON) generate_utah_terrain.py "$(TERRAIN_BIN)"

compile: $(TARGET) $(TERRAIN_BIN)

rebuild:
	rm -f $(TARGET) $(TERRAIN_BIN)
	$(MAKE) compile

run: compile
	@chmod +x ./start_combined_sim.sh
	BUILD_DIR="$(CURDIR)/$(BUILD_DIR)" SIM_SPEEDUP=$(SPEEDUP) HEADLESS=$(HEADLESS) ./start_combined_sim.sh

test:
	$(PYTHON) -m pytest -v tests/

reset-eeprom:
	@echo "[RESET] Removing cached SITL eeprom.bin files..."
	rm -f $(BUILD_DIR)/sitl_quad/eeprom.bin $(BUILD_DIR)/sitl_rover/eeprom.bin

clean:
	@echo "[CLEAN] Removing $(BUILD_DIR)/, shared memory, and lockfiles..."
	rm -rf $(BUILD_DIR) /dev/shm/urc_sim_shm /tmp/urc_active_vehicle
