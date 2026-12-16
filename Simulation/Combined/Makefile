SHELL := /usr/bin/env bash

ARDUPILOT_DIR ?= $(HOME)/src/ardupilot
VENV_PYTHON   := $(ARDUPILOT_DIR)/.v_env/bin/python3
PYTHON        := $(if $(wildcard $(VENV_PYTHON)),$(VENV_PYTHON),python3)

CXX           := g++
CXXFLAGS      := -O3 -std=c++17 -Wall -Wextra
LDFLAGS       := -lpthread -lrt

TARGET        := mujoco_physics_bridge
SRC           := mujoco_physics_bridge.cpp

# Auto-detect MuJoCo headers and shared library from the active virtualenv
MJ_PKG        := $(shell $(PYTHON) -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))" 2>/dev/null)
MJ_SO         := $(firstword $(wildcard $(MJ_PKG)/libmujoco.so*))

SPEEDUP       ?= 1
HEADLESS      ?= 0

.PHONY: all build rebuild run test clean reset-eeprom help

test:
	$(PYTHON) -m pytest -v tests/

all: build

# Compiles automatically only when mujoco_physics_bridge.cpp is newer than the binary
$(TARGET): $(SRC)
	@if [ -z "$(MJ_PKG)" ] || [ -z "$(MJ_SO)" ]; then \
		echo "Error: Could not find MuJoCo Python package in $(PYTHON)"; \
		exit 1; \
	fi
	@echo "[BUILD] Compiling $(TARGET) against $(MJ_SO)..."
	$(CXX) $(CXXFLAGS) $(SRC) -I"$(MJ_PKG)/include" "$(MJ_SO)" -Wl,-rpath,"$(MJ_PKG)" $(LDFLAGS) -o $(TARGET)

build: $(TARGET)

rebuild:
	rm -f $(TARGET)
	$(MAKE) $(TARGET)

# Builds if needed, then launches the full simulation stack
run: $(TARGET)
	@chmod +x ./start_combined_sim.sh
	SIM_SPEEDUP=$(SPEEDUP) HEADLESS=$(HEADLESS) ./start_combined_sim.sh

# Wipe cached ArduPilot EEPROM files so edits to quad.param / rover.param take effect
reset-eeprom:
	@echo "[RESET] Removing cached SITL eeprom.bin files..."
	rm -f sitl_quad/eeprom.bin sitl_rover/eeprom.bin

clean:
	@echo "[CLEAN] Removing compiled binary, logs, and shared memory..."
	rm -f $(TARGET) /dev/shm/urc_sim_shm /tmp/urc_active_vehicle
	rm -rf sitl_quad/ sitl_rover/ logs/
