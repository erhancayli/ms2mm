# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Erhan Çaylı
#
# ms2mm build.
#
# On a QNX development host (QNX SDP 8.0 environment loaded, QNX_HOST set):
#   make                 build build/qnx-x86_64/ms2mm for the QNX target
#   make qnx QNX_ARCH=aarch64le   another target architecture
#
# From the QNX Toolkit for VS Code (it runs `make BUILD_PROFILE=... PLATFORM=... all`):
#   make all             build build/<PLATFORM>-<BUILD_PROFILE>/ms2mm
#
# On a Linux/macOS development machine (g++ or clang++):
#   make test            build and run the unit tests
#   make sanitize        the same with AddressSanitizer and UndefinedBehaviorSanitizer
#   make host            the ms2mm tool for this machine (selftest, status, ctl)
#   make preview         panel preview without a target (build/host/panel_preview)
#
#   make clean

CXXSTD   := -std=c++17
WARN     := -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion \
            -Wdouble-promotion -Wcast-qual -Wformat=2 -Werror
INC      := -Isrc/core -Isrc/app -Isrc/qnx

CORE_SRC := $(wildcard src/core/*.cpp)
APP_SRC  := $(filter-out src/app/main.cpp,$(wildcard src/app/*.cpp))
MAIN_SRC := src/app/main.cpp
QNX_SRC  := $(wildcard src/qnx/*.cpp)
TEST_SRC := $(wildcard tests/*.cpp)
HEADERS  := $(wildcard src/*/*.hpp) tests/testing.hpp

# ---------------------------------------------------------------- QNX target
QNX_ARCH ?= x86_64
QCXX     ?= q++
QNX_DIR  := build/qnx-$(QNX_ARCH)
QFLAGS   = -Vgcc_nto$(QNX_ARCH)_cxx -std=gnu++17 -D_QNX_SOURCE -Wall -Wextra -O2 -g

ifdef QNX_HOST
.DEFAULT_GOAL := qnx
else
.DEFAULT_GOAL := test
endif

.PHONY: all qnx test sanitize host preview clean

qnx: $(QNX_DIR)/ms2mm

# QNX Toolkit layout: the Toolkit uploads build/<PLATFORM>-<BUILD_PROFILE>/<project name>.
PLATFORM      ?= x86_64
BUILD_PROFILE ?= debug
TK_DIR        := build/$(PLATFORM)-$(BUILD_PROFILE)

all: $(TK_DIR)/ms2mm

$(TK_DIR)/ms2mm: QNX_ARCH := $(PLATFORM)
$(TK_DIR)/ms2mm: $(CORE_SRC) $(APP_SRC) $(MAIN_SRC) $(QNX_SRC) $(HEADERS)
	@mkdir -p $(TK_DIR)
	$(QCXX) $(QFLAGS) $(INC) $(CORE_SRC) $(APP_SRC) $(MAIN_SRC) $(QNX_SRC) -o $@ -l socket

$(QNX_DIR)/ms2mm: $(CORE_SRC) $(APP_SRC) $(MAIN_SRC) $(QNX_SRC) $(HEADERS)
	@mkdir -p $(QNX_DIR)
	$(QCXX) $(QFLAGS) $(INC) $(CORE_SRC) $(APP_SRC) $(MAIN_SRC) $(QNX_SRC) -o $@ -l socket

# ------------------------------------------------------- development machine
CXX      ?= g++
OPT      ?= -O2 -g
HOST_DIR := build/host
SAN_DIR  := build/sanitize

$(HOST_DIR)/ms2mm_tests: $(CORE_SRC) $(APP_SRC) $(TEST_SRC) $(HEADERS)
	@mkdir -p $(HOST_DIR)
	$(CXX) $(CXXSTD) $(WARN) $(OPT) $(INC) $(CORE_SRC) $(APP_SRC) $(TEST_SRC) -o $@ -pthread

$(SAN_DIR)/ms2mm_tests: $(CORE_SRC) $(APP_SRC) $(TEST_SRC) $(HEADERS)
	@mkdir -p $(SAN_DIR)
	$(CXX) $(CXXSTD) $(WARN) -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer \
	    -fno-sanitize-recover=all $(INC) $(CORE_SRC) $(APP_SRC) $(TEST_SRC) -o $@ -pthread

$(HOST_DIR)/ms2mm: $(CORE_SRC) $(APP_SRC) $(MAIN_SRC) $(HEADERS)
	@mkdir -p $(HOST_DIR)
	$(CXX) $(CXXSTD) $(WARN) $(OPT) $(INC) $(CORE_SRC) $(APP_SRC) $(MAIN_SRC) -o $@

test: $(HOST_DIR)/ms2mm_tests
	./$(HOST_DIR)/ms2mm_tests

sanitize: $(SAN_DIR)/ms2mm_tests
	./$(SAN_DIR)/ms2mm_tests

host: $(HOST_DIR)/ms2mm

# Panel preview without a QNX target (developer tool, see tools/panel_preview.cpp).
$(HOST_DIR)/panel_preview: $(CORE_SRC) $(APP_SRC) tools/panel_preview.cpp $(HEADERS)
	@mkdir -p $(HOST_DIR)
	$(CXX) $(CXXSTD) $(WARN) $(OPT) $(INC) $(CORE_SRC) $(APP_SRC) tools/panel_preview.cpp -o $@ -pthread

preview: $(HOST_DIR)/panel_preview

clean:
	rm -rf build
