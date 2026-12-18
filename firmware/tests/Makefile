# Host unit tests for the pure-logic firmware core (no hardware needed).
#   make -C firmware/tests        # build and run
CXX ?= g++
SRC_DIR := ../glyph_c3/drill_bit_monitor/src
CAM_DIR := ../esp32_cam/drillsense_cam/src
CXXFLAGS := -std=c++17 -O1 -g -Wall -Wextra -Werror -I$(SRC_DIR) -I$(CAM_DIR) -fsanitize=address,undefined
SRCS := test_main.cpp $(SRC_DIR)/core/state_machine.cpp $(SRC_DIR)/core/vibration.cpp \
        $(SRC_DIR)/core/camera_session.cpp $(SRC_DIR)/protocol/ds_protocol.cpp \
        $(CAM_DIR)/vision/vision.cpp

run: build/ds_tests
	cd $(CURDIR) && ./build/ds_tests

build/ds_tests: $(SRCS) $(wildcard $(SRC_DIR)/core/*.h) $(CAM_DIR)/vision/vision.h $(SRC_DIR)/protocol/ds_protocol.h
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(SRCS) -o $@ -lm

clean:
	rm -rf build
.PHONY: run clean
