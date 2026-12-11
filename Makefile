CXX ?= c++
CXXFLAGS ?= -O2 -std=c++17 -Wall -Wextra -Wpedantic
PYTHON ?= python3
BUILD ?= build

CORE = src/motors.cpp src/simulation.cpp src/transport.cpp
HEADERS = $(wildcard src/*.hpp)

.PHONY: all test clean
all: $(BUILD)/motor-sim

$(BUILD)/motor-sim: src/main.cpp $(CORE) $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -Isrc src/main.cpp $(CORE) $(LDFLAGS) -o $@

$(BUILD)/core-test: tests/core_test.cpp $(CORE) $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -Isrc tests/core_test.cpp $(CORE) $(LDFLAGS) -o $@

test: $(BUILD)/motor-sim $(BUILD)/core-test
	"$(abspath $(BUILD)/core-test)"
	MOTOR_SIM_BINARY=$(abspath $(BUILD)/motor-sim) $(PYTHON) -m unittest discover -s tests -v

clean:
	rm -f -- "$(BUILD)/motor-sim" "$(BUILD)/core-test"
