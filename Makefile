CXX = g++
CXXFLAGS = -Wall -Wextra -I. -std=c++17
HOSTFLAGS = $(CXXFLAGS) -DFLIGHTSIM_PLATFORM_HOST=1

# Portable flight software: no OS, no HAL, no simulator. Compiled on its own so a
# stray include of simulation/ or port/ breaks the build immediately.
FLIGHT_SOURCES = flight/attitude_estimator.cpp \
                 flight/attitude_control.cpp \
                 flight/elevon_mixer.cpp \
                 flight/flight_core.cpp

# Host-only: plant, sensor models, telemetry, scheduling.
SIM_SOURCES = main.cpp \
              port/host/PlatformHost.cpp \
              core/Scheduler.cpp \
              core/Metrics.cpp \
              simulation/PhysicsEngine.cpp \
              simulation/HandheldPlant.cpp \
              simulation/SyntheticImu.cpp \
              sensors/Barometer.cpp \
              control/FlightController.cpp \
              control/PID.cpp \
              actuators/Motor.cpp \
              telemetry/Logger.cpp

TARGET = flightsim
TEST_TARGET = flight_tests

all: $(TARGET)

$(TARGET): $(SIM_SOURCES) $(FLIGHT_SOURCES)
	$(CXX) $(HOSTFLAGS) $^ -o $@

# Run the flight-core tests. These need no hardware and no simulator.
$(TEST_TARGET): tests/test_flight.cpp $(FLIGHT_SOURCES)
	$(CXX) $(CXXFLAGS) $^ -o $@

test: $(TEST_TARGET)
	./$(TEST_TARGET)

clean:
	rm -f $(TARGET) $(TEST_TARGET) log.csv

.PHONY: all test clean
