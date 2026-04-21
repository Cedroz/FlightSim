# Compiler and Flags
CXX = g++
CXXFLAGS = -Wall -I. -std=c++17 -DFLIGHTSIM_PLATFORM_HOST=1

# List all your .cpp files here
SOURCES = main.cpp \
          port/host/PlatformHost.cpp \
          core/Scheduler.cpp \
          core/Metrics.cpp \
          simulation/PhysicsEngine.cpp \
          sensors/IMU.cpp \
          control/FlightController.cpp \
          control/AttitudeController.cpp \
          actuators/Motor.cpp \
          telemetry/Logger.cpp \
		  control/PID.cpp

# Turn .cpp list into .o (object) files
OBJECTS = $(SOURCES:.cpp=.o)

# The name of your finished program
TARGET = flightsim

# Default rule: build the whole thing
all: $(TARGET)

# Link the object files into the final executable
$(TARGET): $(OBJECTS)
	$(CXX) $(CXXFLAGS) $(OBJECTS) -o $(TARGET)

# Rule for compiling .cpp to .o
%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

# Clean up build files
clean:
	rm -f $(OBJECTS) $(TARGET) log.csv