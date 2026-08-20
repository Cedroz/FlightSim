# FlightSim targets:
#   flight_core     - portable flight software. No OS, no HAL, no simulator. This
#                     is the library that ships to the STM32 unchanged.
#   flight_tests    - host unit tests for flight_core.
#   flightsim       - desktop SIL sim: plant + sensor models + CSV telemetry.
#   flightsim_mcu   - same core, MCU port layer, finite run for smoke tests.
#
# For ARM Cortex-M, pass -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake when you
# also supply startup code and a linker script; the link step is vendor-specific
# beyond this skeleton.

cmake_minimum_required(VERSION 3.16)
project(flightsim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
    add_compile_options(/W4)
else()
    add_compile_options(-Wall -Wextra)
endif()

# --- Portable flight core -------------------------------------------------
# The boundary that makes Phase 4 provable: this target does NOT link
# simulation/, sensors/, telemetry/, core/, or port/. If a #include of one ever
# sneaks in, this target stops compiling -- which is the point. Keep it that way.
add_library(flight_core STATIC
    flight/attitude_estimator.cpp
    flight/attitude_control.cpp
    flight/elevon_mixer.cpp
    flight/flight_core.cpp
)
target_include_directories(flight_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# --- Host unit tests ------------------------------------------------------
add_executable(flight_tests tests/test_flight.cpp)
target_link_libraries(flight_tests PRIVATE flight_core)

enable_testing()
add_test(NAME flight_core_tests COMMAND flight_tests)

# --- Simulator-side code (plant, sensor models, adapters) -----------------
set(FLIGHTSIM_SIM_SOURCES
    simulation/PhysicsEngine.cpp
    simulation/HandheldPlant.cpp
    simulation/SyntheticImu.cpp
    sensors/Barometer.cpp
    control/FlightController.cpp
    control/PID.cpp
    actuators/Motor.cpp
)

# --- Host: full sim (CSV log, soft-real-time scheduler) ---
add_executable(flightsim
    main.cpp
    core/Scheduler.cpp
    core/Metrics.cpp
    telemetry/Logger.cpp
    port/host/PlatformHost.cpp
    ${FLIGHTSIM_SIM_SOURCES}
)
target_link_libraries(flightsim PRIVATE flight_core)
target_compile_definitions(flightsim PRIVATE FLIGHTSIM_PLATFORM_HOST=1)

# --- MCU skeleton: portable core + stub platform; finite run for CI / smoke ---
add_executable(flightsim_mcu
    main_mcu.cpp
    port/mcu/PlatformMcu.cpp
    ${FLIGHTSIM_SIM_SOURCES}
)
target_link_libraries(flightsim_mcu PRIVATE flight_core)
option(FLIGHTSIM_MCU_INFINITE_LOOP "MCU target runs forever (embedded / hardware)" OFF)
if(FLIGHTSIM_MCU_INFINITE_LOOP)
    set(FLIGHTSIM_MCU_FINITE_STEPS 0)
else()
    set(FLIGHTSIM_MCU_FINITE_STEPS 5000)
endif()

target_compile_definitions(flightsim_mcu PRIVATE
    FLIGHTSIM_PLATFORM_MCU=1
    FLIGHTSIM_MCU_FINITE_RUN=${FLIGHTSIM_MCU_FINITE_STEPS}
)
