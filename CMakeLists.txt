# FlightSim: `flightsim` = host desktop sim; `flightsim_mcu` = portable core +
# MCU stubs (different entrypoint + port layer). For ARM Cortex-M, pass
# -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake when you also supply startup
# code and a linker script; the link step is vendor-specific beyond this skeleton.

cmake_minimum_required(VERSION 3.16)
project(flightsim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(FLIGHTSIM_COMMON_HEADERS
    port/Platform.h
    core/SystemState.h
    core/Math3D.h
    simulation/VehicleConstants.h
    simulation/PhysicsEngine.h
    sensors/Sensor.h
    sensors/IMU.h
    control/PID.h
    control/AttitudeController.h
    control/FlightController.h
    actuators/Motor.h
)

set(FLIGHTSIM_CORE_SOURCES
    simulation/PhysicsEngine.cpp
    sensors/IMU.cpp
    control/FlightController.cpp
    control/AttitudeController.cpp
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
    ${FLIGHTSIM_CORE_SOURCES}
)
target_sources(flightsim PRIVATE ${FLIGHTSIM_COMMON_HEADERS})
target_include_directories(flightsim PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(flightsim PRIVATE FLIGHTSIM_PLATFORM_HOST=1)

# --- MCU skeleton: portable core + stub platform; finite run for CI / smoke ---
add_executable(flightsim_mcu
    main_mcu.cpp
    port/mcu/PlatformMcu.cpp
    ${FLIGHTSIM_CORE_SOURCES}
)
target_sources(flightsim_mcu PRIVATE ${FLIGHTSIM_COMMON_HEADERS})
target_include_directories(flightsim_mcu PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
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
