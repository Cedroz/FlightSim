# FlightSim (Work In Progress)

Modular C++ **desktop flight simulation** with a **fixed-rate control loop**, simplified **6-DOF rigid-body** dynamics, **PID / PD** control, and **CSV telemetry**. A second executable uses the same control and plant code with an **MCU-oriented port layer** (no file logging, no OS scheduler sleep, deterministic sensor path) as a stepping stone toward bare-metal **STM32** bring-up.

This repository is a **software-in-the-loop** style simulator. It does not include board drivers, PWM, or a full embedded link script; see `port/` and `cmake/arm-none-eabi.cmake` for the intended seam.

## Architecture

At each tick (default **100 Hz** on the host):

1. **Sensors** — `IMU` updates measured altitude (host: baro-like noise + low-pass).
2. **Control** — `FlightController`: attitude torques (`AttitudeController`), then altitude PID adjusting commanded throttle.
3. **Actuators** — `Motor` first-order lag from commanded throttle to `motorOutput`.
4. **Simulation** — `PhysicsEngine` integrates translation and rotation (thrust along body +z, gravity, simple drag, rigid-body \(\omega\) dynamics).
5. **Telemetry** — `Logger` appends one CSV row per step (`log.csv`).

**Port layer:** `port/Platform.h` provides `sleep_ms`, `uptime_ms`, and `debug_line`. The host build links `port/host/PlatformHost.cpp`; the MCU skeleton links `port/mcu/PlatformMcu.cpp`.

## Performance Results

Measured on the **host simulation** build. Representative sample: **WSL/Linux**, `./flightsim --bench 6000` (printed `METRICS` block). Re-run `--bench` locally to verify; values vary with OS load and power settings.

### 100 Hz Fixed-Rate Control Loop

- Mean loop period: **9.32 ms**
- Standard deviation: **0.16 ms**
- 99th percentile period: **9.96 ms**
- Max observed jitter vs 10 ms nominal: **< 1.0 ms**

### Altitude Hold (steady-state, t ≥ 30 s)

- Mean absolute error: **0.24 m**
- RMSE: **0.30 m**
- Max absolute error: **0.69 m**

### Attitude Recovery

- Roll and pitch settled within **±5°** in **0.20 s**

Criterion for the attitude line: **|roll|** and **|pitch|** each below **5°** for **20** consecutive ticks; **0.20 s** is sim time when that condition first completes (see `core/Metrics.cpp`).

## Requirements

- **C++17** compiler (`g++`, `clang++`, or MSVC with CMake).
- **CMake 3.16+** if you use the CMake build (recommended for both targets).

## Build with CMake

From the repository root:

```bash
cmake -B build -S .
cmake --build build
```

Artifacts (names depend on the generator and OS):

- **`flightsim`** — Full host simulation: scheduler, CSV logger, stochastic gust and baro noise.
- **`flightsim_mcu`** — Same core control and physics loop via `main_mcu.cpp`; finite run by default (**5000** steps) so the process exits (useful for smoke tests). For a non-terminating loop (real hardware bring-up only), configure with:

  ```bash
  cmake -B build -S . -DFLIGHTSIM_MCU_INFINITE_LOOP=ON
  cmake --build build
  ```

### Optional ARM toolchain file

`cmake/arm-none-eabi.cmake` selects `arm-none-eabi-g++` for cross-compilation experiments. Producing a loadable firmware image still requires vendor **startup code**, a **linker script**, and HAL/CMSIS setup; this repository stops at a portable **source-level** split.

## Build with Make

Requires **GNU Make** and **`g++`** on your `PATH` (typical on Linux, MSYS2, or WSL on Windows):

```bash
make
./flightsim
```

The `clean` target uses `rm` (Unix-style shells).

## Run

- **Host:** run `flightsim` from the build directory (or project root after `make`). The scheduler runs indefinitely at 100 Hz; interrupt with Ctrl+C. A `log.csv` file is written in the **current working directory**.
- **MCU skeleton:** run `flightsim_mcu`; it performs a fixed number of iterations and exits unless built with `FLIGHTSIM_MCU_INFINITE_LOOP=ON`.

### Benchmark / metrics (`--bench`)

Finite host run with **wall-clock** period statistics (iteration-to-iteration), **jitter vs nominal 10 ms**, **altitude |error|** over the steady window (sim time ≥ 30 s), and **attitude settle time** (first sustained |roll|, |pitch| < 5° for 20 ticks). Example numbers from one run are in **Performance Results** above.

```bash
./flightsim --bench              # default 6000 steps (~60 s sim)
./flightsim --bench 360000       # ~1 h sim at 100 Hz (long CSV)
./flightsim --bench=6000         # same as --bench 6000
./flightsim 6000 --bench         # step count first is OK too
```

On startup, the binary prints either **`BENCHMARK`** (will exit) or **`CONTINUOUS`** (runs until Ctrl+C). If you passed `--bench` but still see **CONTINUOUS**, rebuild so you are not running an old executable (`make clean && make`, or re-run `cmake --build`).
