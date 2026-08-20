# FlightSim (Work In Progress)

Portable C++17 flight software — attitude estimation, PD stabilisation, elevon
mixing — with a desktop simulator that exercises it. The flight code is a
standalone library with no OS, no HAL, and no dependency on the simulator; the
same sources are intended to compile unchanged for an STM32 target.

Built toward a physical demonstrator: a board that senses its own orientation and
drives two servos as control surfaces in response.

## Architecture

The load-bearing split is between **flight software** and **everything else**:

```
flight/          Portable flight core. No OS, no HAL, no simulator.
                 Compiles standalone. This is what ships to the MCU.
  math3d.h              Vec3 / quaternion math
  flight_types.h        ImuSample, Attitude, SurfaceDemand, ServoCommand
  attitude_estimator    Complementary (Mahony-style) filter, gyro + accel
  attitude_control      PD on roll/pitch -> normalized surface demand
  elevon_mixer          Demand -> two servo pulse widths (microseconds)
  flight_core           Facade: step(ImuSample, setpoint, dt) -> ServoCommand

tests/           Host unit tests for flight/. No hardware, no simulator.

simulation/      Plant + sensor models. Sim-only, never linked into flight/.
  PhysicsEngine         6-DOF rigid body (quadrotor plant)
  HandheldPlant         Prescribed tilt of a supported board
  SyntheticImu          Truth -> noisy, biased gyro/accel; fault injection
sensors/         Barometer altitude model
control/         FlightController: the sim's adapter onto flight_core
core/, port/, telemetry/, actuators/   Scheduler, platform hooks, CSV, motor lag
```

`flight/` includes nothing outside itself and the C++ standard library. That is
verified by compiling it with only that directory present:

```bash
mkdir -p /tmp/fcheck && cp -r flight /tmp/fcheck/ && cd /tmp/fcheck
g++ -std=c++17 -Wall -Wextra -Iflight -c flight/*.cpp
```

If that ever fails, a simulator dependency has leaked into flight code.

### Per-tick flow (host, 100 Hz)

1. **Barometer** — measured altitude (noise + low-pass) into `altitudeMeasured`.
2. **SyntheticImu** — truth state into a body-frame `flight::ImuSample`
   (gyro + accel, with bias and noise).
3. **FlightController** — hands the sample to `flight::FlightCore`, which
   estimates attitude, runs the PD law, and mixes to servo pulse widths. Converts
   the normalized demand into a body torque for the sim plant.
4. **Plant** — `PhysicsEngine` (free flight) or `HandheldPlant` (`--handheld`).
5. **Logger** — one CSV row per step, truth and estimate side by side.

The control path reads **only** the estimate. Simulator truth is used for scoring
and for driving the sensor models, never for control.

## Estimator: what is and is not observable

Roll and pitch are corrected against the accelerometer's gravity vector, so they
do not drift. **Yaw is gyro-only and drifts without bound** — there is no
absolute heading reference in a 6-DOF IMU. `isYawTrusted()` returns false, and
yaw is deliberately omitted from the reported error.

Two limitations are asserted by tests rather than left implicit:

- **Linear acceleration corrupts the gravity reference.** The filter gates the
  accel correction on `|a|` being within 10% of 1 g, but lateral acceleration
  adds in quadrature: 3 m/s² gives `|a|` = 10.25, inside the band, and leans the
  estimate by roughly 17°. A magnitude gate cannot fix this; it needs a second
  reference.

- **Bank angle is unobservable on a freely-accelerating multirotor.** Thrust is
  body-fixed. When it trims against gravity, the sum points along body +z
  regardless of bank — measured in this sim at 0.77° off body +z while the
  vehicle was truly banked 6.2°. The accelerometer honestly reads "level". This
  is physics, not a filter bug, and it is why the flight-mode estimator error
  below is ~5° while the handheld-mode error is ~0.15°.

The physical demonstrator is a *supported* board, which has no such degeneracy —
that is the case `--handheld` models, and the case the unit tests cover.

## Performance

Host sim, `./flightsim --bench 6000` (~60 s sim at 100 Hz), WSL/Ubuntu, g++ 11.4.
Re-run locally to verify; wall-clock figures vary with OS load.

### Loop timing (both modes)

| Metric | Value |
|---|---|
| Mean period | 9.31 ms |
| Std deviation | 0.11 ms |
| p99 period | 9.89 ms |
| Max jitter vs 10 ms nominal | 0.37 ms |
| Ticks over 11 ms | 0 |

### Estimator error vs simulator truth (steady window, t ≥ 30 s)

| Mode | roll mean\|e\| / RMSE / max | pitch mean\|e\| / RMSE / max |
|---|---|---|
| `--handheld` (supported board, ±30°/±20° sweep) | 0.12° / 0.15° / 0.31° | 0.18° / 0.22° / 0.43° |
| free flight (quadrotor plant) | 5.12° / 5.58° / 8.06° | 4.65° / 5.06° / 7.20° |

The gap between those two rows is the observability limitation described above,
not a difference in tuning. Both rows use identical filter gains.

### Altitude hold (free-flight mode, steady window)

Mean absolute error 0.97 m, RMSE 1.24 m, max 2.46 m. Degraded relative to earlier
revisions because the altitude loop now compensates tilt using the *estimated*
attitude rather than truth — which is the only information a real vehicle has.

> In `--handheld` mode the altitude and attitude-settle lines are not meaningful:
> the board is held at a fixed height and its attitude is prescribed.

## Requirements

- C++17 compiler (`g++`, `clang++`, or MSVC).
- CMake 3.16+ for the CMake build (recommended; builds all four targets).

## Build

### CMake

```bash
cmake -B build -S .
cmake --build build
ctest --test-dir build --output-on-failure
```

Targets:

- **`flight_core`** — the portable flight library.
- **`flight_tests`** — host unit tests. No hardware, no simulator.
- **`flightsim`** — desktop simulation with CSV telemetry and metrics.
- **`flightsim_mcu`** — same core through the MCU port layer; finite run
  (**5000** steps) so the process exits. For a non-terminating loop (hardware
  bring-up only):

  ```bash
  cmake -B build -S . -DFLIGHTSIM_MCU_INFINITE_LOOP=ON
  ```

### Make

```bash
make          # builds flightsim
make test     # builds and runs flight_tests
./flightsim
```

### Optional ARM toolchain file

`cmake/arm-none-eabi.cmake` selects `arm-none-eabi-g++`. Producing a loadable
image still needs vendor startup code, a linker script, and CMSIS/HAL setup;
this repository stops at the source-level split.

## Run

```bash
./flightsim                      # free flight, runs until Ctrl+C
./flightsim --handheld           # prescribed tilt (the demonstrator's regime)
./flightsim --bench              # finite run, default 6000 steps, prints METRICS
./flightsim --bench 36000        # ~6 min sim
./flightsim --bench --handheld   # estimator scoring where gravity is observable
```

A `log.csv` is written to the current directory with a header row: truth and
estimate side by side (`roll` / `est_roll`), raw IMU, surface demand, and both
servo pulse widths.

On startup the binary prints **`BENCHMARK`** (will exit) or **`CONTINUOUS`**
(runs until Ctrl+C). If you passed `--bench` and still see `CONTINUOUS`, you are
running a stale executable — `make clean && make`.

## Fault injection

`SyntheticImu` carries the hooks, so faults are injected without touching flight
code:

```cpp
imuModel.injectFreeze(true);              // sensor stops updating but still reads valid
imuModel.injectNaN(true);                 // non-finite samples
imuModel.injectAccelScale(0.0f);          // dead accelerometer
imuModel.injectGyroOffset({0.5f, 0, 0});  // large gyro bias
```

`FlightCore` reports `FlightStatus` and centres both servos on `ImuFault` or
`ImuStale`. A **frozen** sensor is deliberately *not* caught inside the core —
the data is well-formed and in range, so detection has to happen upstream. There
is a test asserting exactly that, so the gap stays visible.

## Status

Done: portable flight core, attitude estimator with unit tests, elevon mixing,
failsafe paths, fault-injection hooks, enforced flight/sim boundary.

Not done: real drivers (I2C, timer PWM, UART), binary telemetry framing, the
serial HIL transport, FreeRTOS, CAN.
