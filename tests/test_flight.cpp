// Host unit tests for the portable flight core. No simulator, no hardware.
// These are what make Phase 2 tractable: when real sensor data misbehaves, the
// estimator is already known-correct, so the bug is in the driver or the wiring.

#include "flight/attitude_estimator.h"
#include "flight/elevon_mixer.h"
#include "flight/flight_core.h"

#include <cmath>
#include <cstdio>
#include <limits>

namespace {

int gFailures = 0;
int gChecks = 0;
const char* gCase = "";

constexpr float kDeg = 3.14159265358979f / 180.0f;
constexpr float kG = 9.80665f;

void check(bool ok, const char* what) {
    ++gChecks;
    if (!ok) {
        ++gFailures;
        std::printf("  FAIL [%s] %s\n", gCase, what);
    }
}

void checkNear(float got, float want, float tol, const char* what) {
    ++gChecks;
    if (!std::isfinite(got) || std::fabs(got - want) > tol) {
        ++gFailures;
        std::printf("  FAIL [%s] %s: got %.5f want %.5f (tol %.5f)\n", gCase, what, got, want, tol);
    }
}

// Gravity as an ideal accelerometer sees it at a given static roll/pitch:
// level reads (0,0,+g); roll phi -> (0, g sin phi, g cos phi);
// pitch theta -> (-g sin theta, 0, g cos theta).
Vec3 staticAccel(float roll, float pitch) {
    return Vec3{-kG * std::sin(pitch), kG * std::sin(roll) * std::cos(pitch),
                kG * std::cos(roll) * std::cos(pitch)};
}

void run(const char* name, void (*fn)()) {
    gCase = name;
    const int before = gFailures;
    fn();
    std::printf("%-44s %s\n", name, gFailures == before ? "ok" : "FAILED");
}

// --- Estimator ------------------------------------------------------------

// A board sitting still on a desk at a known tilt must converge to that tilt.
// This is the test that would have caught truth being handed to the controller.
void testStaticTiltConverges() {
    const float rolls[] = {-30.0f, -12.0f, 0.0f, 7.5f, 25.0f};
    const float pitches[] = {-20.0f, 0.0f, 15.0f};
    for (float rollDeg : rolls) {
        for (float pitchDeg : pitches) {
            flight::AttitudeEstimator est;
            const flight::ImuSample s{Vec3::zero(), staticAccel(rollDeg * kDeg, pitchDeg * kDeg)};
            for (int i = 0; i < 2000; ++i) {
                est.update(s, 0.002f);
            }
            checkNear(est.attitude().roll / kDeg, rollDeg, 0.5f, "static roll");
            checkNear(est.attitude().pitch / kDeg, pitchDeg, 0.5f, "static pitch");
        }
    }
}

// First sample should snap to the right attitude rather than sweeping up from
// level, otherwise the surfaces slam during the first second of power-up.
void testInitialAlignmentIsImmediate() {
    flight::AttitudeEstimator est;
    est.update(flight::ImuSample{Vec3::zero(), staticAccel(20.0f * kDeg, -10.0f * kDeg)}, 0.002f);
    checkNear(est.attitude().roll / kDeg, 20.0f, 1.0f, "aligned roll on first sample");
    checkNear(est.attitude().pitch / kDeg, -10.0f, 1.0f, "aligned pitch on first sample");
}

// Gyro-only integration drifts without bound; that is the whole reason the
// accelerometer correction exists. Assert the failure mode is real.
void testGyroAloneDrifts() {
    flight::EstimatorConfig cfg;
    cfg.kp = 0.0f;  // correction disabled
    cfg.ki = 0.0f;
    flight::AttitudeEstimator est(cfg);
    est.resetFromAccel(staticAccel(0.0f, 0.0f));

    const float bias = 2.0f * kDeg;  // 2 deg/s, an unremarkable gyro offset
    const flight::ImuSample s{Vec3{bias, 0.0f, 0.0f}, staticAccel(0.0f, 0.0f)};
    for (int i = 0; i < 3000; ++i) {  // 30 s at 100 Hz
        est.update(s, 0.01f);
    }
    check(std::fabs(est.attitude().roll / kDeg) > 45.0f, "gyro-only drifts past 45 deg in 30 s");
}

// Same bias, correction on: roll must stay pinned near level.
void testAccelCorrectionBoundsDrift() {
    flight::AttitudeEstimator est;
    est.resetFromAccel(staticAccel(0.0f, 0.0f));

    const float bias = 2.0f * kDeg;
    const flight::ImuSample s{Vec3{bias, 0.0f, 0.0f}, staticAccel(0.0f, 0.0f)};
    for (int i = 0; i < 6000; ++i) {
        est.update(s, 0.01f);
    }
    checkNear(est.attitude().roll / kDeg, 0.0f, 1.5f, "corrected roll stays level");
    // The integral term should have identified the offset it was fighting.
    checkNear(est.gyroBias().x, bias, 0.5f * bias, "learned gyro bias");
}

// Yaw has no absolute reference on a 6-DOF IMU. The contract must say so.
void testYawIsNotTrusted() {
    flight::AttitudeEstimator est;
    est.update(flight::ImuSample{Vec3::zero(), staticAccel(0.0f, 0.0f)}, 0.01f);
    check(!est.isYawTrusted(), "yaw reported untrustworthy without magnetometer");
}

// Under linear acceleration the accel vector is not gravity. Correcting toward
// it anyway is how naive filters tilt into every acceleration.
void testAccelRejectedWhenNotOneG() {
    flight::AttitudeEstimator est;
    est.resetFromAccel(staticAccel(0.0f, 0.0f));

    // 5 m/s^2 sideways on top of gravity: |a| = 11.0, outside the 10% band.
    const flight::ImuSample s{Vec3::zero(), Vec3{0.0f, 5.0f, kG}};
    for (int i = 0; i < 200; ++i) {
        est.update(s, 0.01f);
    }
    check(!est.accelTrusted(), "high-g sample rejected");
    checkNear(est.attitude().roll / kDeg, 0.0f, 0.5f, "estimate not dragged by linear accel");

    // Known limitation, asserted so it stays visible: lateral accel adds to
    // gravity in quadrature, so a small one barely moves |a| and slips through
    // the magnitude gate. Here 3 m/s^2 gives |a| = 10.25, inside the band, and
    // the estimate leans by roughly atan(3/9.8) = 17 deg. Catching this needs a
    // second reference (airspeed, GPS, a motion model), not a tighter threshold.
    flight::AttitudeEstimator leaner;
    leaner.resetFromAccel(staticAccel(0.0f, 0.0f));
    const flight::ImuSample mild{Vec3::zero(), Vec3{0.0f, 3.0f, kG}};
    for (int i = 0; i < 2000; ++i) {
        leaner.update(mild, 0.01f);
    }
    check(leaner.accelTrusted(), "mild lateral accel is NOT caught by a magnitude gate");
    check(leaner.attitude().roll / kDeg > 10.0f, "and it does lean the estimate");
}

// A NaN that reaches the quaternion is unrecoverable: every later estimate is
// NaN too. Rejection has to happen at the boundary.
void testNaNIsRejectedNotPropagated() {
    flight::AttitudeEstimator est;
    est.resetFromAccel(staticAccel(10.0f * kDeg, 0.0f));
    const float roll0 = est.attitude().roll;

    const float bad = std::numeric_limits<float>::quiet_NaN();
    est.update(flight::ImuSample{Vec3{bad, bad, bad}, Vec3{bad, bad, bad}}, 0.01f);

    check(std::isfinite(est.attitude().roll), "attitude still finite after NaN sample");
    checkNear(est.attitude().roll, roll0, 1e-6f, "attitude unchanged by rejected sample");

    // And it must still work afterwards.
    for (int i = 0; i < 500; ++i) {
        est.update(flight::ImuSample{Vec3::zero(), staticAccel(10.0f * kDeg, 0.0f)}, 0.01f);
    }
    checkNear(est.attitude().roll / kDeg, 10.0f, 0.5f, "recovers after NaN");
}

// --- Mixer ----------------------------------------------------------------

void testMixerNeutralAndSigns() {
    flight::MixerConfig cfg;
    cfg.reverseRight = false;  // both surfaces same sense, easier to reason about
    flight::ElevonMixer mix(cfg);

    const flight::ServoCommand n = mix.mix(flight::SurfaceDemand{0.0f, 0.0f});
    checkNear(static_cast<float>(n.leftUs), 1500.0f, 0.6f, "neutral left");
    checkNear(static_cast<float>(n.rightUs), 1500.0f, 0.6f, "neutral right");

    // Pure pitch: both surfaces move together.
    const flight::ServoCommand p = mix.mix(flight::SurfaceDemand{0.0f, 0.5f});
    check(p.leftUs > 1500 && p.rightUs > 1500, "pitch moves both surfaces same way");
    checkNear(static_cast<float>(p.leftUs), static_cast<float>(p.rightUs), 0.6f,
              "pitch is symmetric");

    // Pure roll: surfaces move opposite.
    const flight::ServoCommand r = mix.mix(flight::SurfaceDemand{0.5f, 0.0f});
    check(r.leftUs > 1500 && r.rightUs < 1500, "roll moves surfaces opposite");
}

void testMixerClampsToServoLimits() {
    flight::ElevonMixer mix;
    // Roll + pitch both saturated sums to 2.0 before clamping.
    const flight::ServoCommand c = mix.mix(flight::SurfaceDemand{1.0f, 1.0f});
    check(c.leftUs >= 1000 && c.leftUs <= 2000, "left within servo limits");
    check(c.rightUs >= 1000 && c.rightUs <= 2000, "right within servo limits");

    const flight::ServoCommand bad =
        mix.mix(flight::SurfaceDemand{std::numeric_limits<float>::quiet_NaN(), 0.0f});
    check(bad.leftUs >= 1000 && bad.leftUs <= 2000, "NaN demand yields a valid pulse");
}

void testMixerReverseIsMirrored() {
    flight::MixerConfig cfg;
    cfg.reverseRight = true;
    flight::ElevonMixer mix(cfg);
    const flight::ServoCommand r = mix.mix(flight::SurfaceDemand{0.5f, 0.0f});
    // With the right servo reversed, a roll command drives both pulses the same
    // direction in microseconds even though the surfaces move oppositely.
    check(r.leftUs > 1500 && r.rightUs > 1500, "reversed right servo mirrors pulse direction");
}

// --- Core / failsafe ------------------------------------------------------

// Tilt the board, the surfaces must oppose the tilt. This is the whole demo.
void testCoreRespondsToTilt() {
    flight::FlightCore core;
    const flight::ImuSample level{Vec3::zero(), staticAccel(0.0f, 0.0f)};
    for (int i = 0; i < 200; ++i) {
        core.step(level, flight::AttitudeSetpoint{}, 0.01f);
    }

    const flight::ImuSample rolled{Vec3::zero(), staticAccel(20.0f * kDeg, 0.0f)};
    flight::CoreOutput out{};
    for (int i = 0; i < 500; ++i) {
        out = core.step(rolled, flight::AttitudeSetpoint{}, 0.01f);
    }

    check(out.status == flight::FlightStatus::Ok, "core reports Ok");
    checkNear(out.attitude.roll / kDeg, 20.0f, 1.0f, "core tracks roll");
    // Roll error is negative here, so the roll demand must be negative.
    check(out.demand.roll < -0.1f, "surfaces command against the roll");
    // Default config has the right servo reversed (mirrored mounting), so a pure
    // roll command produces EQUAL pulse widths that deflect the surfaces in
    // opposite directions. Both must be off neutral, on the correcting side.
    check(out.servo.leftUs < 1500 && out.servo.rightUs < 1500, "both elevons deflect for roll");

    // Pitch is the reverse: symmetric surface motion, mirrored pulse widths.
    flight::FlightCore pitchCore;
    const flight::ImuSample pitched{Vec3::zero(), staticAccel(0.0f, 15.0f * kDeg)};
    flight::CoreOutput pout{};
    for (int i = 0; i < 700; ++i) {
        pout = pitchCore.step(pitched, flight::AttitudeSetpoint{}, 0.01f);
    }
    checkNear(pout.attitude.pitch / kDeg, 15.0f, 1.0f, "core tracks pitch");
    check(pout.demand.pitch < -0.1f, "surfaces command against the pitch");
    check((pout.servo.leftUs < 1500) != (pout.servo.rightUs < 1500),
          "pitch splits the pulse widths on a mirrored pair");
}

void testCoreHoldsNeutralUntilConverged() {
    flight::FlightCore core;
    const flight::ImuSample s{Vec3::zero(), staticAccel(20.0f * kDeg, 0.0f)};
    const flight::CoreOutput first = core.step(s, flight::AttitudeSetpoint{}, 0.01f);
    check(first.status == flight::FlightStatus::Initializing, "first step is Initializing");
    checkNear(static_cast<float>(first.servo.leftUs), 1500.0f, 0.6f, "neutral while initializing");
}

void testCoreFailsafeOnNaN() {
    flight::FlightCore core;
    const flight::ImuSample good{Vec3::zero(), staticAccel(15.0f * kDeg, 0.0f)};
    for (int i = 0; i < 300; ++i) {
        core.step(good, flight::AttitudeSetpoint{}, 0.01f);
    }

    const float bad = std::numeric_limits<float>::quiet_NaN();
    const flight::CoreOutput out =
        core.step(flight::ImuSample{Vec3{bad, bad, bad}, Vec3{bad, bad, bad}},
                  flight::AttitudeSetpoint{}, 0.01f);
    check(out.status == flight::FlightStatus::ImuFault, "NaN raises ImuFault");
    checkNear(static_cast<float>(out.servo.leftUs), 1500.0f, 0.6f, "failsafe centres left servo");
    checkNear(static_cast<float>(out.servo.rightUs), 1500.0f, 0.6f, "failsafe centres right servo");
}

// One dropped frame is normal; a persistently silent sensor is not.
void testCoreFailsafeOnStaleness() {
    flight::CoreConfig cfg;
    cfg.staleLimit = 5;
    flight::FlightCore core(cfg);
    const flight::ImuSample good{Vec3::zero(), staticAccel(15.0f * kDeg, 0.0f)};
    for (int i = 0; i < 300; ++i) {
        core.step(good, flight::AttitudeSetpoint{}, 0.01f);
    }

    const flight::CoreOutput brief = core.stepWithoutSample(0.01f);
    check(brief.status == flight::FlightStatus::Ok, "single dropped frame is tolerated");

    flight::CoreOutput out{};
    for (int i = 0; i < 10; ++i) {
        out = core.stepWithoutSample(0.01f);
    }
    check(out.status == flight::FlightStatus::ImuStale, "sustained silence raises ImuStale");
    checkNear(static_cast<float>(out.servo.leftUs), 1500.0f, 0.6f, "stale failsafe centres servos");
}

// A frozen sensor still delivers well-formed, in-range samples. Nothing in the
// core can detect it; the fault has to be caught upstream. Documented here so
// the limitation is explicit rather than assumed away.
void testFrozenSensorIsNotDetectedByCore() {
    flight::FlightCore core;
    const flight::ImuSample frozen{Vec3::zero(), staticAccel(0.0f, 0.0f)};
    flight::CoreOutput out{};
    for (int i = 0; i < 400; ++i) {
        out = core.step(frozen, flight::AttitudeSetpoint{}, 0.01f);
    }
    check(out.status == flight::FlightStatus::Ok,
          "frozen-but-valid data reads as Ok (needs upstream freshness check)");
}

}  // namespace

int main() {
    std::printf("flight core tests\n-----------------\n");
    run("estimator: static tilt converges", testStaticTiltConverges);
    run("estimator: immediate initial alignment", testInitialAlignmentIsImmediate);
    run("estimator: gyro alone drifts", testGyroAloneDrifts);
    run("estimator: accel bounds drift, learns bias", testAccelCorrectionBoundsDrift);
    run("estimator: yaw not trusted", testYawIsNotTrusted);
    run("estimator: rejects accel outside 1 g band", testAccelRejectedWhenNotOneG);
    run("estimator: NaN rejected, not propagated", testNaNIsRejectedNotPropagated);
    run("mixer: neutral and mixing signs", testMixerNeutralAndSigns);
    run("mixer: clamps to servo limits", testMixerClampsToServoLimits);
    run("mixer: reverse mirrors pulse", testMixerReverseIsMirrored);
    run("core: responds to tilt", testCoreRespondsToTilt);
    run("core: neutral until converged", testCoreHoldsNeutralUntilConverged);
    run("core: failsafe on NaN", testCoreFailsafeOnNaN);
    run("core: failsafe on staleness", testCoreFailsafeOnStaleness);
    run("core: frozen sensor undetectable here", testFrozenSensorIsNotDetectedByCore);

    std::printf("-----------------\n%d checks, %d failures\n", gChecks, gFailures);
    return gFailures == 0 ? 0 : 1;
}
