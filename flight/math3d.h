#pragma once

#include <algorithm>
#include <cmath>

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    static Vec3 zero() { return Vec3{}; }
};

inline Vec3 operator+(Vec3 a, Vec3 b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Vec3 operator-(Vec3 a, Vec3 b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Vec3 operator*(Vec3 v, float s) { return {v.x * s, v.y * s, v.z * s}; }
inline Vec3 operator*(float s, Vec3 v) { return v * s; }

inline float dot(Vec3 a, Vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 cross(Vec3 a, Vec3 b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x};
}

inline float length(Vec3 v) { return std::sqrt(dot(v, v)); }

inline Vec3 normalize(Vec3 v) {
    float n = length(v);
    if (n < 1e-8f) return Vec3::zero();
    return v * (1.0f / n);
}

// Unit quaternion (Hamilton): w + xi + yj + zk, body -> Earth (ENU) rotation
struct Quat {
    float w = 1.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

inline Quat quatMul(Quat a, Quat b) {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

inline Quat quatConj(Quat q) { return {q.w, -q.x, -q.y, -q.z}; }

inline Quat quatScale(Quat q, float s) { return {q.w * s, q.x * s, q.y * s, q.z * s}; }

inline float quatNorm(Quat q) {
    return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

inline Quat quatNormalize(Quat q) {
    float n = quatNorm(q);
    if (n < 1e-8f) return Quat{};
    return quatScale(q, 1.0f / n);
}

// Rotate body-frame vector to Earth ENU using q (body -> Earth)
inline Vec3 rotateBodyToEarth(Quat q, Vec3 v) {
    q = quatNormalize(q);
    Vec3 qv{q.x, q.y, q.z};
    Vec3 t = cross(qv, v) * 2.0f;
    return v + t * q.w + cross(qv, t);
}

// Rotate Earth ENU vector into the body frame using q (body -> Earth)
inline Vec3 rotateEarthToBody(Quat q, Vec3 v) {
    return rotateBodyToEarth(quatConj(quatNormalize(q)), v);
}

// Quaternion kinematics: dq/dt = 0.5 * q * (0, omega_body), omega in rad/s
inline Quat quatDerivative(Quat q, Vec3 omega) {
    Quat wq{0.0f, omega.x, omega.y, omega.z};
    return quatScale(quatMul(q, wq), 0.5f);
}

// Roll / pitch / yaw (rad), aerospace ZYX: yaw about Up, then pitch, then roll (body x)
inline void quatToEulerZYX(Quat q, float& roll, float& pitch, float& yaw) {
    q = quatNormalize(q);
    const float w = q.w, x = q.x, y = q.y, z = q.z;

    const float sinp = 2.0f * (w * y - z * x);
    pitch = std::asin(std::clamp(sinp, -1.0f, 1.0f));

    const float t0 = 2.0f * (w * x + y * z);
    const float t1 = 1.0f - 2.0f * (x * x + y * y);
    roll = std::atan2(t0, t1);

    const float t2 = 2.0f * (w * z + x * y);
    const float t3 = 1.0f - 2.0f * (y * y + z * z);
    yaw = std::atan2(t2, t3);
}
