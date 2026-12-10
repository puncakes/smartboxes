#pragma once

#include <cmath>
#include <cstdint>

namespace mech {

// ---------------------------------------------------------------------------
// Vec2 — minimal 2D vector, no external dependency.
// ---------------------------------------------------------------------------
struct Vec2 {
    double x = 0.0, y = 0.0;

    Vec2() = default;
    Vec2(double x_, double y_) : x(x_), y(y_) {}

    Vec2 operator-() const { return {-x, -y}; }
    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(double s) const { return {x * s, y * s}; }
    Vec2 operator/(double s) const { return {x / s, y / s}; }

    Vec2& operator+=(const Vec2& o) {
        x += o.x;
        y += o.y;
        return *this;
    }
    Vec2& operator-=(const Vec2& o) {
        x -= o.x;
        y -= o.y;
        return *this;
    }
    Vec2& operator*=(double s) {
        x *= s;
        y *= s;
        return *this;
    }

    double length() const { return std::sqrt(x * x + y * y); }
    double lengthSq() const { return x * x + y * y; }
    Vec2 normalized() const {
        const double l = length();
        return l > 0.0 ? Vec2{x / l, y / l} : Vec2{0, 0};
    }

    static double dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
    static double cross(const Vec2& a, const Vec2& b) { return a.x * b.y - a.y * b.x; }

    Vec2 rotated(double radians) const {
        const double c = std::cos(radians), s = std::sin(radians);
        return {x * c - y * s, x * s + y * c};
    }
    // World delta -> local space of a body at angle (i.e. rotate by -angle).
    Vec2 unrotated(double bodyAngle) const { return rotated(-bodyAngle); }
    double distanceTo(const Vec2& o) const { return (*this - o).length(); }
};

// ---------------------------------------------------------------------------
// Mat3 — 3x3 row-major, for 2D affine transforms.
// ---------------------------------------------------------------------------
struct Mat3 {
    double m[3][3] = {};

    Mat3() { identity(); }

    void identity() {
        m[0][0] = 1;
        m[0][1] = 0;
        m[0][2] = 0;
        m[1][0] = 0;
        m[1][1] = 1;
        m[1][2] = 0;
        m[2][0] = 0;
        m[2][1] = 0;
        m[2][2] = 1;
    }

    static Mat3 translation(double tx, double ty) {
        Mat3 r;
        r.m[0][2] = tx;
        r.m[1][2] = ty;
        return r;
    }
    static Mat3 rotation(double radians) {
        Mat3 r;
        const double c = std::cos(radians), s = std::sin(radians);
        r.m[0][0] = c;
        r.m[0][1] = -s;
        r.m[1][0] = s;
        r.m[1][1] = c;
        return r;
    }
    static Mat3 scale(double sx, double sy) {
        Mat3 r;
        r.m[0][0] = sx;
        r.m[1][1] = sy;
        return r;
    }

    Vec2 transformPoint(const Vec2& p) const {
        return {m[0][0] * p.x + m[0][1] * p.y + m[0][2], m[1][0] * p.x + m[1][1] * p.y + m[1][2]};
    }
    Vec2 transformVector(const Vec2& v) const { return {m[0][0] * v.x + m[0][1] * v.y, m[1][0] * v.x + m[1][1] * v.y}; }

    Mat3 operator*(const Mat3& o) const {
        Mat3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] + m[i][2] * o.m[2][j];
        return r;
    }
};

// ---------------------------------------------------------------------------
// Rng — Xorshift64, deterministic, minimal.
// ---------------------------------------------------------------------------
class Rng {
    uint64_t state_ = 0x9E3779B97F4A7C15ULL;

public:
    explicit Rng(uint64_t seed = 0x9E3779B97F4A7C15ULL) : state_(seed) {
        if (state_ == 0) state_ = 0x9E3779B97F4A7C15ULL;
    }
    uint64_t nextU64() {
        state_ ^= state_ << 13;
        state_ ^= state_ >> 7;
        state_ ^= state_ << 17;
        return state_;
    }
    double nextDouble() {  // [0, 1)
        return (nextU64() >> 11) * (1.0 / 9007199254740992.0);  // 2^53
    }
    double nextDouble(double mn, double mx) { return mn + nextDouble() * (mx - mn); }
    int nextInt(int mn, int mx) {  // [mn, mx)
        return mn + static_cast<int>(nextDouble() * (mx - mn));
    }
    void seed(uint64_t s) { state_ = s ? s : 0x9E3779B97F4A7C15ULL; }
};

// Per thread: training sessions run on their own threads (each seeds its own);
// the main thread keeps the default seed, so headless runs stay deterministic.
extern thread_local Rng rng;

// ---------------------------------------------------------------------------
// Free helpers
// ---------------------------------------------------------------------------
inline double clamp(double v, double mn, double mx) {
    return v < mn ? mn : (v > mx ? mx : v);
}

// Numerically stable tanh (avoids exp overflow for large |x|).
inline double tanh_fast(double x) {
    if (x > 15.0) return 1.0;
    if (x < -15.0) return -1.0;
    const double e = std::exp(-2.0 * x);
    return 2.0 / (1.0 + e) - 1.0;
}

// 4x4 column-major, for OpenGL MVP.
struct Mat4 {
    double m[4][4] = {};
    Mat4() {
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) m[i][j] = (i == j) ? 1.0 : 0.0;
    }
    double* ptr() { return &m[0][0]; }
    const double* ptr() const { return &m[0][0]; }
};

inline Mat4 ortho(double left, double right, double bottom, double top, double nearZ, double farZ) {
    Mat4 r;
    r.m[0][0] = 2.0 / (right - left);
    r.m[1][1] = 2.0 / (top - bottom);
    r.m[2][2] = -2.0 / (farZ - nearZ);
    r.m[3][0] = -(right + left) / (right - left);
    r.m[3][1] = -(top + bottom) / (top - bottom);
    r.m[3][2] = -(farZ + nearZ) / (farZ - nearZ);
    return r;
}

}  // namespace mech
