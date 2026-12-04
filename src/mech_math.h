#pragma once

#include <cmath>
#include <array>
#include <algorithm>
#include <cstdint>

namespace mech {

// Lightweight 2D vector - no external math library dependency
struct Vec2 {
    double x = 0.0, y = 0.0;

    Vec2() = default;
    Vec2(double x_, double y_) : x(x_), y(y_) {}

    Vec2 operator-() const { return Vec2(-x, -y); }
    Vec2 operator+(const Vec2& o) const { return Vec2(x + o.x, y + o.y); }
    Vec2 operator-(const Vec2& o) const { return Vec2(x - o.x, y - o.y); }
    Vec2 operator*(double s) const { return Vec2(x * s, y * s); }
    Vec2 operator/(double s) const { return Vec2(x / s, y / s); }

    Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
    Vec2& operator-=(const Vec2& o) { x -= o.x; y -= o.y; return *this; }
    Vec2& operator*=(double s) { x *= s; y *= s; return *this; }

    double length() const { return std::sqrt(x*x + y*y); }
    double lengthSq() const { return x*x + y*y; }
    Vec2 normalized() const { double l = length(); return l > 0.0 ? Vec2(x/l, y/l) : Vec2(0,0); }

    static double dot(const Vec2& a, const Vec2& b) { return a.x*b.x + a.y*b.y; }
    static double cross(const Vec2& a, const Vec2& b) { return a.x*b.y - a.y*b.x; }
};

// 3x3 row-major matrix (for 2D transforms)
struct Mat3 {
    double m[3][3];

    Mat3() { identity(); }

    void identity() {
        m[0][0]=1; m[0][1]=0; m[0][2]=0;
        m[1][0]=0; m[1][1]=1; m[1][2]=0;
        m[2][0]=0; m[2][1]=0; m[2][2]=1;
    }

    static Mat3 translation(double tx, double ty) {
        Mat3 r; r.identity();
        r.m[0][2] = tx; r.m[1][2] = ty;
        return r;
    }

    static Mat3 rotation(double radians) {
        Mat3 r; r.identity();
        double c = std::cos(radians), s = std::sin(radians);
        r.m[0][0] = c; r.m[0][1] = -s;
        r.m[1][0] = s; r.m[1][1] = c;
        return r;
    }

    static Mat3 scale(double sx, double sy) {
        Mat3 r; r.identity();
        r.m[0][0] = sx; r.m[1][1] = sy;
        return r;
    }

    Vec2 transformPoint(const Vec2& p) const {
        return Vec2(
            m[0][0]*p.x + m[0][1]*p.y + m[0][2],
            m[1][0]*p.x + m[1][1]*p.y + m[1][2]
        );
    }

    Vec2 transformVector(const Vec2& v) const {
        return Vec2(
            m[0][0]*v.x + m[0][1]*v.y,
            m[1][0]*v.x + m[1][1]*v.y
        );
    }

    Mat3 operator*(const Mat3& o) const {
        Mat3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                r.m[i][j] = m[i][0]*o.m[0][j] + m[i][1]*o.m[1][j] + m[i][2]*o.m[2][j];
        return r;
    }
};

// Simple pseudo-random number generator (minimal, deterministic)
// Xorshift64
class Rng {
    uint64_t state = 0x9E3779B97F4A7C15ULL;
public:
    explicit Rng(uint64_t seed = 0x9E3779B97F4A7C15ULL) : state(seed) {
        if (state == 0) state = 0x9E3779B97F4A7C15ULL;
    }

    uint64_t nextU64() {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        return state;
    }

    // random double in [0, 1)
    double nextDouble() {
        return (nextU64() >> 11) * (1.0 / 9007199254740992.0); // 2^53
    }

    // random double in [min, max]
    double nextDouble(double min, double max) {
        return min + nextDouble() * (max - min);
    }

    int nextInt(int min, int max) { // [min, max)
        return min + (int)(nextDouble() * (max - min));
    }

    void seed(uint64_t s) { state = s; }
};

// Global RNG instance
extern Rng rng;

// Clamp value to [min, max]
inline double clamp(double v, double mn, double mx) {
    return v < mn ? mn : (v > mx ? mx : v);
}

// Numerically stable tanh: avoids exp() overflow for large |x|
inline double tanh_fast(double x) {
    if (x > 15.0) return 1.0;
    if (x < -15.0) return -1.0;
    double e = std::exp(-2.0 * x);
    return 2.0 / (1.0 + e) - 1.0;
}

// 4x4 column-major matrix (for OpenGL MVP)
struct Mat4 {
    double m[4][4];
    Mat4() {
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                m[i][j] = (i == j) ? 1.0 : 0.0;
    }
    double* ptr() { return &m[0][0]; }
    const double* ptr() const { return &m[0][0]; }
};

static Mat4 ortho(double left, double right, double bottom, double top,
                  double nearZ, double farZ) {
    Mat4 m;
    m.m[0][0] = 2.0 / (right - left);
    m.m[1][1] = 2.0 / (top - bottom);
    m.m[2][2] = -2.0 / (farZ - nearZ);
    m.m[3][0] = -(right + left) / (right - left);
    m.m[3][1] = -(top + bottom) / (top - bottom);
    m.m[3][2] = -(farZ + nearZ) / (farZ - nearZ);
    return m;
}

} // namespace mech
