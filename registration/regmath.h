#pragma once

// Small, dependency-free maths for the registration module (no Qt, no Eigen):
// 3-vectors, 3x3 matrices, affine maps, rotations, a 6x6 solver and helpers
// whose results never depend on the number of threads.
//
// Hot loops elsewhere use plain doubles; these types are for the glue code.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace ImageRegistration {
namespace rm {

constexpr double kPi = 3.14159265358979323846;
inline double deg2rad(double d) { return d * kPi / 180.0; }
inline double rad2deg(double r) { return r * 180.0 / kPi; }

struct V3 {
    double x = 0.0, y = 0.0, z = 0.0;
    V3() = default;
    V3(double a, double b, double c) : x(a), y(b), z(c) {}
    double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
    double& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
};

inline V3 operator+(const V3& a, const V3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(const V3& a, const V3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator-(const V3& a) { return {-a.x, -a.y, -a.z}; }
inline V3 operator*(double s, const V3& a) { return {s * a.x, s * a.y, s * a.z}; }
inline V3 operator*(const V3& a, double s) { return {s * a.x, s * a.y, s * a.z}; }
inline double dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(const V3& a, const V3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double norm(const V3& a) { return std::sqrt(dot(a, a)); }
inline V3 normalized(const V3& a) {
    const double n = norm(a);
    return n > 1e-300 ? (1.0 / n) * a : V3();
}

// Row-major 3x3 matrix.
struct M3 {
    double m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double operator()(int r, int c) const { return m[3 * r + c]; }
    double& operator()(int r, int c) { return m[3 * r + c]; }
    V3 col(int c) const { return {m[c], m[3 + c], m[6 + c]}; }
    V3 row(int r) const { return {m[3 * r], m[3 * r + 1], m[3 * r + 2]}; }
    static M3 fromCols(const V3& a, const V3& b, const V3& c) {
        M3 r;
        r.m[0] = a.x; r.m[1] = b.x; r.m[2] = c.x;
        r.m[3] = a.y; r.m[4] = b.y; r.m[5] = c.y;
        r.m[6] = a.z; r.m[7] = b.z; r.m[8] = c.z;
        return r;
    }
};

inline M3 operator*(const M3& a, const M3& b) {
    M3 r;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            r.m[3 * i + j] = a.m[3 * i] * b.m[j] + a.m[3 * i + 1] * b.m[3 + j] + a.m[3 * i + 2] * b.m[6 + j];
        }
    }
    return r;
}
inline V3 operator*(const M3& a, const V3& v) {
    return {a.m[0] * v.x + a.m[1] * v.y + a.m[2] * v.z, a.m[3] * v.x + a.m[4] * v.y + a.m[5] * v.z,
            a.m[6] * v.x + a.m[7] * v.y + a.m[8] * v.z};
}
inline M3 transpose(const M3& a) {
    M3 r;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            r.m[3 * i + j] = a.m[3 * j + i];
        }
    }
    return r;
}
inline double det(const M3& a) {
    return a.m[0] * (a.m[4] * a.m[8] - a.m[5] * a.m[7]) - a.m[1] * (a.m[3] * a.m[8] - a.m[5] * a.m[6]) +
           a.m[2] * (a.m[3] * a.m[7] - a.m[4] * a.m[6]);
}
inline M3 inverse(const M3& a) {
    const double d = det(a);
    const double s = std::fabs(d) > 1e-300 ? 1.0 / d : 0.0;
    M3 r;
    r.m[0] = (a.m[4] * a.m[8] - a.m[5] * a.m[7]) * s;
    r.m[1] = (a.m[2] * a.m[7] - a.m[1] * a.m[8]) * s;
    r.m[2] = (a.m[1] * a.m[5] - a.m[2] * a.m[4]) * s;
    r.m[3] = (a.m[5] * a.m[6] - a.m[3] * a.m[8]) * s;
    r.m[4] = (a.m[0] * a.m[8] - a.m[2] * a.m[6]) * s;
    r.m[5] = (a.m[2] * a.m[3] - a.m[0] * a.m[5]) * s;
    r.m[6] = (a.m[3] * a.m[7] - a.m[4] * a.m[6]) * s;
    r.m[7] = (a.m[1] * a.m[6] - a.m[0] * a.m[7]) * s;
    r.m[8] = (a.m[0] * a.m[4] - a.m[1] * a.m[3]) * s;
    return r;
}

// Rotation by `deg` about coordinate axis 0 (x), 1 (y) or 2 (z).
inline M3 rotAxis(int axis, double deg) {
    const double c = std::cos(deg2rad(deg)), s = std::sin(deg2rad(deg));
    M3 r;
    if (axis == 0) {
        r.m[4] = c; r.m[5] = -s; r.m[7] = s; r.m[8] = c;
    } else if (axis == 1) {
        r.m[0] = c; r.m[2] = s; r.m[6] = -s; r.m[8] = c;
    } else {
        r.m[0] = c; r.m[1] = -s; r.m[3] = s; r.m[4] = c;
    }
    return r;
}

// Rz(yaw) * Ry(pitch) * Rx(roll): the prototype's rot(roll, pitch, yaw).
inline M3 eulerZYX(double yawDeg, double pitchDeg, double rollDeg) {
    return rotAxis(2, yawDeg) * rotAxis(1, pitchDeg) * rotAxis(0, rollDeg);
}

// Rotation vector (axis * angle in radians) to matrix.
inline M3 rodrigues(const V3& w) {
    const double ang = norm(w);
    if (ang < 1e-12) {
        return M3();
    }
    const V3 k = (1.0 / ang) * w;
    const double c = std::cos(ang), s = std::sin(ang), t = 1.0 - c;
    M3 r;
    r.m[0] = c + k.x * k.x * t;       r.m[1] = k.x * k.y * t - k.z * s; r.m[2] = k.x * k.z * t + k.y * s;
    r.m[3] = k.y * k.x * t + k.z * s; r.m[4] = c + k.y * k.y * t;       r.m[5] = k.y * k.z * t - k.x * s;
    r.m[6] = k.z * k.x * t - k.y * s; r.m[7] = k.z * k.y * t + k.x * s; r.m[8] = c + k.z * k.z * t;
    return r;
}

// Angle of the relative rotation a^T b, degrees.
inline double rotationAngleDeg(const M3& a, const M3& b) {
    const M3 r = transpose(a) * b;
    const double c = std::clamp((r.m[0] + r.m[4] + r.m[8] - 1.0) * 0.5, -1.0, 1.0);
    return rad2deg(std::acos(c));
}

// Nearest proper rotation by Gram-Schmidt on the columns (x, then y, z = x * y).
inline M3 orthonormalized(const M3& a) {
    const V3 x = normalized(a.col(0));
    V3 y = a.col(1) - dot(a.col(1), x) * x;
    y = normalized(y);
    const V3 z = cross(x, y);
    return M3::fromCols(x, y, z);
}

// p -> A p + b.
struct Affine {
    M3 A;
    V3 b;
    V3 apply(const V3& p) const { return A * p + b; }
};
inline Affine compose(const Affine& outer, const Affine& inner) {
    return {outer.A * inner.A, outer.A * inner.b + outer.b};
}
inline Affine inverse(const Affine& t) {
    const M3 ai = inverse(t.A);
    return {ai, -(ai * t.b)};
}
// Row-major 4x4 (VTK order).
inline Affine affineFrom16(const double e[16]) {
    Affine t;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            t.A(r, c) = e[4 * r + c];
        }
    }
    t.b = {e[3], e[7], e[11]};
    return t;
}
inline void affineTo16(const Affine& t, double e[16]) {
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            e[4 * r + c] = t.A(r, c);
        }
        e[4 * r + 3] = t.b[r];
    }
    e[12] = e[13] = e[14] = 0.0;
    e[15] = 1.0;
}

// Solves the 6x6 system A x = b by Gaussian elimination with partial
// pivoting. A and b are overwritten. False when singular.
inline bool solve6(double A[36], double b[6], double x[6]) {
    for (int col = 0; col < 6; ++col) {
        int piv = col;
        for (int r = col + 1; r < 6; ++r) {
            if (std::fabs(A[6 * r + col]) > std::fabs(A[6 * piv + col])) {
                piv = r;
            }
        }
        if (std::fabs(A[6 * piv + col]) < 1e-12) {
            return false;
        }
        if (piv != col) {
            for (int c = 0; c < 6; ++c) {
                std::swap(A[6 * piv + c], A[6 * col + c]);
            }
            std::swap(b[piv], b[col]);
        }
        for (int r = col + 1; r < 6; ++r) {
            const double f = A[6 * r + col] / A[6 * col + col];
            for (int c = col; c < 6; ++c) {
                A[6 * r + c] -= f * A[6 * col + c];
            }
            b[r] -= f * b[col];
        }
    }
    for (int r = 5; r >= 0; --r) {
        double s = b[r];
        for (int c = r + 1; c < 6; ++c) {
            s -= A[6 * r + c] * x[c];
        }
        x[r] = s / A[6 * r + r];
    }
    return true;
}

// Quantile by nth_element (lower of the two middle values for even counts,
// which is deterministic and enough for robust scales).
inline double quantileInPlace(std::vector<double>& v, double q) {
    if (v.empty()) {
        return 0.0;
    }
    const size_t k = static_cast<size_t>(std::clamp(q, 0.0, 1.0) * static_cast<double>(v.size() - 1) + 0.5);
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(k), v.end());
    return v[k];
}
inline double medianInPlace(std::vector<double>& v) { return quantileInPlace(v, 0.5); }

// Chunk size for order-fixed parallel sums: every chunk is summed in index
// order and the chunk sums are combined in chunk order, so the result is the
// same whatever the thread count.
constexpr int kSumChunk = 256;

// A rigid pose of the STL crowns: X = R (P - c) + q, where c is the crown
// centroid in the STL frame and q is where it lands in LPS.
struct Pose {
    M3 R;
    V3 q;
};

inline Affine poseToAffine(const Pose& p, const V3& c) { return {p.R, p.q - p.R * c}; }

}  // namespace rm
}  // namespace ImageRegistration
