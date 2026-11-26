#include "volumeops.h"

#include <algorithm>
#include <cmath>

namespace ImageRegistration {
namespace vol {
namespace {

constexpr float kFar = 1e30f;

// 1-D squared distance transform of sampled function f (Felzenszwalb &
// Huttenlocher), sample spacing h. d[q] = min_p (h (q - p))^2 + f[p].
void dt1d(const float* f, int n, double h, float* d, int* v, double* z) {
    const double h2 = h * h;
    int k = 0;
    // Skip leading "infinite" samples so the envelope starts on a real one.
    int first = 0;
    while (first < n && f[first] >= kFar) {
        ++first;
    }
    if (first == n) {
        for (int q = 0; q < n; ++q) {
            d[q] = kFar;
        }
        return;
    }
    v[0] = first;
    z[0] = -1e300;
    z[1] = 1e300;
    for (int q = first + 1; q < n; ++q) {
        if (f[q] >= kFar) {
            continue;
        }
        double s;
        for (;;) {
            const int p = v[k];
            s = ((f[q] + h2 * q * q) - (f[p] + h2 * static_cast<double>(p) * p)) / (2.0 * h2 * (q - p));
            if (s <= z[k] && k > 0) {
                --k;
                continue;
            }
            break;
        }
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = 1e300;
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[k + 1] < q) {
            ++k;
        }
        const int p = v[k];
        const double dq = h * (q - p);
        d[q] = static_cast<float>(dq * dq + f[p]);
    }
}

}  // namespace

void distanceSquared(const std::vector<uint8_t>& feature, const int n[3], const double sp[3],
                     std::vector<float>& out) {
    const long long nx = n[0], ny = n[1], nz = n[2];
    const long long total = nx * ny * nz;
    out.assign(static_cast<size_t>(total), kFar);
    for (long long i = 0; i < total; ++i) {
        if (feature[static_cast<size_t>(i)] != 0) {
            out[static_cast<size_t>(i)] = 0.0f;
        }
    }
    const int maxN = static_cast<int>(std::max(nx, std::max(ny, nz)));
    for (int axis = 0; axis < 3; ++axis) {
        const long long len = n[axis];
        const long long stride = axis == 0 ? 1 : (axis == 1 ? nx : nx * ny);
        const long long lines = total / len;
#pragma omp parallel
        {
            std::vector<float> f(static_cast<size_t>(maxN)), d(static_cast<size_t>(maxN));
            std::vector<int> v(static_cast<size_t>(maxN) + 1);
            std::vector<double> z(static_cast<size_t>(maxN) + 2);
#pragma omp for schedule(static)
            for (long long l = 0; l < lines; ++l) {
                long long base;
                if (axis == 0) {
                    base = l * nx;
                } else if (axis == 1) {
                    base = (l / nx) * nx * ny + (l % nx);
                } else {
                    base = l;
                }
                for (long long q = 0; q < len; ++q) {
                    f[static_cast<size_t>(q)] = out[static_cast<size_t>(base + q * stride)];
                }
                dt1d(f.data(), static_cast<int>(len), sp[axis], d.data(), v.data(), z.data());
                for (long long q = 0; q < len; ++q) {
                    out[static_cast<size_t>(base + q * stride)] = d[static_cast<size_t>(q)];
                }
            }
        }
    }
}

int components6(const std::vector<uint8_t>& mask, const int n[3], std::vector<int32_t>& labels,
                std::vector<int64_t>& sizes) {
    const long long nx = n[0], ny = n[1], nz = n[2];
    const long long total = nx * ny * nz;
    labels.assign(static_cast<size_t>(total), 0);
    sizes.assign(1, 0);
    std::vector<long long> stack;
    int next = 0;
    for (long long s = 0; s < total; ++s) {
        if (mask[static_cast<size_t>(s)] == 0 || labels[static_cast<size_t>(s)] != 0) {
            continue;
        }
        ++next;
        int64_t count = 0;
        stack.clear();
        stack.push_back(s);
        labels[static_cast<size_t>(s)] = next;
        while (!stack.empty()) {
            const long long c = stack.back();
            stack.pop_back();
            ++count;
            const long long x = c % nx, y = (c / nx) % ny, z = c / (nx * ny);
            const long long nb[6] = {x > 0 ? c - 1 : -1,           x + 1 < nx ? c + 1 : -1,
                                     y > 0 ? c - nx : -1,          y + 1 < ny ? c + nx : -1,
                                     z > 0 ? c - nx * ny : -1,     z + 1 < nz ? c + nx * ny : -1};
            for (const long long t : nb) {
                if (t >= 0 && mask[static_cast<size_t>(t)] != 0 && labels[static_cast<size_t>(t)] == 0) {
                    labels[static_cast<size_t>(t)] = next;
                    stack.push_back(t);
                }
            }
        }
        sizes.push_back(count);
    }
    return next;
}

void dilateBox(std::vector<uint8_t>& v, const int n[3], const int r[3]) {
    const long long nx = n[0], ny = n[1], nz = n[2];
    const long long total = nx * ny * nz;
    for (int axis = 0; axis < 3; ++axis) {
        if (r[axis] <= 0) {
            continue;
        }
        const long long len = n[axis];
        const long long stride = axis == 0 ? 1 : (axis == 1 ? nx : nx * ny);
        const long long lines = total / len;
        const int rad = r[axis];
#pragma omp parallel
        {
            std::vector<uint8_t> line(static_cast<size_t>(len));
#pragma omp for schedule(static)
            for (long long l = 0; l < lines; ++l) {
                long long base;
                if (axis == 0) {
                    base = l * nx;
                } else if (axis == 1) {
                    base = (l / nx) * nx * ny + (l % nx);
                } else {
                    base = l;
                }
                for (long long q = 0; q < len; ++q) {
                    line[static_cast<size_t>(q)] = v[static_cast<size_t>(base + q * stride)];
                }
                // Running count of set samples in the window [q - rad, q + rad].
                long long count = 0;
                for (long long q = 0; q < std::min<long long>(rad, len); ++q) {
                    count += line[static_cast<size_t>(q)] != 0;
                }
                for (long long q = 0; q < len; ++q) {
                    const long long add = q + rad;
                    const long long drop = q - rad - 1;
                    if (add < len) {
                        count += line[static_cast<size_t>(add)] != 0;
                    }
                    if (drop >= 0) {
                        count -= line[static_cast<size_t>(drop)] != 0;
                    }
                    v[static_cast<size_t>(base + q * stride)] = count > 0 ? 1 : 0;
                }
            }
        }
    }
}

}  // namespace vol
}  // namespace ImageRegistration
