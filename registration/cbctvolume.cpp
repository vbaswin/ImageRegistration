#include "cbctvolume.h"

#include <vtkDataArray.h>
#include <vtkMatrix3x3.h>
#include <vtkPointData.h>
#include <vtkSetGet.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

#include "volumeops.h"

namespace ImageRegistration {

template <typename T>
struct CbctTyped {
    static const T* data(const CbctVolume& v) { return static_cast<const T*>(v.m_scalars); }

    static void minMax(const CbctVolume& v, double& mn, double& mx) {
        const T* d = data(v);
        const long long nxy = static_cast<long long>(v.m_dims[0]) * v.m_dims[1];
        const int nz = v.m_dims[2];
        double gmn = std::numeric_limits<double>::infinity(), gmx = -gmn;
#pragma omp parallel
        {
            double lmn = std::numeric_limits<double>::infinity(), lmx = -lmn;
#pragma omp for schedule(static)
            for (int k = 0; k < nz; ++k) {
                const T* s = d + k * nxy;
                for (long long i = 0; i < nxy; ++i) {
                    const double x = static_cast<double>(s[i]);
                    lmn = x < lmn ? x : lmn;
                    lmx = x > lmx ? x : lmx;
                }
            }
#pragma omp critical
            {
                gmn = std::min(gmn, lmn);
                gmx = std::max(gmx, lmx);
            }
        }
        mn = gmn;
        mx = gmx;
    }

    static long long countEqual(const CbctVolume& v, double value) {
        const T* d = data(v);
        const long long nxy = static_cast<long long>(v.m_dims[0]) * v.m_dims[1];
        const int nz = v.m_dims[2];
        long long total = 0;
#pragma omp parallel for schedule(static) reduction(+ : total)
        for (int k = 0; k < nz; ++k) {
            const T* s = d + k * nxy;
            long long c = 0;
            for (long long i = 0; i < nxy; ++i) {
                c += static_cast<double>(s[i]) == value;
            }
            total += c;
        }
        return total;
    }

    // Histogram of raw values on every second voxel per axis, padding excluded.
    // Also counts, on the same voxels, those exactly at the volume minimum and
    // those just above it (up to +100), which tells padding from clamped air.
    static void histogram(const CbctVolume& v, double lo, double binW, int nb, std::vector<long long>& h,
                          long long& exactMin, long long& nearMin) {
        const T* d = data(v);
        const int nx = v.m_dims[0], ny = v.m_dims[1], nz = v.m_dims[2];
        const long long nxy = static_cast<long long>(nx) * ny;
        h.assign(static_cast<size_t>(nb), 0);
        exactMin = 0;
        nearMin = 0;
        const int nzs = (nz + 1) / 2;
#pragma omp parallel
        {
            std::vector<long long> loc(static_cast<size_t>(nb), 0);
            long long ex = 0, nr = 0;
#pragma omp for schedule(static)
            for (int ks = 0; ks < nzs; ++ks) {
                const int k = 2 * ks;
                for (int j = 0; j < ny; j += 2) {
                    const T* s = d + k * nxy + static_cast<long long>(j) * nx;
                    for (int i = 0; i < nx; i += 2) {
                        const double x = static_cast<double>(s[i]);
                        if (x == v.m_rawMin) {
                            ++ex;
                        } else if (x <= v.m_rawMin + 100.0) {
                            ++nr;
                        }
                        if (v.m_hasPadding && x == v.m_paddingRaw) {
                            continue;
                        }
                        int b = static_cast<int>((x - lo) / binW);
                        b = b < 0 ? 0 : (b >= nb ? nb - 1 : b);
                        ++loc[static_cast<size_t>(b)];
                    }
                }
            }
#pragma omp critical
            {
                for (int b = 0; b < nb; ++b) {
                    h[static_cast<size_t>(b)] += loc[static_cast<size_t>(b)];
                }
                exactMin += ex;
                nearMin += nr;
            }
        }
    }

    static bool padding(const CbctVolume& v, long long idx) {
        return v.m_hasPadding && static_cast<double>(data(v)[idx]) == v.m_paddingRaw;
    }

    static void row(const CbctVolume& v, int j, int k, int i0, int i1, float* out) {
        const T* s = data(v) + static_cast<long long>(k) * v.m_dims[0] * v.m_dims[1] +
                     static_cast<long long>(j) * v.m_dims[0];
        for (int i = i0; i <= i1; ++i) {
            out[i - i0] = static_cast<float>(static_cast<double>(s[i]) + v.m_valueOffset);
        }
    }

};

#define CBCT_DISPATCH(call)                  \
    switch (m_type) {                        \
        vtkTemplateMacro(CbctTyped<VTK_TT>::call); \
        default:                             \
            break;                           \
    }

double CbctVolume::maxSpacing() const {
    return std::max(m_spacing[0], std::max(m_spacing[1], m_spacing[2]));
}

bool CbctVolume::init(vtkImageData* image, const double i2l16[16], std::string* error) {
    auto fail = [error](const std::string& text) {
        if (error) {
            *error = text;
        }
        return false;
    };
    if (image == nullptr || image->GetPointData() == nullptr || image->GetPointData()->GetScalars() == nullptr) {
        return fail("The volume has no scalars.");
    }
    if (image->GetNumberOfScalarComponents() != 1) {
        return fail("The volume must have one scalar component.");
    }
    m_image = image;
    image->GetDimensions(m_dims);
    if (m_dims[0] < 8 || m_dims[1] < 8 || m_dims[2] < 8) {
        return fail("The volume is too small (fewer than 8 voxels along an axis).");
    }
    m_scalars = image->GetScalarPointer();
    m_type = image->GetScalarType();

    // Geometry.
    m_i2l = rm::affineFrom16(i2l16);
    double sp[3];
    image->GetSpacing(sp);
    for (int a = 0; a < 3; ++a) {
        m_spacing[a] = rm::norm(m_i2l.A.col(a));
        if (!(m_spacing[a] > 1e-4) || !std::isfinite(m_spacing[a])) {
            return fail("The index-to-patient matrix is degenerate.");
        }
        if (std::fabs(m_spacing[a] - std::fabs(sp[a])) > 0.01 * std::fabs(sp[a]) + 1e-4) {
            return fail("The index-to-patient matrix does not match the voxel spacing.");
        }
    }
    for (int a = 0; a < 3; ++a) {
        for (int b = a + 1; b < 3; ++b) {
            const double c = rm::dot(m_i2l.A.col(a), m_i2l.A.col(b)) / (m_spacing[a] * m_spacing[b]);
            if (std::fabs(c) > 2e-3) {
                return fail("The volume axes are not orthogonal (gantry tilt must be rectified first).");
            }
        }
    }
    m_l2i = rm::inverse(m_i2l);
    {
        double o[3];
        image->GetOrigin(o);
        rm::M3 dir;
        if (vtkMatrix3x3* dm = image->GetDirectionMatrix()) {
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    dir(r, c) = dm->GetElement(r, c);
                }
            }
        }
        rm::M3 s;
        s.m[0] = sp[0];
        s.m[4] = sp[1];
        s.m[8] = sp[2];
        m_i2d = {dir * s, rm::V3(o[0], o[1], o[2])};
    }

    // Intensities: range and padding (an exact value repeated far more often
    // than noise allows, sitting at the bottom of the range).
    CBCT_DISPATCH(minMax(*this, m_rawMin, m_rawMax));
    if (!(m_rawMax - m_rawMin > 100.0)) {
        return fail("The volume's intensity range is too small to be CT.");
    }
    const long long total = static_cast<long long>(m_dims[0]) * m_dims[1] * m_dims[2];
    long long atMin = 0;
    switch (m_type) {
        vtkTemplateMacro(atMin = CbctTyped<VTK_TT>::countEqual(*this, m_rawMin));
        default:
            break;
    }
    m_hasPadding = false;
    m_paddingRaw = m_rawMin;

    const double binW = 10.0;
    const double lo = m_rawMin;
    const int nb = std::clamp(static_cast<int>((m_rawMax - m_rawMin) / binW) + 1, 2, 200000);
    std::vector<long long> hist;
    long long exactMin = 0, nearMin = 0;
    CBCT_DISPATCH(histogram(*this, lo, binW, nb, hist, exactMin, nearMin));
    // Padding (no data): the minimum repeated far more often than noise allows
    // AND standing apart from the data, with almost nothing within 100 units
    // above it. Air clamped to the minimum has noisy air right above it and is
    // data, not padding.
    m_hasPadding = static_cast<double>(atMin) > 0.002 * static_cast<double>(total) &&
                   static_cast<double>(nearMin) < 0.01 * static_cast<double>(exactMin);
    if (m_hasPadding) {
        hist[0] = std::max<long long>(0, hist[0] - exactMin);  // bin 0 starts at the minimum
    }
    long long sampled = 0;
    for (long long c : hist) {
        sampled += c;
    }
    if (sampled < 1000) {
        return fail("The volume holds almost no data outside the padding.");
    }
    // The AI and the crown surface read the values exactly as stored (the
    // reader applies the DICOM rescale), as DentalSegmentator's own pipeline
    // does: no shift, no HU mapping, nothing scanner-specific. Everything
    // below the model's clip floor (air, a mask's fill, padding) looks the
    // same to it, and the crown surface level is measured on each scan.
    std::ostringstream note;
    note << "values as stored, " << std::fixed << std::setprecision(0) << m_rawMin << " to " << m_rawMax;
    m_valueOffset = 0.0;

    // Histogram peaks of the data (padding excluded), lowest first. They only
    // propose value offsets for the AI-driven retry; the AI's result decides.
    {
        std::vector<double> smooth(static_cast<size_t>(nb), 0.0);
        for (int b = 0; b < nb; ++b) {
            double sum = 0.0;
            int c = 0;
            for (int d = -2; d <= 2; ++d) {
                if (b + d >= 0 && b + d < nb) {
                    sum += static_cast<double>(hist[static_cast<size_t>(b + d)]);
                    ++c;
                }
            }
            smooth[static_cast<size_t>(b)] = sum / c;
        }
        m_peaks.clear();
        for (int b = 0; b < nb; ++b) {
            const double v = smooth[static_cast<size_t>(b)];
            const double left = b > 0 ? smooth[static_cast<size_t>(b - 1)] : -1.0;
            const double right = b + 1 < nb ? smooth[static_cast<size_t>(b + 1)] : -1.0;
            if (v > left && v >= right && v >= 0.005 * static_cast<double>(sampled)) {
                m_peaks.push_back(lo + (b + 0.5) * binW);
            }
        }
    }

    std::ostringstream s;
    s << std::fixed << std::setprecision(3) << m_dims[0] << " x " << m_dims[1] << " x " << m_dims[2]
      << " voxels of " << m_spacing[0] << " x " << m_spacing[1] << " x " << m_spacing[2] << " mm; "
      << std::setprecision(0) << note.str();
    if (m_hasPadding) {
        m_paddingShare = static_cast<double>(atMin) / static_cast<double>(total);
        s << "; padding " << m_paddingRaw << " (" << std::setprecision(1)
          << 100.0 * static_cast<double>(atMin) / static_cast<double>(total) << "%)";
    }
    m_summary = s.str();
    return true;
}

void CbctVolume::validAt(const rm::V3* p, size_t n, double marginMm, uint8_t* out) const {
    const long long count = static_cast<long long>(n);
#pragma omp parallel for schedule(static)
    for (long long q = 0; q < count; ++q) {
        const rm::V3 f = m_l2i.apply(p[q]);
        bool ok = true;
        long long c[3];
        int m[3];
        for (int a = 0; a < 3 && ok; ++a) {
            const double ma = marginMm / m_spacing[a];
            ok = f[a] >= ma && f[a] <= m_dims[a] - 1 - ma;
            c[a] = static_cast<long long>(std::lround(f[a]));
            m[a] = static_cast<int>(std::ceil(ma));
        }
        if (ok && m_hasPadding) {
            auto pad = [&](long long i, long long j, long long k) {
                i = std::clamp<long long>(i, 0, m_dims[0] - 1);
                j = std::clamp<long long>(j, 0, m_dims[1] - 1);
                k = std::clamp<long long>(k, 0, m_dims[2] - 1);
                return paddingAt(static_cast<int>(i), static_cast<int>(j), static_cast<int>(k));
            };
            ok = !pad(c[0], c[1], c[2]) && !pad(c[0] - m[0], c[1], c[2]) && !pad(c[0] + m[0], c[1], c[2]) &&
                 !pad(c[0], c[1] - m[1], c[2]) && !pad(c[0], c[1] + m[1], c[2]) &&
                 !pad(c[0], c[1], c[2] - m[2]) && !pad(c[0], c[1], c[2] + m[2]);
        }
        out[q] = ok ? 1 : 0;
    }
}

void CbctVolume::readRow(int j, int k, int i0, int i1, float* out) const {
    CBCT_DISPATCH(row(*this, j, k, i0, i1, out));
}

bool CbctVolume::paddingAt(int i, int j, int k) const {
    if (!m_hasPadding) {
        return false;
    }
    const long long idx = (static_cast<long long>(k) * m_dims[1] + j) * m_dims[0] + i;
    bool r = false;
    switch (m_type) {
        vtkTemplateMacro(r = CbctTyped<VTK_TT>::padding(*this, idx));
        default:
            break;
    }
    return r;
}

}  // namespace ImageRegistration
