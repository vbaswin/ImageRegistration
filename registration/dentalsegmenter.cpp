#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <bcrypt.h>
#include <dxgi1_2.h>
#include <intrin.h>
#endif

#include "dentalsegmenter.h"
#include "volumeops.h"

// The C++ API is bound to the onnxruntime.dll we load by full path, never to
// whatever DLL of that name the loader would find first (Windows 11 ships an
// older one in System32).
#define ORT_API_MANUAL_INIT
#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <map>
#include <sstream>
#include <thread>
#include <unordered_map>

#include "minijson.h"

namespace ImageRegistration {
namespace {

namespace fs = std::filesystem;

double nowSeconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

fs::path u8(const std::string& s) { return fs::u8path(s); }

bool readFile(const std::string& path, std::string& out) {
    std::ifstream f(u8(path), std::ios::binary);
    if (!f) {
        return false;
    }
    std::ostringstream ss;
    ss << f.rdbuf();
    out = ss.str();
    return true;
}

#ifdef _WIN32
std::wstring widen(const std::string& s) {
    if (s.empty()) {
        return {};
    }
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), nullptr, 0);
    std::wstring w(static_cast<size_t>(n), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), &w[0], n);
    return w;
}
std::string narrow(const std::wstring& w) {
    if (w.empty()) {
        return {};
    }
    const int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
    std::string s(static_cast<size_t>(n), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), static_cast<int>(w.size()), &s[0], n, nullptr, nullptr);
    return s;
}
std::string exeDirectory() {
    wchar_t buf[MAX_PATH * 4];
    const DWORD n = GetModuleFileNameW(nullptr, buf, static_cast<DWORD>(std::size(buf)));
    std::wstring p(buf, n);
    const size_t slash = p.find_last_of(L"\\/");
    return narrow(slash == std::wstring::npos ? p : p.substr(0, slash));
}
std::string fileVersion(const std::wstring& path) {
    DWORD handle = 0;
    const DWORD size = GetFileVersionInfoSizeW(path.c_str(), &handle);
    if (size == 0) {
        return "unknown";
    }
    std::vector<char> data(size);
    if (!GetFileVersionInfoW(path.c_str(), 0, size, data.data())) {
        return "unknown";
    }
    VS_FIXEDFILEINFO* info = nullptr;
    UINT len = 0;
    if (!VerQueryValueW(data.data(), L"\\", reinterpret_cast<LPVOID*>(&info), &len) || info == nullptr) {
        return "unknown";
    }
    std::ostringstream s;
    s << HIWORD(info->dwFileVersionMS) << '.' << LOWORD(info->dwFileVersionMS) << '.'
      << HIWORD(info->dwFileVersionLS) << '.' << LOWORD(info->dwFileVersionLS);
    return s.str();
}
std::string sha256File(const std::string& path) {
    std::ifstream f(u8(path), std::ios::binary);
    if (!f) {
        return {};
    }
    BCRYPT_ALG_HANDLE alg = nullptr;
    BCRYPT_HASH_HANDLE hash = nullptr;
    if (!BCRYPT_SUCCESS(BCryptOpenAlgorithmProvider(&alg, BCRYPT_SHA256_ALGORITHM, nullptr, 0))) {
        return {};
    }
    std::string hex;
    if (BCRYPT_SUCCESS(BCryptCreateHash(alg, &hash, nullptr, 0, nullptr, 0, 0))) {
        std::vector<char> buf(4 << 20);
        bool ok = true;
        while (f && ok) {
            f.read(buf.data(), static_cast<std::streamsize>(buf.size()));
            const std::streamsize got = f.gcount();
            if (got > 0) {
                ok = BCRYPT_SUCCESS(BCryptHashData(hash, reinterpret_cast<PUCHAR>(buf.data()),
                                                   static_cast<ULONG>(got), 0));
            }
        }
        UCHAR digest[32];
        if (ok && BCRYPT_SUCCESS(BCryptFinishHash(hash, digest, 32, 0))) {
            std::ostringstream s;
            for (UCHAR b : digest) {
                s << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(b);
            }
            hex = s.str();
        }
        BCryptDestroyHash(hash);
    }
    BCryptCloseAlgorithmProvider(alg, 0);
    return hex;
}
std::string cpuBrand() {
    int r[4] = {0, 0, 0, 0};
    char brand[49] = {};
    __cpuid(r, static_cast<int>(0x80000000));
    if (static_cast<unsigned>(r[0]) >= 0x80000004u) {
        for (int i = 0; i < 3; ++i) {
            __cpuid(r, static_cast<int>(0x80000002 + i));
            std::memcpy(brand + 16 * i, r, 16);
        }
    }
    std::string s(brand);
    s.erase(0, s.find_first_not_of(' '));
    return s.empty() ? "unknown CPU" : s;
}
int physicalCores() {
    DWORD len = 0;
    GetLogicalProcessorInformationEx(RelationProcessorCore, nullptr, &len);
    std::vector<char> buf(len);
    if (len == 0 || !GetLogicalProcessorInformationEx(
                        RelationProcessorCore,
                        reinterpret_cast<PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX>(buf.data()), &len)) {
        return std::max(1u, std::thread::hardware_concurrency());
    }
    int n = 0;
    for (DWORD off = 0; off < len;) {
        auto* p = reinterpret_cast<PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX>(buf.data() + off);
        if (p->Relationship == RelationProcessorCore) {
            ++n;
        }
        off += p->Size;
    }
    return std::max(1, n);
}

struct Adapter {
    int index = 0;
    std::string name;
    unsigned vendor = 0, device = 0;
    unsigned long long dedicated = 0;
    std::string driver;
};

// Hardware adapters in DXGI order (the order DirectML's device_id uses),
// software rasterisers left out, then sorted by dedicated memory.
std::vector<Adapter> listAdapters() {
    std::vector<Adapter> out;
    IDXGIFactory1* factory = nullptr;
    if (FAILED(CreateDXGIFactory1(__uuidof(IDXGIFactory1), reinterpret_cast<void**>(&factory))) || !factory) {
        return out;
    }
    for (UINT i = 0;; ++i) {
        IDXGIAdapter1* a = nullptr;
        if (factory->EnumAdapters1(i, &a) == DXGI_ERROR_NOT_FOUND || a == nullptr) {
            break;
        }
        DXGI_ADAPTER_DESC1 d{};
        if (SUCCEEDED(a->GetDesc1(&d)) && (d.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) == 0 &&
            !(d.VendorId == 0x1414 && d.DeviceId == 0x8c)) {
            Adapter ad;
            ad.index = static_cast<int>(i);
            ad.name = narrow(d.Description);
            ad.vendor = d.VendorId;
            ad.device = d.DeviceId;
            ad.dedicated = d.DedicatedVideoMemory;
            LARGE_INTEGER umd{};
            if (SUCCEEDED(a->CheckInterfaceSupport(__uuidof(IDXGIDevice), &umd))) {
                std::ostringstream s;
                s << HIWORD(umd.HighPart) << '.' << LOWORD(umd.HighPart) << '.' << HIWORD(umd.LowPart) << '.'
                  << LOWORD(umd.LowPart);
                ad.driver = s.str();
            } else {
                ad.driver = "unknown";
            }
            out.push_back(ad);
        }
        a->Release();
    }
    factory->Release();
    std::stable_sort(out.begin(), out.end(),
                     [](const Adapter& x, const Adapter& y) { return x.dedicated > y.dedicated; });
    return out;
}
#endif  // _WIN32

bool readInts(const json::Value* v, int* out, int n) {
    if (!v || v->type != json::Value::Type::Array || static_cast<int>(v->arr.size()) != n) {
        return false;
    }
    for (int i = 0; i < n; ++i) {
        if (v->arr[static_cast<size_t>(i)].type != json::Value::Type::Number) {
            return false;
        }
        out[i] = static_cast<int>(std::lround(v->arr[static_cast<size_t>(i)].num));
    }
    return true;
}
bool readDoubles(const json::Value* v, double* out, int n) {
    if (!v || v->type != json::Value::Type::Array || static_cast<int>(v->arr.size()) != n) {
        return false;
    }
    for (int i = 0; i < n; ++i) {
        if (v->arr[static_cast<size_t>(i)].type != json::Value::Type::Number) {
            return false;
        }
        out[i] = v->arr[static_cast<size_t>(i)].num;
    }
    return true;
}

bool loadModelInfo(const std::string& dir, ModelInfo& mi, std::string* error) {
    std::string text;
    if (!readFile((u8(dir) / "model.json").u8string(), text)) {
        *error = "model.json not found in " + dir;
        return false;
    }
    json::Value root;
    if (!json::Parser(text).parse(root, error)) {
        *error = "model.json: " + *error;
        return false;
    }
    if (root.numberOr("format", 0) != 1) {
        *error = "model.json: unsupported format";
        return false;
    }
    mi.name = root.stringOr("name", "DentalSegmentator");
    mi.onnxFile = root.stringOr("onnx", "dentalsegmentator_fp32.onnx");
    mi.onnxSha256 = root.stringOr("onnx_sha256", "");
    mi.onnx2dFile = root.stringOr("onnx_2d", "");
    mi.onnx2dSha256 = root.stringOr("onnx_2d_sha256", "");
    if (!readInts(root.get("transpose_forward"), mi.transposeForward, 3) ||
        !readInts(root.get("patch_size"), mi.patch, 3) || !readDoubles(root.get("spacing"), mi.spacing, 3)) {
        *error = "model.json: transpose_forward, patch_size and spacing must each hold 3 numbers";
        return false;
    }
    const json::Value* norm = root.get("normalization");
    if (!norm) {
        *error = "model.json: normalization missing";
        return false;
    }
    mi.clipLow = norm->numberOr("clip_low", mi.clipLow);
    mi.clipHigh = norm->numberOr("clip_high", mi.clipHigh);
    mi.mean = norm->numberOr("mean", mi.mean);
    mi.stdDev = std::max(1e-8, norm->numberOr("std", mi.stdDev));
    mi.numClasses = static_cast<int>(root.numberOr("num_classes", 6));
    if (const json::Value* lab = root.get("labels")) {
        mi.labelUpperSkull = static_cast<int>(lab->numberOr("upper_skull", 1));
        mi.labelMandible = static_cast<int>(lab->numberOr("mandible", 2));
        mi.labelUpperTeeth = static_cast<int>(lab->numberOr("upper_teeth", 3));
        mi.labelLowerTeeth = static_cast<int>(lab->numberOr("lower_teeth", 4));
    }
    mi.tileStep = root.numberOr("tile_step", 0.5);
    mi.sigmaScale = root.numberOr("gaussian_sigma_scale", 0.125);
    mi.gaussianMax = root.numberOr("gaussian_max", 10.0);
    mi.useMirroring = root.boolOr("use_mirroring", false);
    mi.mirrorAxes.clear();
    if (const json::Value* ax = root.get("mirror_axes")) {
        for (const json::Value& a : ax->arr) {
            if (a.type == json::Value::Type::Number && a.num >= 0 && a.num <= 2) {
                mi.mirrorAxes.push_back(static_cast<int>(a.num));
            }
        }
    }
    mi.minIslandMm3 = root.numberOr("min_island_mm3", 60.0);
    if (const json::Value* st = root.get("selftest")) {
        mi.selftestInput = st->stringOr("input", "");
        mi.selftestReference = st->stringOr("reference", "");
        mi.selftestMaxAbsLogit = st->numberOr("max_abs_logit_diff", 0.01);
        mi.selftestMinAgreement = st->numberOr("min_label_agreement", 0.9999);
    }
    // Checks and the LPS view of the tensor axes. SimpleITK array axis s is
    // z (0), y (1) or x (2); LPS axis = 2 - s.
    bool seen[3] = {false, false, false};
    for (int d = 0; d < 3; ++d) {
        const int s = mi.transposeForward[d];
        if (s < 0 || s > 2 || seen[s]) {
            *error = "model.json: transpose_forward is not a permutation";
            return false;
        }
        seen[s] = true;
        if (mi.patch[d] < 8 || !(mi.spacing[d] > 0.0)) {
            *error = "model.json: bad patch size or spacing";
            return false;
        }
        mi.tensorToLps[d] = 2 - s;
        mi.patchLps[2 - s] = mi.patch[d];
        mi.spacingLps[2 - s] = mi.spacing[d];
    }
    if (mi.numClasses < 5 || mi.selftestInput.empty() || mi.selftestReference.empty()) {
        *error = "model.json: num_classes or selftest files missing";
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Cubic B-spline resampling exactly as nnU-Net (skimage resize, order 3,
// mode 'edge', anti_aliasing off -> scipy zoom with grid_mode=True): a line
// that reaches the volume edge gets scipy's 12 edge copies; an interior line
// carries a 24-sample real margin, after which the IIR start-up error is
// below 1e-13 (checked in Python, see the plan's step log).
// ---------------------------------------------------------------------------
constexpr int kSplineMargin = 24;
constexpr int kSplinePad = 12;

void prefilterCubic(double* c, int n) {
    if (n < 2) {
        return;
    }
    const double z = std::sqrt(3.0) - 2.0;
    const double lambda = (1.0 - z) * (1.0 - 1.0 / z);
    for (int i = 0; i < n; ++i) {
        c[i] *= lambda;
    }
    // Causal start for a half-sample symmetric extension (scipy "reflect").
    const double zn = std::pow(z, n);
    const double c0 = c[0];
    double s = c[0] + zn * c[n - 1];
    double zi = z;
    for (int i = 1; i < n; ++i) {
        s += zi * (c[i] + zn * c[n - 1 - i]);
        zi *= z;
    }
    c[0] = s * z / (1.0 - zn * zn) + c0;
    for (int i = 1; i < n; ++i) {
        c[i] += z * c[i - 1];
    }
    c[n - 1] *= z / (z - 1.0);
    for (int i = n - 2; i >= 0; --i) {
        c[i] = z * (c[i + 1] - c[i]);
    }
}

// line[0..len) -> values at pos[0..M) (in line-index units).
void splineLine(const double* line, int len, bool padLo, bool padHi, const double* pos, int M, float* out,
                long long outStride, std::vector<double>& work) {
    const int pl = padLo ? kSplinePad : 0;
    const int ph = padHi ? kSplinePad : 0;
    const int L = len + pl + ph;
    work.resize(static_cast<size_t>(L));
    double* w = work.data();
    for (int t = 0; t < pl; ++t) {
        w[t] = line[0];
    }
    std::memcpy(w + pl, line, sizeof(double) * static_cast<size_t>(len));
    for (int t = 0; t < ph; ++t) {
        w[pl + len + t] = line[len - 1];
    }
    prefilterCubic(w, L);
    for (int m = 0; m < M; ++m) {
        const double x = pos[m] + pl;
        const double fl = std::floor(x);
        const int f = static_cast<int>(fl);
        const double t = x - fl;
        const double w0 = (1.0 - t) * (1.0 - t) * (1.0 - t) / 6.0;
        const double w1 = (4.0 - 6.0 * t * t + 3.0 * t * t * t) / 6.0;
        const double w3 = t * t * t / 6.0;
        const double w2 = 1.0 - w0 - w1 - w3;
        int i0 = f - 1, i1 = f, i2 = f + 1, i3 = f + 2;
        i0 = i0 < 0 ? 0 : (i0 >= L ? L - 1 : i0);
        i1 = i1 < 0 ? 0 : (i1 >= L ? L - 1 : i1);
        i2 = i2 < 0 ? 0 : (i2 >= L ? L - 1 : i2);
        i3 = i3 < 0 ? 0 : (i3 >= L ? L - 1 : i3);
        out[m * outStride] = static_cast<float>(w0 * w[i0] + w1 * w[i1] + w2 * w[i2] + w3 * w[i3]);
    }
}

// Normalised network input on the canonical region [hlo, hhi). Stored in
// index-axis order (m0 fastest) where m_a runs over canonical axis c(a);
// stride[c] gives the step of canonical axis c.
struct Region {
    int hlo[3] = {0, 0, 0}, hhi[3] = {0, 0, 0};
    long long stride[3] = {1, 1, 1};
    std::vector<float> v;
};

bool resampleRegion(const CbctVolume& vol, const CanonicalGrid& g, const ModelInfo& mi, const int hlo[3],
                    const int hhi[3], Region& R, const std::atomic<bool>* cancel) {
    int canonOfIndex[3];
    for (int c = 0; c < 3; ++c) {
        canonOfIndex[g.axisOf[c]] = c;
    }
    int M[3], lo[3], hi[3];
    bool padLo[3], padHi[3];
    std::vector<double> pos[3];
    for (int a = 0; a < 3; ++a) {
        const int c = canonOfIndex[a];
        M[a] = hhi[c] - hlo[c];
        pos[a].resize(static_cast<size_t>(M[a]));
        double qmin = 1e300, qmax = -1e300;
        for (int m = 0; m < M[a]; ++m) {
            const double o = hlo[c] + m;
            const double q = g.canonToIndex.A(a, c) * o + g.canonToIndex.b[a];
            pos[a][static_cast<size_t>(m)] = q;
            qmin = std::min(qmin, q);
            qmax = std::max(qmax, q);
        }
        const int n = vol.dims()[a];
        lo[a] = std::max(0, static_cast<int>(std::floor(qmin)) - 1 - kSplineMargin);
        hi[a] = std::min(n - 1, static_cast<int>(std::floor(qmax)) + 2 + kSplineMargin);
        padLo[a] = lo[a] == 0;
        padHi[a] = hi[a] == n - 1;
        for (double& q : pos[a]) {
            q -= lo[a];
        }
    }
    const int I = hi[0] - lo[0] + 1, J = hi[1] - lo[1] + 1, K = hi[2] - lo[2] + 1;
    const double inv = 1.0 / mi.stdDev;
    const double cl = mi.clipLow, ch = mi.clipHigh, mean = mi.mean;

    // In-plane passes per slice: along index axis 0, then 1.
    std::vector<float> mid(static_cast<size_t>(M[0]) * M[1] * K);
#pragma omp parallel
    {
        std::vector<float> row(static_cast<size_t>(I));
        std::vector<double> line(static_cast<size_t>(std::max(I, std::max(J, K))));
        std::vector<double> work;
        std::vector<float> tmp(static_cast<size_t>(M[0]) * J);
#pragma omp for schedule(static)
        for (int kk = 0; kk < K; ++kk) {
            if (cancel && cancel->load()) {
                continue;
            }
            const int k = lo[2] + kk;
            for (int jj = 0; jj < J; ++jj) {
                vol.readRow(lo[1] + jj, k, lo[0], hi[0], row.data());
                for (int ii = 0; ii < I; ++ii) {
                    double x = row[static_cast<size_t>(ii)];
                    x = x < cl ? cl : (x > ch ? ch : x);
                    line[static_cast<size_t>(ii)] = (x - mean) * inv;
                }
                splineLine(line.data(), I, padLo[0], padHi[0], pos[0].data(), M[0],
                           tmp.data() + static_cast<size_t>(jj) * M[0], 1, work);
            }
            float* dst = mid.data() + static_cast<size_t>(kk) * M[0] * M[1];
            for (int m0 = 0; m0 < M[0]; ++m0) {
                for (int jj = 0; jj < J; ++jj) {
                    line[static_cast<size_t>(jj)] = tmp[static_cast<size_t>(jj) * M[0] + m0];
                }
                splineLine(line.data(), J, padLo[1], padHi[1], pos[1].data(), M[1], dst + m0, M[0], work);
            }
        }
    }
    if (cancel && cancel->load()) {
        return false;
    }
    // Along index axis 2.
    R.v.assign(static_cast<size_t>(M[0]) * M[1] * M[2], 0.0f);
    const long long plane = static_cast<long long>(M[0]) * M[1];
    const double lowIn = vol.minValue();
    const float vmin = static_cast<float>((std::clamp(lowIn, cl, ch) - mean) * inv);
    const float vmax = static_cast<float>((std::clamp(vol.maxValue(), cl, ch) - mean) * inv);
#pragma omp parallel
    {
        std::vector<double> line(static_cast<size_t>(K));
        std::vector<double> work;
#pragma omp for schedule(static)
        for (long long l = 0; l < plane; ++l) {
            for (int kk = 0; kk < K; ++kk) {
                line[static_cast<size_t>(kk)] = mid[static_cast<size_t>(kk * plane + l)];
            }
            float* dst = R.v.data() + l;
            splineLine(line.data(), K, padLo[2], padHi[2], pos[2].data(), M[2], dst, plane, work);
            for (int m2 = 0; m2 < M[2]; ++m2) {
                float& x = dst[m2 * plane];
                x = x < vmin ? vmin : (x > vmax ? vmax : x);
            }
        }
    }
    for (int c = 0; c < 3; ++c) {
        R.hlo[c] = hlo[c];
        R.hhi[c] = hhi[c];
        const int a = g.axisOf[c];
        R.stride[c] = a == 0 ? 1 : (a == 1 ? M[0] : plane);
    }
    return true;
}

// Network input of the tile at canonical start `s` (tensor order), 0
// (normalised) outside the grid as nnU-Net pads. False when the tile is all
// air: nothing for the AI to label.
bool fillTileInput(const ModelInfo& mi, const CanonicalGrid& g, const Region& R, const int s[3], float* in) {
    const int* Pt = mi.patch;
    std::vector<long long> off[3];
    for (int d = 0; d < 3; ++d) {
        const int c = mi.tensorToLps[d];
        off[d].resize(static_cast<size_t>(Pt[d]));
        for (int q = 0; q < Pt[d]; ++q) {
            const int o = s[c] + q;
            off[d][static_cast<size_t>(q)] = (o >= 0 && o < g.S[c]) ? (o - R.hlo[c]) * R.stride[c] : -1;
        }
    }
    std::vector<float> rowMax(static_cast<size_t>(Pt[0]), -1e30f);
#pragma omp parallel for schedule(static)
    for (int q0 = 0; q0 < Pt[0]; ++q0) {
        const long long a = off[0][static_cast<size_t>(q0)];
        float mx = -1e30f;
        for (int q1 = 0; q1 < Pt[1]; ++q1) {
            float* dst = in + (static_cast<size_t>(q0) * Pt[1] + q1) * Pt[2];
            const long long b = off[1][static_cast<size_t>(q1)];
            for (int q2 = 0; q2 < Pt[2]; ++q2) {
                const long long c = off[2][static_cast<size_t>(q2)];
                const float v = (a < 0 || b < 0 || c < 0) ? 0.0f : R.v[static_cast<size_t>(a + b + c)];
                dst[q2] = v;
                mx = v > mx ? v : mx;
            }
        }
        rowMax[static_cast<size_t>(q0)] = mx;
    }
    float vmax = -1e30f;
    for (const float v : rowMax) {
        vmax = v > vmax ? v : vmax;
    }
    const float vAir = static_cast<float>((mi.clipLow - mi.mean) / mi.stdDev);
    return !(vmax <= vAir + 1e-6f);
}

}  // namespace

// ---------------------------------------------------------------------------
struct DentalSegmenter::Impl {
    Config cfg;
    std::string readyKey;
    bool ready = false;
    ModelInfo mi;
    std::string modelPath;  // the 3-D form (model.json "onnx"); its hash names the model
    std::string sha;
    // The form each device runs: the model file and "2-D" or "3-D".
    std::string cpuPath, gpuPath;
    std::string cpuForm = "3-D", gpuForm = "3-D";
    std::string ortVersion = "unknown", dmlVersion = "not loaded";
#ifdef _WIN32
    HMODULE ortDll = nullptr, dmlDll = nullptr;
#endif
    std::unique_ptr<Ort::Env> env;
    std::unique_ptr<Ort::Session> cpu, gpu;
    std::string inName, outName;
    int threads = 1;
    bool useGpu = false;
    std::string gpuName;
    int gpuLevel = 0;
    double gpuMs = 0.0, cpuMs = 0.0;
    size_t patchVoxels = 0;
    std::vector<float> gauss;
    std::vector<float> testInput, refLogits;
    std::vector<uint8_t> refLabels;
    int refStride = 1;
    std::vector<std::string> logLines;
    int tiles = 0;
    std::map<std::string, std::string> cache;
    AiTiming timing;

    void note(const std::string& s) { logLines.push_back(s); }

    std::string cachePath() const {
        return (u8(cfg.cacheDir) / "dentalseg_selftest.txt").u8string();
    }
    void loadCache() {
        cache.clear();
        std::ifstream f(u8(cachePath()));
        std::string line;
        while (std::getline(f, line)) {
            const size_t tab = line.find('\t');
            if (tab != std::string::npos) {
                cache[line.substr(0, tab)] = line.substr(tab + 1);
            }
        }
    }
    void saveCache() const {
        std::error_code ec;
        fs::create_directories(u8(cfg.cacheDir), ec);
        std::ofstream f(u8(cachePath()), std::ios::trunc);
        for (const auto& kv : cache) {
            f << kv.first << '\t' << kv.second << '\n';
        }
    }

    bool loadRuntime(std::string* error) {
#ifdef _WIN32
        // Loaded and bound already. A failed earlier attempt leaves env null,
        // so it is simply retried (never used half-initialised).
        if (env) {
            return true;
        }
        const std::string dir = cfg.runtimeDir.empty() ? exeDirectory() : cfg.runtimeDir;
        const std::wstring wdir = widen(dir);
        const std::wstring dmlPath = wdir + L"\\DirectML.dll";
        // DirectML first, by full path, so onnxruntime.dll binds to this copy
        // and not to an older System32 one.
        dmlDll = LoadLibraryExW(dmlPath.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
        dmlVersion = dmlDll ? fileVersion(dmlPath) : "missing";
        ortDll = LoadLibraryExW((wdir + L"\\onnxruntime.dll").c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
        if (ortDll == nullptr) {
            *error = "onnxruntime.dll could not be loaded from " + dir +
                     " (install the DirectML build of ONNX Runtime 1.24.4 there).";
            return false;
        }
        using GetApiBaseFn = const OrtApiBase*(ORT_API_CALL*)();
        auto getBase = reinterpret_cast<GetApiBaseFn>(GetProcAddress(ortDll, "OrtGetApiBase"));
        const OrtApiBase* base = getBase ? getBase() : nullptr;
        const OrtApi* api = base ? base->GetApi(ORT_API_VERSION) : nullptr;
        if (api == nullptr) {
            *error = "onnxruntime.dll in " + dir + " is older than the headers this module was built with.";
            FreeLibrary(ortDll);
            ortDll = nullptr;
            return false;
        }
        Ort::InitApi(api);
        ortVersion = base->GetVersionString();
        try {
            env = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "dentalseg");
        } catch (const Ort::Exception& e) {
            env.reset();
            *error = std::string("ONNX Runtime could not start: ") + e.what();
            return false;
        }
        note("ONNX Runtime " + ortVersion + ", DirectML.dll " + dmlVersion);
        return true;
#else
        *error = "The AI runtime is only supported on Windows.";
        return false;
#endif
    }

    std::unique_ptr<Ort::Session> createCpu(const std::string& path) {
        Ort::SessionOptions so;
        so.SetIntraOpNumThreads(threads);
        so.SetInterOpNumThreads(1);
        so.SetExecutionMode(ORT_SEQUENTIAL);
        so.SetGraphOptimizationLevel(ORT_ENABLE_ALL);
#ifdef _WIN32
        return std::make_unique<Ort::Session>(*env, widen(path).c_str(), so);
#else
        return std::make_unique<Ort::Session>(*env, path.c_str(), so);
#endif
    }

    // level 0: defaults; 1: graph fusion off; 2: fusion and metacommands off.
    std::unique_ptr<Ort::Session> createGpu(const std::string& path, int adapterIndex, int level) {
#ifdef _WIN32
        Ort::SessionOptions so;
        so.DisableMemPattern();
        so.SetExecutionMode(ORT_SEQUENTIAL);
        so.SetGraphOptimizationLevel(ORT_ENABLE_ALL);
        if (level >= 1) {
            so.AddConfigEntry("ep.dml.disable_graph_fusion", "1");
        }
        std::unordered_map<std::string, std::string> opts;
        opts["device_id"] = std::to_string(adapterIndex);
        if (level >= 2) {
            opts["disable_metacommands"] = "true";
        }
        try {
            so.AppendExecutionProvider("DML", opts);
        } catch (const Ort::Exception&) {
            if (level >= 2) {
                throw;  // cannot switch metacommands off without the options API
            }
            using AppendDml = OrtStatus*(ORT_API_CALL*)(OrtSessionOptions*, int);
            auto fn = reinterpret_cast<AppendDml>(
                GetProcAddress(ortDll, "OrtSessionOptionsAppendExecutionProvider_DML"));
            if (fn == nullptr) {
                throw;
            }
            Ort::ThrowOnError(fn(so, adapterIndex));
        }
        return std::make_unique<Ort::Session>(*env, widen(path).c_str(), so);
#else
        (void)path;
        (void)adapterIndex;
        (void)level;
        return nullptr;
#endif
    }

    bool checkIo(Ort::Session& s, std::string* error) {
        Ort::AllocatorWithDefaultOptions alloc;
        if (s.GetInputCount() != 1 || s.GetOutputCount() < 1) {
            *error = "The ONNX model must have one input and at least one output.";
            return false;
        }
        inName = s.GetInputNameAllocated(0, alloc).get();
        outName = s.GetOutputNameAllocated(0, alloc).get();
        const std::vector<int64_t> shape = s.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
        const std::vector<int64_t> outShape = s.GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
        const int64_t want[5] = {1, 1, mi.patch[0], mi.patch[1], mi.patch[2]};
        if (shape.size() != 5 || outShape.size() != 5) {
            *error = "The ONNX model is not a 3-D network with a 5-D input and output.";
            return false;
        }
        for (int i = 0; i < 5; ++i) {
            if (shape[static_cast<size_t>(i)] > 0 && shape[static_cast<size_t>(i)] != want[i]) {
                *error = "The ONNX model's input shape does not match model.json.";
                return false;
            }
        }
        if (outShape[1] > 0 && outShape[1] != mi.numClasses) {
            *error = "The ONNX model's class count does not match model.json.";
            return false;
        }
        return true;
    }

    // Throws Ort::Exception on failure.
    void runOnce(Ort::Session& s, const float* in, float* out, const std::atomic<bool>* cancel) {
        Ort::MemoryInfo mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        const int64_t inShape[5] = {1, 1, mi.patch[0], mi.patch[1], mi.patch[2]};
        const int64_t outShape[5] = {1, mi.numClasses, mi.patch[0], mi.patch[1], mi.patch[2]};
        Ort::Value vin = Ort::Value::CreateTensor<float>(mem, const_cast<float*>(in), patchVoxels, inShape, 5);
        Ort::Value vout = Ort::Value::CreateTensor<float>(
            mem, out, patchVoxels * static_cast<size_t>(mi.numClasses), outShape, 5);
        const char* inNames[] = {inName.c_str()};
        const char* outNames[] = {outName.c_str()};
        Ort::RunOptions ro;
        std::atomic<bool> done{false};
        std::thread watcher;
        if (cancel != nullptr) {
            watcher = std::thread([&]() {
                while (!done.load()) {
                    if (cancel->load()) {
                        ro.SetTerminate();
                        return;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
            });
        }
        try {
            s.Run(ro, inNames, &vin, 1, outNames, &vout, 1);
        } catch (...) {
            done = true;
            if (watcher.joinable()) {
                watcher.join();
            }
            throw;
        }
        done = true;
        if (watcher.joinable()) {
            watcher.join();
        }
    }

    // nnU-Net test-time mirroring when model.json asks for it.
    void runMirrored(Ort::Session& s, const float* in, float* out, const std::atomic<bool>* cancel) {
        if (!mi.useMirroring || mi.mirrorAxes.empty()) {
            runOnce(s, in, out, cancel);
            return;
        }
        const int P0 = mi.patch[0], P1 = mi.patch[1], P2 = mi.patch[2];
        const size_t nOut = patchVoxels * static_cast<size_t>(mi.numClasses);
        std::vector<float> flippedIn(patchVoxels), tmp(nOut);
        std::vector<double> acc(nOut, 0.0);
        int combos = 0;
        int axesMask = 0;
        for (int a : mi.mirrorAxes) {
            axesMask |= 1 << a;
        }
        for (int mask = 0; mask < 8; ++mask) {
            if ((mask & ~axesMask) != 0) {
                continue;
            }
            auto src = [&](int q0, int q1, int q2) {
                const int a = (mask & 1) ? P0 - 1 - q0 : q0;
                const int b = (mask & 2) ? P1 - 1 - q1 : q1;
                const int c = (mask & 4) ? P2 - 1 - q2 : q2;
                return (static_cast<size_t>(a) * P1 + b) * P2 + c;
            };
            for (int q0 = 0; q0 < P0; ++q0) {
                for (int q1 = 0; q1 < P1; ++q1) {
                    for (int q2 = 0; q2 < P2; ++q2) {
                        flippedIn[(static_cast<size_t>(q0) * P1 + q1) * P2 + q2] = in[src(q0, q1, q2)];
                    }
                }
            }
            runOnce(s, flippedIn.data(), tmp.data(), cancel);
            for (int ch = 0; ch < mi.numClasses; ++ch) {
                const size_t base = static_cast<size_t>(ch) * patchVoxels;
                for (int q0 = 0; q0 < P0; ++q0) {
                    for (int q1 = 0; q1 < P1; ++q1) {
                        for (int q2 = 0; q2 < P2; ++q2) {
                            acc[base + (static_cast<size_t>(q0) * P1 + q1) * P2 + q2] +=
                                tmp[base + src(q0, q1, q2)];
                        }
                    }
                }
            }
            ++combos;
        }
        for (size_t i = 0; i < nOut; ++i) {
            out[i] = static_cast<float>(acc[i] / combos);
        }
    }

    bool selfTest(Ort::Session& s, double* msOut, std::string* detail) {
        std::vector<float> out(patchVoxels * static_cast<size_t>(mi.numClasses));
        double ms = 0.0;
        for (int pass = 0; pass < 2; ++pass) {
            const double t0 = nowSeconds();
            runOnce(s, testInput.data(), out.data(), nullptr);
            ms = 1000.0 * (nowSeconds() - t0);
            size_t agree = 0;
            double maxAbs = 0.0;
            bool finite = true;
            size_t sample = 0;
            for (size_t v = 0; v < patchVoxels; ++v) {
                int best = 0;
                float bestVal = out[v];
                for (int ch = 1; ch < mi.numClasses; ++ch) {
                    const float x = out[static_cast<size_t>(ch) * patchVoxels + v];
                    if (x > bestVal) {
                        bestVal = x;
                        best = ch;
                    }
                }
                agree += refLabels[v] == best;
                if (v % static_cast<size_t>(refStride) == 0) {
                    for (int ch = 0; ch < mi.numClasses; ++ch) {
                        const float x = out[static_cast<size_t>(ch) * patchVoxels + v];
                        if (!std::isfinite(x)) {
                            finite = false;
                        }
                        const size_t r = static_cast<size_t>(ch) * (refLogits.size() / mi.numClasses) + sample;
                        maxAbs = std::max(maxAbs, std::fabs(static_cast<double>(x) - refLogits[r]));
                    }
                    ++sample;
                }
            }
            const double agreement = static_cast<double>(agree) / static_cast<double>(patchVoxels);
            std::ostringstream d;
            d << std::setprecision(6) << "labels " << 100.0 * agreement << "% equal, max |logit diff| " << maxAbs;
            *detail = d.str();
            if (!finite || agreement < mi.selftestMinAgreement || maxAbs > mi.selftestMaxAbsLogit) {
                return false;
            }
        }
        *msOut = ms;
        return true;
    }

    bool loadSelfTestFiles(std::string* error) {
        std::string in, ref;
        if (!readFile((u8(cfg.modelDir) / u8(mi.selftestInput)).u8string(), in) ||
            !readFile((u8(cfg.modelDir) / u8(mi.selftestReference)).u8string(), ref)) {
            *error = "The self-test files named in model.json are missing.";
            return false;
        }
        if (in.size() != patchVoxels * sizeof(float)) {
            *error = "The self-test input has the wrong size.";
            return false;
        }
        testInput.resize(patchVoxels);
        std::memcpy(testInput.data(), in.data(), in.size());
        int32_t head[4];
        if (ref.size() < sizeof(head)) {
            *error = "The self-test reference is truncated.";
            return false;
        }
        std::memcpy(head, ref.data(), sizeof(head));
        if (head[0] != 0x31525344 || head[1] != mi.numClasses || head[2] < 1) {
            *error = "The self-test reference has the wrong format.";
            return false;
        }
        refStride = head[2];
        const size_t sampled = (patchVoxels + static_cast<size_t>(refStride) - 1) / static_cast<size_t>(refStride);
        const size_t want = sizeof(head) + patchVoxels + sampled * static_cast<size_t>(mi.numClasses) * sizeof(float);
        if (ref.size() != want) {
            *error = "The self-test reference has the wrong size.";
            return false;
        }
        refLabels.assign(ref.begin() + sizeof(head), ref.begin() + static_cast<std::ptrdiff_t>(sizeof(head) + patchVoxels));
        refLogits.resize(sampled * static_cast<size_t>(mi.numClasses));
        std::memcpy(refLogits.data(), ref.data() + sizeof(head) + patchVoxels, refLogits.size() * sizeof(float));
        return true;
    }

    // One tile on the chosen device; on any GPU failure (hang, lost device,
    // out of memory, non-finite output) the GPU is dropped and the tile is
    // redone on the CPU.
    bool runTile(const float* in, float* out, const std::atomic<bool>* cancel, std::string* error) {
        if (useGpu && gpu) {
            try {
                runMirrored(*gpu, in, out, cancel);
                // Non-finite floats have every exponent bit set. Branch-free,
                // so the 14 M values are checked in a few ms (vectorised).
                const size_t n = patchVoxels * static_cast<size_t>(mi.numClasses);
                uint32_t bad = 0;
                for (size_t i = 0; i < n; ++i) {
                    uint32_t b;
                    std::memcpy(&b, out + i, sizeof b);
                    bad |= static_cast<uint32_t>((b & 0x7f800000u) == 0x7f800000u);
                }
                const bool finite = bad == 0;
                if (finite) {
                    ++tiles;
                    return true;
                }
                note("GPU produced non-finite logits; continuing on the CPU.");
            } catch (const Ort::Exception& e) {
                if (cancel && cancel->load()) {
                    *error = "Cancelled.";
                    return false;
                }
                note(std::string("GPU failed (") + e.what() + "); continuing on the CPU.");
            }
            gpu.reset();
            useGpu = false;
        }
        try {
            if (!cpu) {
                cpu = createCpu(cpuPath.empty() ? modelPath : cpuPath);
            }
            runMirrored(*cpu, in, out, cancel);
        } catch (const Ort::Exception& e) {
            *error = (cancel && cancel->load()) ? "Cancelled." : std::string("AI inference failed: ") + e.what();
            return false;
        }
        ++tiles;
        return true;
    }
};

DentalSegmenter::DentalSegmenter() : m(std::make_unique<Impl>()) {}
DentalSegmenter::~DentalSegmenter() {
    m->gpu.reset();
    m->cpu.reset();
    m->env.reset();
}

const ModelInfo& DentalSegmenter::model() const { return m->mi; }
std::string DentalSegmenter::modelHash16() const { return m->sha.substr(0, 16); }
int DentalSegmenter::tilesRun() const { return m->tiles; }
const AiTiming& DentalSegmenter::timing() const { return m->timing; }
void DentalSegmenter::resetTiming() { m->timing = AiTiming(); }
std::string DentalSegmenter::log() const {
    std::string s;
    for (const std::string& l : m->logLines) {
        s += l + "\n";
    }
    return s;
}
std::string DentalSegmenter::deviceDescription() const {
    std::ostringstream s;
    s << std::fixed << std::setprecision(0);
    if (m->useGpu) {
        s << "GPU " << m->gpuName << " (DirectML, level " << m->gpuLevel << ", " << m->gpuForm << " form, "
          << m->gpuMs << " ms/tile; CPU " << m->cpuForm << " form " << m->cpuMs << " ms/tile)";
    } else {
        s << "CPU, " << m->threads << " threads (" << m->cpuForm << " form, " << m->cpuMs << " ms/tile)";
    }
    return s.str();
}

bool DentalSegmenter::ensureReady(const Config& config, std::string* error) {
    std::ostringstream key;
    key << config.modelDir << '|' << config.runtimeDir << '|' << config.cacheDir << '|'
        << static_cast<int>(config.device) << '|' << config.cpuThreads;
    if (m->ready && m->readyKey == key.str()) {
        m->useGpu = m->useGpu && m->gpu != nullptr;
        return true;
    }
    m->ready = false;
    m->gpu.reset();
    m->cpu.reset();
    m->cfg = config;
    m->logLines.clear();
    try {
        if (!m->loadRuntime(error)) {
            return false;
        }
        if (!loadModelInfo(config.modelDir, m->mi, error)) {
            return false;
        }
        m->patchVoxels = static_cast<size_t>(m->mi.patch[0]) * m->mi.patch[1] * m->mi.patch[2];
        m->modelPath = (u8(config.modelDir) / u8(m->mi.onnxFile)).u8string();
#ifdef _WIN32
        m->sha = sha256File(m->modelPath);
#endif
        if (m->sha.empty()) {
            *error = "The ONNX model " + m->modelPath + " could not be read.";
            return false;
        }
        if (!m->mi.onnxSha256.empty() && m->mi.onnxSha256 != m->sha) {
            *error = "The ONNX model does not match the SHA-256 in model.json (corrupt or wrong file).";
            return false;
        }
        if (!m->loadSelfTestFiles(error)) {
            return false;
        }
        // Gaussian importance map, tensor order, peak gaussianMax.
        m->gauss.resize(m->patchVoxels);
        {
            const int* P = m->mi.patch;
            double sig[3], cen[3];
            for (int d = 0; d < 3; ++d) {
                sig[d] = P[d] * m->mi.sigmaScale;
                cen[d] = static_cast<double>(P[d] / 2);
            }
            for (int q0 = 0; q0 < P[0]; ++q0) {
                for (int q1 = 0; q1 < P[1]; ++q1) {
                    for (int q2 = 0; q2 < P[2]; ++q2) {
                        const double a = (q0 - cen[0]) / sig[0], b = (q1 - cen[1]) / sig[1],
                                     c = (q2 - cen[2]) / sig[2];
                        m->gauss[(static_cast<size_t>(q0) * P[1] + q1) * P[2] + q2] =
                            static_cast<float>(m->mi.gaussianMax * std::exp(-0.5 * (a * a + b * b + c * c)));
                    }
                }
            }
        }
        m->threads = config.cpuThreads > 0 ? config.cpuThreads :
#ifdef _WIN32
                                           physicalCores();
#else
                                           static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
#endif
        m->loadCache();
        std::string detail;

        // The model's forms, each self-tested once per device: the 2-D form
        // (same weights; about twice as fast on DirectML) when model.json names
        // it and its SHA-256 matches, and the 3-D form. A device keeps the
        // faster form that passes; both give the same labels.
        struct Form {
            std::string path, sha16, name;
        };
        std::vector<Form> forms;
        if (!m->mi.onnx2dFile.empty()) {
            const std::string p = (u8(config.modelDir) / u8(m->mi.onnx2dFile)).u8string();
            std::string s2;
#ifdef _WIN32
            s2 = sha256File(p);
#endif
            if (s2.empty()) {
                m->note("The 2-D model form " + p + " could not be read; the 3-D form is used.");
            } else if (!m->mi.onnx2dSha256.empty() && m->mi.onnx2dSha256 != s2) {
                m->note("The 2-D model form does not match its SHA-256 in model.json; the 3-D form is used.");
            } else {
                forms.push_back({p, s2.substr(0, 16), "2-D"});
            }
        }
        forms.push_back({m->modelPath, m->sha.substr(0, 16), "3-D"});

        // CPU: each form verified once per CPU model, thread count and runtime.
        int cpuForm = -1;
        std::string cpuFail;
        for (size_t f = 0; f < forms.size(); ++f) {
            const Form& fm = forms[f];
#ifdef _WIN32
            const std::string cpuKey =
                "cpu|" + cpuBrand() + "|" + std::to_string(m->threads) + "|" + m->ortVersion + "|" + fm.sha16;
#else
            const std::string cpuKey = "cpu|" + std::to_string(m->threads) + "|" + m->ortVersion + "|" + fm.sha16;
#endif
            double ms = 0.0;
            auto cached = m->cache.find(cpuKey);
            if (cached != m->cache.end() && cached->second.rfind("pass\t", 0) == 0) {
                ms = std::atof(cached->second.c_str() + 5);
                m->note("CPU self-test (" + fm.name + " form): passed before (" + cached->second.substr(5) +
                        " ms/tile).");
            } else {
                try {
                    std::unique_ptr<Ort::Session> s = m->createCpu(fm.path);
                    std::string why;
                    if (!m->checkIo(*s, &why)) {
                        cpuFail = why;
                        m->note("CPU (" + fm.name + " form): " + why);
                        continue;
                    }
                    if (!m->selfTest(*s, &ms, &detail)) {
                        cpuFail = detail;
                        m->cache[cpuKey] = "fail\t" + detail;
                        m->saveCache();
                        m->note("CPU self-test FAILED (" + fm.name + " form): " + detail);
                        continue;
                    }
                } catch (const Ort::Exception& e) {
                    cpuFail = e.what();
                    m->note("CPU (" + fm.name + " form) unusable: " + cpuFail);
                    continue;
                }
                m->cache[cpuKey] = "pass\t" + std::to_string(ms);
                m->note("CPU self-test passed (" + fm.name + " form): " + detail);
                m->saveCache();
            }
            if (cpuForm < 0 || ms < m->cpuMs) {
                cpuForm = static_cast<int>(f);
                m->cpuMs = ms;
            }
        }
        if (cpuForm < 0) {
            *error = "The CPU does not reproduce the model's reference result (" + cpuFail +
                     "). The model files or onnxruntime.dll are wrong.";
            return false;
        }
        m->cpuPath = forms[static_cast<size_t>(cpuForm)].path;
        m->cpuForm = forms[static_cast<size_t>(cpuForm)].name;

        m->useGpu = false;
#ifdef _WIN32
        if (config.device != ComputeDevice::CpuOnly && m->dmlDll != nullptr) {
            const std::vector<Adapter> adapters = listAdapters();
            for (const Adapter& ad : adapters) {
                std::ostringstream id;
                id << std::hex << ad.vendor << ':' << ad.device;
                // Per form, the first level that passes (cached or tested now).
                struct Candidate {
                    size_t form;
                    int level;
                    double ms;
                };
                std::vector<Candidate> cands;
                for (size_t f = 0; f < forms.size(); ++f) {
                    for (int level = 0; level <= 2; ++level) {
                        const std::string gk = "gpu|" + id.str() + "|" + ad.driver + "|" + m->dmlVersion + "|" +
                                               m->ortVersion + "|" + forms[f].sha16 + "|L" + std::to_string(level);
                        const std::string tag = " (" + forms[f].name + " form, level " + std::to_string(level) + ")";
                        auto it = m->cache.find(gk);
                        if (it != m->cache.end() && it->second.rfind("fail", 0) == 0) {
                            continue;
                        }
                        double ms = 0.0;
                        bool passed = false;
                        if (it != m->cache.end() && it->second.rfind("pass\t", 0) == 0) {
                            ms = std::atof(it->second.c_str() + 5);
                            passed = true;
                        } else {
                            // Tested on its own session, released before the next
                            // one; the chosen form gets a fresh session below.
                            try {
                                std::unique_ptr<Ort::Session> s = m->createGpu(forms[f].path, ad.index, level);
                                std::string why;
                                if (m->checkIo(*s, &why) && m->selfTest(*s, &ms, &detail)) {
                                    passed = true;
                                    m->cache[gk] = "pass\t" + std::to_string(ms);
                                    m->note("GPU " + ad.name + " self-test passed" + tag + ": " + detail);
                                } else {
                                    m->cache[gk] = "fail\t" + (why.empty() ? detail : why);
                                    m->note("GPU " + ad.name + " self-test FAILED" + tag + ": " +
                                            (why.empty() ? detail : why));
                                }
                            } catch (const Ort::Exception& e) {
                                m->cache[gk] = std::string("fail\t") + e.what();
                                m->note("GPU " + ad.name + " unusable" + tag + ": " + e.what());
                            }
                            m->saveCache();
                        }
                        if (passed) {
                            cands.push_back({f, level, ms});
                            break;
                        }
                    }
                }
                std::stable_sort(cands.begin(), cands.end(),
                                 [](const Candidate& a, const Candidate& b) { return a.ms < b.ms; });
                for (const Candidate& c : cands) {
                    try {
                        m->gpu = m->createGpu(forms[c.form].path, ad.index, c.level);
                    } catch (const Ort::Exception& e) {
                        m->note("GPU " + ad.name + " (" + forms[c.form].name + " form) could not start: " + e.what());
                        continue;
                    }
                    m->gpuName = ad.name + " (driver " + ad.driver + ")";
                    m->gpuLevel = c.level;
                    m->gpuMs = c.ms;
                    m->gpuPath = forms[c.form].path;
                    m->gpuForm = forms[c.form].name;
                    break;
                }
                if (m->gpu) {
                    break;
                }
            }
        }
#endif
        if (m->gpu) {
            m->useGpu = config.device == ComputeDevice::GpuOnly || m->gpuMs < m->cpuMs;
            if (!m->useGpu) {
                m->gpu.reset();
                m->note("The CPU is faster than the GPU on this PC; using the CPU.");
            }
        }
        if (config.device == ComputeDevice::GpuOnly && !m->useGpu) {
            *error = "No GPU passed the self-test (GPU-only mode).";
            return false;
        }
        if (!m->useGpu && !m->cpu) {
            m->cpu = m->createCpu(m->cpuPath);
            if (!m->checkIo(*m->cpu, error)) {
                return false;
            }
        }
        if (m->useGpu && !m->checkIo(*m->gpu, error)) {
            return false;
        }
    } catch (const Ort::Exception& e) {
        *error = std::string("ONNX Runtime: ") + e.what();
        return false;
    } catch (const std::exception& e) {
        *error = std::string("AI setup failed: ") + e.what();
        return false;
    }
    m->note("AI device: " + deviceDescription());
    m->ready = true;
    m->readyKey = key.str();
    return true;
}

std::vector<int> DentalSegmenter::tileStarts(int S, int P, int step) {
    std::vector<int> s;
    if (S <= P) {
        s.push_back(-((P - S) / 2));
        return s;
    }
    step = std::max(1, step);
    for (int x = 0; x + P <= S; x += step) {
        s.push_back(x);
    }
    if (s.back() + P < S) {
        s.push_back(S - P);
    }
    return s;
}

CanonicalGrid DentalSegmenter::makeGrid(const CbctVolume& vol, double scale) const {
    CanonicalGrid g;
    g.scale = scale;
    const rm::M3& A = vol.indexToLps().A;
    rm::V3 u[3];
    for (int a = 0; a < 3; ++a) {
        u[a] = rm::normalized(A.col(a));
    }
    // The permutation of index axes onto LPS axes that best matches them.
    static const int perms[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
    double best = -1.0;
    int bp = 0;
    for (int p = 0; p < 6; ++p) {
        double sc = 0.0;
        for (int c = 0; c < 3; ++c) {
            sc += std::fabs(u[perms[p][c]][c]);
        }
        if (sc > best + 1e-12) {
            best = sc;
            bp = p;
        }
    }
    rm::M3 c2i;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            c2i(r, c) = 0.0;
        }
    }
    rm::V3 b;
    for (int c = 0; c < 3; ++c) {
        const int a = perms[bp][c];
        g.axisOf[c] = a;
        g.flip[c] = u[a][c] < 0.0;
        g.obliqueDeg = std::max(g.obliqueDeg, rm::rad2deg(std::acos(std::min(1.0, std::fabs(u[a][c])))));
        g.n[c] = vol.dims()[a];
        const double s = vol.spacing()[a];
        const double t = m->mi.spacingLps[c] * scale;
        g.S[c] = std::max(1, static_cast<int>(std::nearbyint(g.n[c] * s / t)));
        g.step[c] = g.n[c] * s / g.S[c];
        const double ratio = static_cast<double>(g.n[c]) / g.S[c];
        const double off = 0.5 * ratio - 0.5;
        c2i(a, c) = g.flip[c] ? -ratio : ratio;
        b[a] = g.flip[c] ? (g.n[c] - 1 - off) : off;
    }
    g.canonToIndex = {c2i, b};
    g.canonToLps = rm::compose(vol.indexToLps(), g.canonToIndex);
    g.lpsToCanon = rm::inverse(g.canonToLps);
    return g;
}

bool DentalSegmenter::computeBox(const CbctVolume& vol, const CanonicalGrid& g, const int loIn[3],
                                 const int hiIn[3], const BoxLogits* previous, BoxLogits& out,
                                 const Progress& progress, const std::atomic<bool>* cancel, std::string* error) {
    const ModelInfo& mi = m->mi;
    const int C = mi.numClasses;
    int L[3], H[3];
    for (int c = 0; c < 3; ++c) {
        L[c] = std::clamp(loIn[c], 0, g.S[c] - 1);
        H[c] = std::clamp(hiIn[c], L[c] + 1, g.S[c]);
    }
    BoxLogits res;
    res.C = C;
    for (int c = 0; c < 3; ++c) {
        res.lo[c] = L[c];
        res.hi[c] = H[c];
    }
    const int nx = res.dim(0), ny = res.dim(1), nz = res.dim(2);
    const size_t V = res.voxels();
    res.logits.assign(V * static_cast<size_t>(C), 0.0f);

    // Reuse what an earlier box of the same grid already holds.
    int dl[3] = {0, 0, 0}, dh[3] = {0, 0, 0};
    bool reuse = previous != nullptr && previous->C == C && !previous->logits.empty();
    if (reuse) {
        for (int c = 0; c < 3; ++c) {
            dl[c] = std::max(L[c], previous->lo[c]);
            dh[c] = std::min(H[c], previous->hi[c]);
            reuse = reuse && dl[c] < dh[c];
        }
    }
    if (reuse) {
        const size_t pv = previous->voxels();
        for (int z = dl[2]; z < dh[2]; ++z) {
            for (int y = dl[1]; y < dh[1]; ++y) {
                for (int x = dl[0]; x < dh[0]; ++x) {
                    const size_t src = (static_cast<size_t>(z - previous->lo[2]) * previous->dim(1) +
                                        (y - previous->lo[1])) * previous->dim(0) + (x - previous->lo[0]);
                    const size_t dst = (static_cast<size_t>(z - L[2]) * ny + (y - L[1])) * nx + (x - L[0]);
                    for (int ch = 0; ch < C; ++ch) {
                        res.logits[static_cast<size_t>(ch) * V + dst] = previous->logits[static_cast<size_t>(ch) * pv + src];
                    }
                }
            }
        }
    }
    // Tiles of the fixed whole-volume grid that touch the part not yet done.
    int P[3], stepv[3];
    std::vector<int> starts[3];
    for (int c = 0; c < 3; ++c) {
        P[c] = mi.patchLps[c];
        stepv[c] = std::max(1, static_cast<int>(P[c] * mi.tileStep));
        for (int s : tileStarts(g.S[c], P[c], stepv[c])) {
            if (s < H[c] && s + P[c] > L[c]) {
                starts[c].push_back(s);
            }
        }
    }
    std::vector<std::array<int, 3>> todo;
    for (int sz : starts[2]) {
        for (int sy : starts[1]) {
            for (int sx : starts[0]) {
                const int s[3] = {sx, sy, sz};
                bool allDone = reuse;
                for (int c = 0; c < 3 && allDone; ++c) {
                    const int a = std::max(L[c], s[c]), b = std::min(H[c], s[c] + P[c]);
                    allDone = a >= dl[c] && b <= dh[c];
                }
                if (!allDone) {
                    todo.push_back({sx, sy, sz});
                }
            }
        }
    }
    if (todo.empty()) {
        out = std::move(res);
        return true;
    }
    if (!runTodo(vol, g, todo, res, reuse, dl, dh, progress, cancel, error, nullptr)) {
        return false;
    }
    out = std::move(res);
    return true;
}

bool DentalSegmenter::computeTiles(const CbctVolume& vol, const CanonicalGrid& g,
                                   const std::vector<std::array<int, 3>>& tiles, BoxLogits& out,
                                   const Progress& progress, const std::atomic<bool>* cancel, std::string* error,
                                   TileCache* cache) {
    const ModelInfo& mi = m->mi;
    if (tiles.empty()) {
        *error = "No AI tiles to run.";
        return false;
    }
    BoxLogits res;
    res.C = mi.numClasses;
    for (int c = 0; c < 3; ++c) {
        int lo = g.S[c], hi = 0;
        for (const auto& t : tiles) {
            lo = std::min(lo, std::max(0, t[static_cast<size_t>(c)]));
            hi = std::max(hi, std::min(g.S[c], t[static_cast<size_t>(c)] + mi.patchLps[c]));
        }
        res.lo[c] = std::clamp(lo, 0, g.S[c] - 1);
        res.hi[c] = std::clamp(hi, res.lo[c] + 1, g.S[c]);
    }
    res.logits.assign(res.voxels() * static_cast<size_t>(res.C), 0.0f);
    const int none[3] = {0, 0, 0};
    if (!runTodo(vol, g, tiles, res, false, none, none, progress, cancel, error, cache)) {
        return false;
    }
    out = std::move(res);
    return true;
}

// Runs the tiles of `todo` and blends their logits (Gaussian weights) into
// the voxels of `res` not marked done by [dl, dh) when `reuse` is set.
bool DentalSegmenter::runTodo(const CbctVolume& vol, const CanonicalGrid& g,
                              const std::vector<std::array<int, 3>>& todo, BoxLogits& res, bool reuse,
                              const int dl[3], const int dh[3], const Progress& progress,
                              const std::atomic<bool>* cancel, std::string* error, TileCache* cache) {
    const ModelInfo& mi = m->mi;
    const int C = mi.numClasses;
    const int* L = res.lo;
    const int* H = res.hi;
    const int nx = res.dim(0), ny = res.dim(1), nz = res.dim(2);
    const size_t V = res.voxels();
    int P[3];
    for (int c = 0; c < 3; ++c) {
        P[c] = mi.patchLps[c];
    }
    auto inDone = [&](int x, int y, int z) {
        return reuse && x >= dl[0] && x < dh[0] && y >= dl[1] && y < dh[1] && z >= dl[2] && z < dh[2];
    };
    const int n = static_cast<int>(todo.size());
    // Logits of each tile once known: from the cache, or from its run below.
    std::vector<std::shared_ptr<std::vector<float>>> got(static_cast<size_t>(n));
    if (cache != nullptr) {
        for (int t = 0; t < n; ++t) {
            const auto it = cache->logits.find(todo[static_cast<size_t>(t)]);
            if (it != cache->logits.end()) {
                got[static_cast<size_t>(t)] = it->second;
                ++m->timing.tilesCached;
            }
        }
    }
    // Resampled input for the tiles that still have to run.
    int hlo[3], hhi[3];
    for (int c = 0; c < 3; ++c) {
        hlo[c] = g.S[c];
        hhi[c] = 0;
        for (int t = 0; t < n; ++t) {
            if (got[static_cast<size_t>(t)]) {
                continue;
            }
            const auto& s = todo[static_cast<size_t>(t)];
            hlo[c] = std::min(hlo[c], std::max(0, s[static_cast<size_t>(c)]));
            hhi[c] = std::max(hhi[c], std::min(g.S[c], s[static_cast<size_t>(c)] + P[c]));
        }
    }
    if (progress && !progress(0.0, "Preparing the AI input")) {
        *error = "Cancelled.";
        return false;
    }
    Region R;
    if (hlo[0] < hhi[0] && hlo[1] < hhi[1] && hlo[2] < hhi[2]) {
        const double t0 = nowSeconds();
        if (!resampleRegion(vol, g, mi, hlo, hhi, R, cancel)) {
            *error = "Cancelled.";
            return false;
        }
        m->timing.resampleS += nowSeconds() - t0;
    }

    std::vector<float> wsum(V, 0.0f);
    const size_t pv = m->patchVoxels;
    const size_t outN = pv * static_cast<size_t>(C);
    std::vector<float> inBuf[2];
    for (int b = 0; b < 2; ++b) {
        inBuf[b].resize(pv);
    }
    const int* Pt = mi.patch;
    // Blends one tile's logits (Gaussian weights) into the box voxels not
    // taken from `previous`.
    auto accumulate = [&](const int* s, const float* logits) {
            std::vector<int> boxq[3];
            for (int d = 0; d < 3; ++d) {
                const int c = mi.tensorToLps[d];
                boxq[d].resize(static_cast<size_t>(Pt[d]));
                for (int q = 0; q < Pt[d]; ++q) {
                    const int o = s[c] + q;
                    boxq[d][static_cast<size_t>(q)] = (o >= L[c] && o < H[c]) ? o : -1;
                }
            }
#pragma omp parallel for schedule(static)
            for (int q0 = 0; q0 < Pt[0]; ++q0) {
                const int o0 = boxq[0][static_cast<size_t>(q0)];
                if (o0 < 0) {
                    continue;
                }
                int o[3];
                o[mi.tensorToLps[0]] = o0;
                for (int q1 = 0; q1 < Pt[1]; ++q1) {
                    const int o1 = boxq[1][static_cast<size_t>(q1)];
                    if (o1 < 0) {
                        continue;
                    }
                    o[mi.tensorToLps[1]] = o1;
                    for (int q2 = 0; q2 < Pt[2]; ++q2) {
                        const int o2 = boxq[2][static_cast<size_t>(q2)];
                        if (o2 < 0) {
                            continue;
                        }
                        o[mi.tensorToLps[2]] = o2;
                        if (inDone(o[0], o[1], o[2])) {
                            continue;
                        }
                        const size_t q = (static_cast<size_t>(q0) * Pt[1] + q1) * Pt[2] + q2;
                        const size_t v = (static_cast<size_t>(o[2] - L[2]) * ny + (o[1] - L[1])) * nx + (o[0] - L[0]);
                        const float gw = m->gauss[q];
                        wsum[v] += gw;
                        for (int ch = 0; ch < C; ++ch) {
                            res.logits[static_cast<size_t>(ch) * V + v] += gw * logits[static_cast<size_t>(ch) * m->patchVoxels + q];
                        }
                    }
                }
            }
    };

    // Tiles in `todo` order; all-air ones are skipped, cached ones are not
    // run. While the AI runs one tile (its own thread, one Run at a time), the
    // tiles before it are blended, the next one's input is filled and its
    // output buffer made. Blending stays in `todo` order, so every sum is the
    // same as running the tiles one at a time.
    const double loop0 = nowSeconds();
    int reported = 0, ti = 0, blended = 0;
    bool stop = false;
    std::vector<char> air(static_cast<size_t>(n), 0);
    std::vector<std::shared_ptr<std::vector<float>>> pool;  // blended buffers, reused (no cache)
    std::shared_ptr<std::vector<float>> spare;
    auto tick = [&]() {
        ++reported;
        if (progress && !progress(static_cast<double>(reported) / static_cast<double>(n),
                                  "AI segmentation, tile " + std::to_string(reported) + " of " + std::to_string(n))) {
            stop = true;
        }
    };
    auto blendReady = [&]() {
        while (blended < n && !stop && (air[static_cast<size_t>(blended)] || got[static_cast<size_t>(blended)])) {
            auto& o = got[static_cast<size_t>(blended)];
            if (o) {
                accumulate(todo[static_cast<size_t>(blended)].data(), o->data());
                if (cache == nullptr) {
                    pool.push_back(std::move(o));
                }
                o.reset();
            }
            ++blended;
            tick();
        }
    };
    auto makeSpare = [&]() {
        if (spare) {
            return;
        }
        if (!pool.empty()) {
            spare = std::move(pool.back());
            pool.pop_back();
        } else {
            spare = std::make_shared<std::vector<float>>(outN);
        }
    };
    auto nextInput = [&](int b) -> int {
        while (ti < n && !stop) {
            const int t = ti++;
            if (got[static_cast<size_t>(t)]) {
                continue;  // cached
            }
            if (fillTileInput(mi, g, R, todo[static_cast<size_t>(t)].data(), inBuf[b].data())) {
                return t;
            }
            air[static_cast<size_t>(t)] = 1;
        }
        return -1;
    };
    int buf = 0;
    int cur = nextInput(buf);
    if (cur >= 0) {
        makeSpare();
    }
    while (cur >= 0 && !stop) {
        const int b = buf;
        std::shared_ptr<std::vector<float>> outv = std::move(spare);
        spare.reset();
        std::string runErr;
        std::future<bool> run = std::async(std::launch::async, [this, b, cancel, &inBuf, outv, &runErr]() {
            return m->runTile(inBuf[b].data(), outv->data(), cancel, &runErr);
        });
        blendReady();
        const int next = nextInput(1 - b);
        if (next >= 0) {
            makeSpare();
        }
        const double w0 = nowSeconds();
        const bool ok = run.get();
        m->timing.waitS += nowSeconds() - w0;
        if (!ok) {
            *error = runErr;
            return false;
        }
        ++m->timing.tilesRun;
        if (cache != nullptr) {
            cache->logits[todo[static_cast<size_t>(cur)]] = outv;
        }
        got[static_cast<size_t>(cur)] = std::move(outv);
        cur = next;
        buf = 1 - b;
    }
    blendReady();
    m->timing.loopS += nowSeconds() - loop0;
    if (stop) {
        *error = "Cancelled.";
        return false;
    }
    // Average; voxels no tile reached (all-air tiles) are background.
    const double fin0 = nowSeconds();
#pragma omp parallel for schedule(static)
    for (int z = 0; z < nz; ++z) {
        for (int y = 0; y < ny; ++y) {
            for (int x = 0; x < nx; ++x) {
                if (inDone(x + L[0], y + L[1], z + L[2])) {
                    continue;
                }
                const size_t v = (static_cast<size_t>(z) * ny + y) * nx + x;
                if (wsum[v] > 0.0f) {
                    const float inv = 1.0f / wsum[v];
                    for (int ch = 0; ch < C; ++ch) {
                        res.logits[static_cast<size_t>(ch) * V + v] *= inv;
                    }
                } else {
                    res.logits[v] = 10.0f;
                    for (int ch = 1; ch < C; ++ch) {
                        res.logits[static_cast<size_t>(ch) * V + v] = -10.0f;
                    }
                }
            }
        }
    }
    m->timing.finishS += nowSeconds() - fin0;
    return true;
}

bool DentalSegmenter::localise(const CbctVolume& vol, const CanonicalGrid& mainGrid, double scale,
                               const LocateOptions& opt, LocalisationResult& out, const Progress& progress,
                               const std::atomic<bool>* cancel, std::string* error) {
    const ModelInfo& mi = m->mi;
    const int C = mi.numClasses;
    const CanonicalGrid g = makeGrid(vol, scale);
    std::vector<int> starts[3];
    int P[3];
    for (int c = 0; c < 3; ++c) {
        P[c] = mi.patchLps[c];
        starts[c] = tileStarts(g.S[c], P[c], P[c]);
    }
    if (progress && !progress(0.0, "AI localisation: preparing")) {
        *error = "Cancelled.";
        return false;
    }
    out = LocalisationResult();
    out.cell = 4;
    out.scale = scale;
    for (int c = 0; c < 3; ++c) {
        out.n[c] = (mainGrid.S[c] + out.cell - 1) / out.cell;
    }
    const size_t cells = static_cast<size_t>(out.n[0]) * out.n[1] * out.n[2];
    for (int l = 1; l <= 4; ++l) {
        out.counts[l].assign(cells, 0);
    }
    // Localisation voxel -> main-grid cell, per canonical axis (same index axes).
    std::vector<int> cellOf[3];
    for (int c = 0; c < 3; ++c) {
        const int a = g.axisOf[c];
        cellOf[c].resize(static_cast<size_t>(g.S[c]));
        for (int o = 0; o < g.S[c]; ++o) {
            const double idx = g.canonToIndex.A(a, c) * o + g.canonToIndex.b[a];
            const double om = (idx - mainGrid.canonToIndex.b[a]) / mainGrid.canonToIndex.A(a, c);
            cellOf[c][static_cast<size_t>(o)] =
                std::clamp(static_cast<int>(std::floor((om + 0.5) / out.cell)), 0, out.n[c] - 1);
        }
    }
    out.tilesTotal = static_cast<int>(starts[0].size() * starts[1].size() * starts[2].size());

    // Tiles centred on the teeth; the grid pass below when they are not enough.
    if (opt.grow && opt.centred) {
        const int r = localiseCentred(vol, g, opt, cellOf, out, progress, cancel, error);
        if (r != 0) {
            return r > 0;
        }
        for (int l = 1; l <= 4; ++l) {
            out.counts[l].assign(cells, 0);
        }
    }

    const int hlo[3] = {0, 0, 0};
    const int hhi[3] = {g.S[0], g.S[1], g.S[2]};
    Region R;
    const double rs0 = nowSeconds();
    if (!resampleRegion(vol, g, mi, hlo, hhi, R, cancel)) {
        *error = "Cancelled.";
        return false;
    }
    m->timing.resampleS += nowSeconds() - rs0;

    // The tiles of the whole-scan grid, x fastest (the full pass's order).
    struct Tile {
        int s[3] = {0, 0, 0};
        long long bright = 0;  // voxels at or above the scan's bright level
        bool done = false;     // run, running, or skipped as all air
        long long teeth = 0;   // tooth voxels the AI found in it
        int tlo[3] = {1 << 30, 1 << 30, 1 << 30}, thi[3] = {-1, -1, -1};  // their canonical box
    };
    std::vector<Tile> tiles;
    for (int sz : starts[2]) {
        for (int sy : starts[1]) {
            for (int sx : starts[0]) {
                Tile t;
                t.s[0] = sx;
                t.s[1] = sy;
                t.s[2] = sz;
                tiles.push_back(t);
            }
        }
    }
    const int nT = static_cast<int>(tiles.size());
    out.tilesTotal = nT;
    out.tilesRun = 0;
    const float vAir = static_cast<float>((mi.clipLow - mi.mean) / mi.stdDev);

    // Bright level: the top 0.5 % of the scan's non-air voxels. Enamel is the
    // densest tissue, so the tiles holding teeth are among the brightest.
    const double br0 = nowSeconds();
    if (opt.grow) {
        constexpr int NB = 1024, CH = 64;
        const float vTop = static_cast<float>((mi.clipHigh - mi.mean) / mi.stdDev);
        const float binScale = static_cast<float>(NB) / std::max(1e-6f, vTop - vAir);
        const long long N = static_cast<long long>(R.v.size());
        std::vector<long long> hist(static_cast<size_t>(CH) * NB, 0);
#pragma omp parallel for schedule(static)
        for (int ch = 0; ch < CH; ++ch) {
            long long* h = hist.data() + static_cast<size_t>(ch) * NB;
            const long long a = N * ch / CH, b = N * (ch + 1) / CH;
            for (long long i = a; i < b; ++i) {
                const float v = R.v[static_cast<size_t>(i)];
                if (v > vAir + 1e-6f) {
                    ++h[std::clamp(static_cast<int>((v - vAir) * binScale), 0, NB - 1)];
                }
            }
        }
        std::vector<long long> total(NB, 0);
        long long nonAir = 0;
        for (int ch = 0; ch < CH; ++ch) {
            for (int k = 0; k < NB; ++k) {
                total[static_cast<size_t>(k)] += hist[static_cast<size_t>(ch) * NB + k];
            }
        }
        for (const long long v : total) {
            nonAir += v;
        }
        const long long want = std::max<long long>(1, nonAir / 200);
        long long acc = 0;
        int kb = NB - 1;
        for (; kb > 0; --kb) {
            acc += total[static_cast<size_t>(kb)];
            if (acc >= want) {
                break;
            }
        }
        const float brightLevel = vAir + static_cast<float>(kb) / binScale;
        for (Tile& t : tiles) {
            int lo[3], hi[3];
            for (int c = 0; c < 3; ++c) {
                lo[c] = std::max(0, t.s[c]);
                hi[c] = std::min(g.S[c], t.s[c] + P[c]);
            }
            long long cnt = 0;
#pragma omp parallel for reduction(+ : cnt) schedule(static)
            for (int o2 = lo[2]; o2 < hi[2]; ++o2) {
                for (int o1 = lo[1]; o1 < hi[1]; ++o1) {
                    const long long base = (o2 - R.hlo[2]) * R.stride[2] + (o1 - R.hlo[1]) * R.stride[1];
                    for (int o0 = lo[0]; o0 < hi[0]; ++o0) {
                        cnt += R.v[static_cast<size_t>(base + (o0 - R.hlo[0]) * R.stride[0])] >= brightLevel ? 1 : 0;
                    }
                }
            }
            t.bright = cnt;
        }
    }
    m->timing.brightS += nowSeconds() - br0;

    // Which tile runs next, from the tiles absorbed so far.
    const int upT = mi.labelUpperTeeth, loT = mi.labelLowerTeeth;
    const double voxMm3 = g.voxelMm3();
    int margin[3];
    for (int c = 0; c < 3; ++c) {
        margin[c] = static_cast<int>(std::ceil(opt.growMarginMm / g.step[c]));
    }
    const long long seedVox = static_cast<long long>(std::ceil(opt.seedMm3 / voxMm3));
    const long long speckVox = static_cast<long long>(std::ceil(20.0 / voxMm3));  // smaller: no growing
    std::vector<char> required(static_cast<size_t>(nT), 0);
    long long teethFound = 0, brightestTeeth = 0;
    auto pickNext = [&]() -> int {
        if (!opt.grow) {
            for (int t = 0; t < nT; ++t) {
                if (!tiles[static_cast<size_t>(t)].done) {
                    return t;
                }
            }
            return -1;
        }
        if (teethFound >= seedVox) {
            for (int t = 0; t < nT; ++t) {
                const Tile& u = tiles[static_cast<size_t>(t)];
                if (!u.done && (required[static_cast<size_t>(t)] != 0 ||
                                (brightestTeeth > 0 && u.bright >= opt.brightShare * brightestTeeth))) {
                    return t;
                }
            }
            return -1;
        }
        // Still looking for the teeth: brightest first; with too few teeth in
        // all the bright tiles, every remaining tile, as the full pass.
        int best = -1;
        for (int t = 0; t < nT; ++t) {
            const Tile& u = tiles[static_cast<size_t>(t)];
            if (!u.done && u.bright > 0 && (best < 0 || u.bright > tiles[static_cast<size_t>(best)].bright)) {
                best = t;
            }
        }
        if (best >= 0) {
            return best;
        }
        for (int t = 0; t < nT; ++t) {
            if (!tiles[static_cast<size_t>(t)].done) {
                return t;
            }
        }
        return -1;
    };

    // Labels of a finished tile: counts per main-grid cell, its teeth and
    // their box, and the neighbours those teeth come close to.
    const int* Pt = mi.patch;
    const size_t pv = m->patchVoxels;
    std::vector<uint8_t> lab(pv);
    auto absorb = [&](Tile& t, const float* logits) {
        std::vector<int> canon[3];
        for (int d = 0; d < 3; ++d) {
            const int c = mi.tensorToLps[d];
            canon[d].resize(static_cast<size_t>(Pt[d]));
            for (int q = 0; q < Pt[d]; ++q) {
                const int o = t.s[c] + q;
                canon[d][static_cast<size_t>(q)] = (o >= 0 && o < g.S[c]) ? o : -1;
            }
        }
#pragma omp parallel for schedule(static)
        for (int q0 = 0; q0 < Pt[0]; ++q0) {
            for (int q1 = 0; q1 < Pt[1]; ++q1) {
                const size_t row = (static_cast<size_t>(q0) * Pt[1] + q1) * Pt[2];
                for (int q2 = 0; q2 < Pt[2]; ++q2) {
                    const size_t q = row + q2;
                    int best = 0;
                    float bv = logits[q];
                    for (int ch = 1; ch < C; ++ch) {
                        const float x = logits[static_cast<size_t>(ch) * pv + q];
                        if (x > bv) {
                            bv = x;
                            best = ch;
                        }
                    }
                    lab[q] = static_cast<uint8_t>(best);
                }
            }
        }
        for (int q0 = 0; q0 < Pt[0]; ++q0) {
            const int o0 = canon[0][static_cast<size_t>(q0)];
            if (o0 < 0) {
                continue;
            }
            for (int q1 = 0; q1 < Pt[1]; ++q1) {
                const int o1 = canon[1][static_cast<size_t>(q1)];
                if (o1 < 0) {
                    continue;
                }
                for (int q2 = 0; q2 < Pt[2]; ++q2) {
                    const int o2 = canon[2][static_cast<size_t>(q2)];
                    if (o2 < 0) {
                        continue;
                    }
                    const int l = lab[(static_cast<size_t>(q0) * Pt[1] + q1) * Pt[2] + q2];
                    if (l < 1 || l > 4) {
                        continue;
                    }
                    int o[3];
                    o[mi.tensorToLps[0]] = o0;
                    o[mi.tensorToLps[1]] = o1;
                    o[mi.tensorToLps[2]] = o2;
                    const size_t cell = (static_cast<size_t>(cellOf[2][static_cast<size_t>(o[2])]) * out.n[1] +
                                         cellOf[1][static_cast<size_t>(o[1])]) * out.n[0] +
                                        cellOf[0][static_cast<size_t>(o[0])];
                    ++out.counts[l][cell];
                    if (l == upT || l == loT) {
                        ++t.teeth;
                        for (int c = 0; c < 3; ++c) {
                            t.tlo[c] = std::min(t.tlo[c], o[c]);
                            t.thi[c] = std::max(t.thi[c], o[c]);
                        }
                    }
                }
            }
        }
        teethFound += t.teeth;
        if (opt.grow && t.teeth >= speckVox) {
            brightestTeeth = std::max(brightestTeeth, t.bright);
            for (int u = 0; u < nT; ++u) {
                const Tile& w = tiles[static_cast<size_t>(u)];
                // ("near" is a Windows macro, hence the other name.)
                bool reached = !w.done;
                for (int c = 0; c < 3 && reached; ++c) {
                    reached = w.s[c] <= t.thi[c] + margin[c] && w.s[c] + P[c] - 1 >= t.tlo[c] - margin[c];
                }
                if (reached) {
                    required[static_cast<size_t>(u)] = 1;
                }
            }
        }
    };

    // While the AI runs one tile (its own thread, one Run at a time), the
    // tile before it is absorbed and the next one's input is filled. The next
    // tile is chosen from the tiles absorbed so far, so the choice never
    // depends on timing; counts are integers, so the order does not matter.
    std::vector<float> inBuf[2], outBuf[2];
    for (int b = 0; b < 2; ++b) {
        inBuf[b].resize(pv);
        outBuf[b].resize(pv * static_cast<size_t>(C));
    }
    int reported = 0;
    bool stop = false;
    auto tick = [&]() {
        ++reported;
        if (progress && !progress(std::min(1.0, static_cast<double>(reported) / static_cast<double>(nT)),
                                  "AI localisation, tile " + std::to_string(reported) + " of " +
                                      std::to_string(nT))) {
            stop = true;
        }
    };
    auto nextInput = [&](int b) -> int {
        while (!stop) {
            const int t = pickNext();
            if (t < 0) {
                return -1;
            }
            tiles[static_cast<size_t>(t)].done = true;
            if (fillTileInput(mi, g, R, tiles[static_cast<size_t>(t)].s, inBuf[b].data())) {
                return t;
            }
            tick();
        }
        return -1;
    };
    const double loop0 = nowSeconds();
    int buf = 0, prev = -1;
    int cur = nextInput(buf);
    while (!stop) {
        if (cur < 0) {
            // Nothing running: absorb the last tile; its teeth may ask for more.
            if (prev < 0) {
                break;
            }
            absorb(tiles[static_cast<size_t>(prev)], outBuf[1 - buf].data());
            prev = -1;
            tick();
            cur = nextInput(buf);
            continue;
        }
        const int b = buf;
        std::string runErr;
        std::future<bool> run = std::async(std::launch::async, [this, b, cancel, &inBuf, &outBuf, &runErr]() {
            return m->runTile(inBuf[b].data(), outBuf[b].data(), cancel, &runErr);
        });
        ++out.tilesRun;
        if (prev >= 0) {
            absorb(tiles[static_cast<size_t>(prev)], outBuf[1 - b].data());
            tick();
        }
        const int next = nextInput(1 - b);
        const double w0 = nowSeconds();
        const bool ok = run.get();
        m->timing.waitS += nowSeconds() - w0;
        if (!ok) {
            *error = runErr;
            return false;
        }
        ++m->timing.tilesRun;
        prev = cur;
        cur = next;
        buf = 1 - b;
    }
    m->timing.loopS += nowSeconds() - loop0;
    if (stop) {
        *error = "Cancelled.";
        return false;
    }
    return true;
}

int DentalSegmenter::localiseCentred(const CbctVolume& vol, const CanonicalGrid& g, const LocateOptions& opt,
                                     const std::vector<int> cellOf[3], LocalisationResult& out,
                                     const Progress& progress, const std::atomic<bool>* cancel,
                                     std::string* error) {
    const ModelInfo& mi = m->mi;
    const int C = mi.numClasses;
    int P[3];
    for (int c = 0; c < 3; ++c) {
        P[c] = mi.patchLps[c];
    }
    auto clampStart = [&](int c, double v) {
        const int S = g.S[c];
        return S <= P[c] ? -((P[c] - S) / 2) : std::clamp(static_cast<int>(std::lround(v)), 0, S - P[c]);
    };

    // 1. Bright voxels - the top 0.5 % of the non-air values, as in the grid
    //    pass - of the stored scan, every second voxel per axis, counted on
    //    cells of CELL canonical voxels. Nothing is resampled here.
    const double br0 = nowSeconds();
    constexpr int CELL = 4, NB = 1024, STEP = 2;
    const int* dims = vol.dims();
    int nc[3], canonOfIndex[3];
    for (int c = 0; c < 3; ++c) {
        nc[c] = (g.S[c] + CELL - 1) / CELL;
        canonOfIndex[g.axisOf[c]] = c;
    }
    std::vector<int> cellOfIdx[3];
    for (int a = 0; a < 3; ++a) {
        const int c = canonOfIndex[a];
        cellOfIdx[a].resize(static_cast<size_t>(dims[a]));
        for (int i = 0; i < dims[a]; ++i) {
            const double o = (i - g.canonToIndex.b[a]) / g.canonToIndex.A(a, c);
            cellOfIdx[a][static_cast<size_t>(i)] =
                std::clamp(static_cast<int>(std::floor((o + 0.5) / CELL)), 0, nc[c] - 1);
        }
    }
    const double lo = mi.clipLow, hi = mi.clipHigh;
    const double binScale = NB / std::max(1e-6, hi - lo);
    std::vector<long long> hist(NB, 0);
#pragma omp parallel
    {
        std::vector<long long> h(NB, 0);
        std::vector<float> row(static_cast<size_t>(dims[0]));
#pragma omp for schedule(dynamic, 2)
        for (int k = 0; k < dims[2]; k += STEP) {
            for (int j = 0; j < dims[1]; j += STEP) {
                vol.readRow(j, k, 0, dims[0] - 1, row.data());
                for (int i = 0; i < dims[0]; i += STEP) {
                    const double x = row[static_cast<size_t>(i)];
                    if (x > lo) {
                        ++h[static_cast<size_t>(std::clamp(static_cast<int>((std::min(x, hi) - lo) * binScale), 0, NB - 1))];
                    }
                }
            }
        }
#pragma omp critical
        {
            for (int b = 0; b < NB; ++b) {
                hist[static_cast<size_t>(b)] += h[static_cast<size_t>(b)];
            }
        }
    }
    long long nonAir = 0;
    for (const long long v : hist) {
        nonAir += v;
    }
    if (nonAir == 0) {
        out.note = "no tissue values in the scan";
        return 0;
    }
    const long long want = std::max<long long>(1, nonAir / 200);
    long long acc = 0;
    int kb = NB - 1;
    for (; kb > 0; --kb) {
        acc += hist[static_cast<size_t>(kb)];
        if (acc >= want) {
            break;
        }
    }
    const float brightLevel = static_cast<float>(lo + kb / binScale);
    const size_t ncells = static_cast<size_t>(nc[0]) * nc[1] * nc[2];
    std::vector<uint32_t> bc(ncells, 0);
#pragma omp parallel
    {
        std::vector<float> row(static_cast<size_t>(dims[0]));
#pragma omp for schedule(dynamic, 2)
        for (int k = 0; k < dims[2]; k += STEP) {
            for (int j = 0; j < dims[1]; j += STEP) {
                vol.readRow(j, k, 0, dims[0] - 1, row.data());
                int cc[3];
                cc[canonOfIndex[1]] = cellOfIdx[1][static_cast<size_t>(j)];
                cc[canonOfIndex[2]] = cellOfIdx[2][static_cast<size_t>(k)];
                for (int i = 0; i < dims[0]; i += STEP) {
                    if (row[static_cast<size_t>(i)] >= brightLevel) {
                        cc[canonOfIndex[0]] = cellOfIdx[0][static_cast<size_t>(i)];
                        const size_t q = (static_cast<size_t>(cc[2]) * nc[1] + cc[1]) * nc[0] + cc[0];
#pragma omp atomic
                        ++bc[q];
                    }
                }
            }
        }
    }
    // The tile-sized window with the most bright voxels (summed-area table),
    // then the tile centred on the bright voxels inside it.
    int wc[3];
    for (int c = 0; c < 3; ++c) {
        wc[c] = std::clamp(P[c] / CELL, 1, nc[c]);
    }
    const size_t sx = static_cast<size_t>(nc[0]) + 1, sy = static_cast<size_t>(nc[1]) + 1;
    std::vector<long long> sat(sx * sy * (static_cast<size_t>(nc[2]) + 1), 0);
    auto at = [&](int x, int y, int z) -> long long& { return sat[(static_cast<size_t>(z) * sy + y) * sx + x]; };
    for (int z = 1; z <= nc[2]; ++z) {
        for (int y = 1; y <= nc[1]; ++y) {
            for (int x = 1; x <= nc[0]; ++x) {
                at(x, y, z) = static_cast<long long>(bc[(static_cast<size_t>(z - 1) * nc[1] + (y - 1)) * nc[0] + (x - 1)]) +
                              at(x - 1, y, z) + at(x, y - 1, z) + at(x, y, z - 1) - at(x - 1, y - 1, z) -
                              at(x - 1, y, z - 1) - at(x, y - 1, z - 1) + at(x - 1, y - 1, z - 1);
            }
        }
    }
    long long best = -1;
    int bw[3] = {0, 0, 0};
    for (int z = 0; z + wc[2] <= nc[2]; ++z) {
        for (int y = 0; y + wc[1] <= nc[1]; ++y) {
            for (int x = 0; x + wc[0] <= nc[0]; ++x) {
                const int X = x + wc[0], Y = y + wc[1], Z = z + wc[2];
                const long long s = at(X, Y, Z) - at(x, Y, Z) - at(X, y, Z) - at(X, Y, z) + at(x, y, Z) +
                                    at(x, Y, z) + at(X, y, z) - at(x, y, z);
                if (s > best) {
                    best = s;
                    bw[0] = x;
                    bw[1] = y;
                    bw[2] = z;
                }
            }
        }
    }
    if (best <= 0) {
        out.note = "no bright voxels";
        return 0;
    }
    double cw = 0.0, cs[3] = {0.0, 0.0, 0.0};
    for (int z = bw[2]; z < bw[2] + wc[2]; ++z) {
        for (int y = bw[1]; y < bw[1] + wc[1]; ++y) {
            for (int x = bw[0]; x < bw[0] + wc[0]; ++x) {
                const double w = bc[(static_cast<size_t>(z) * nc[1] + y) * nc[0] + x];
                cw += w;
                cs[0] += w * (x + 0.5);
                cs[1] += w * (y + 0.5);
                cs[2] += w * (z + 0.5);
            }
        }
    }
    std::vector<int> starts[3];
    for (int c = 0; c < 3; ++c) {
        starts[c].push_back(clampStart(c, cs[c] / cw * CELL - 0.5 * P[c]));
    }
    m->timing.brightS += nowSeconds() - br0;

    // 2. Rounds: run the tiles, find the teeth (specks dropped), and lay the
    //    tiles out again over the teeth plus the margin wherever the teeth come
    //    closer than that to the tiles' faces. Tiles already run are reused.
    const int upT = mi.labelUpperTeeth, loT = mi.labelLowerTeeth;
    const double voxMm3 = g.voxelMm3();
    const long long speckVox = static_cast<long long>(std::ceil(20.0 / voxMm3));
    int margin[3];
    for (int c = 0; c < 3; ++c) {
        margin[c] = static_cast<int>(std::ceil(opt.centredMarginMm / g.step[c]));
    }
    // Up to kSearch moves while looking for the teeth, then up to 4 rounds of
    // laying the tiles over them.
    constexpr int kSearch = 3, kRounds = kSearch + 4;
    const long long acceptVox =
        static_cast<long long>(std::ceil(std::min(opt.seedMm3, opt.centredAcceptMm3) / voxMm3));
    bool found = false;
    int searches = 0;
    const int run0 = m->timing.tilesRun;
    TileCache cache;
    BoxLogits box;
    std::vector<uint8_t> lab;
    for (int round = 0; round < kRounds; ++round) {
        std::vector<std::array<int, 3>> tiles;
        for (int tz : starts[2]) {
            for (int ty : starts[1]) {
                for (int tx : starts[0]) {
                    tiles.push_back({tx, ty, tz});
                }
            }
        }
        const Progress inner = [&](double f, const std::string& s) {
            return !progress || progress(std::min(1.0, (round + f) / 3.0), s);
        };
        if (!computeTiles(vol, g, tiles, box, inner, cancel, error, &cache)) {
            return -1;
        }
        const int bn[3] = {box.dim(0), box.dim(1), box.dim(2)};
        const size_t V = box.voxels();
        lab.assign(V, 0);
        std::vector<uint8_t> teeth(V, 0);
#pragma omp parallel for schedule(static)
        for (long long v = 0; v < static_cast<long long>(V); ++v) {
            int b = 0;
            float bv = box.logits[static_cast<size_t>(v)];
            for (int ch = 1; ch < C; ++ch) {
                const float x = box.logits[static_cast<size_t>(ch) * V + static_cast<size_t>(v)];
                if (x > bv) {
                    bv = x;
                    b = ch;
                }
            }
            lab[static_cast<size_t>(v)] = static_cast<uint8_t>(b);
            teeth[static_cast<size_t>(v)] = (b == upT || b == loT) ? 1 : 0;
        }
        std::vector<int32_t> comp;
        std::vector<int64_t> sizes;
        vol::components6(teeth, bn, comp, sizes);
        long long kept = 0;
        int tlo[3] = {g.S[0], g.S[1], g.S[2]}, thi[3] = {-1, -1, -1};
        for (int z = 0; z < bn[2]; ++z) {
            for (int y = 0; y < bn[1]; ++y) {
                for (int x = 0; x < bn[0]; ++x) {
                    const int32_t k = comp[(static_cast<size_t>(z) * bn[1] + y) * bn[0] + x];
                    if (k <= 0 || sizes[static_cast<size_t>(k)] < speckVox) {
                        continue;
                    }
                    ++kept;
                    const int o[3] = {x + box.lo[0], y + box.lo[1], z + box.lo[2]};
                    for (int c = 0; c < 3; ++c) {
                        tlo[c] = std::min(tlo[c], o[c]);
                        thi[c] = std::max(thi[c], o[c]);
                    }
                }
            }
        }
        // Still looking for the teeth: a tile with at least acceptVox of them
        // is the start. Otherwise the next tile moves towards them: onto the
        // teeth it found, else to the bottom of the upper skull (the teeth hang
        // from it; the densest voxels of a large scan are often the skull
        // base) or to the top of the mandible (the teeth sit on it).
        if (!found) {
            if (kept >= acceptVox) {
                found = true;
            } else {
                std::ostringstream s;
                s << std::fixed << std::setprecision(1) << "search tile " << searches + 1 << " held "
                  << kept * voxMm3 / 1000.0 << " cm3 of teeth";
                if (searches >= kSearch) {
                    out.note = s.str() + ", search ended";
                    return 0;
                }
                double cen[3] = {0.0, 0.0, 0.0};
                if (kept > 0) {
                    for (int c = 0; c < 3; ++c) {
                        cen[c] = 0.5 * (tlo[c] + thi[c]);
                    }
                } else {
                    long long n1 = 0, n2 = 0;
                    int z1 = 1 << 30, z2 = -1;
                    for (int z = 0; z < bn[2]; ++z) {
                        for (size_t v = static_cast<size_t>(z) * bn[1] * bn[0], e = v + static_cast<size_t>(bn[1]) * bn[0];
                             v < e; ++v) {
                            if (lab[v] == mi.labelUpperSkull) {
                                ++n1;
                                z1 = std::min(z1, z + box.lo[2]);
                            } else if (lab[v] == mi.labelMandible) {
                                ++n2;
                                z2 = std::max(z2, z + box.lo[2]);
                            }
                        }
                    }
                    const long long minBone = static_cast<long long>(std::ceil(5000.0 / voxMm3));
                    const int lbl = n1 >= minBone ? mi.labelUpperSkull : (n2 >= minBone ? mi.labelMandible : -1);
                    if (lbl < 0) {
                        out.note = s.str() + " and no jaw bone";
                        return 0;
                    }
                    // The bone's lowest (upper skull) or highest (mandible) 15 mm.
                    const int zref = lbl == mi.labelUpperSkull ? z1 : z2;
                    const int band = static_cast<int>(std::ceil(15.0 / g.step[2]));
                    double w = 0.0;
                    for (int z = 0; z < bn[2]; ++z) {
                        if (std::abs(z + box.lo[2] - zref) > band) {
                            continue;
                        }
                        for (int y = 0; y < bn[1]; ++y) {
                            for (int x = 0; x < bn[0]; ++x) {
                                if (lab[(static_cast<size_t>(z) * bn[1] + y) * bn[0] + x] == lbl) {
                                    cen[0] += x + box.lo[0];
                                    cen[1] += y + box.lo[1];
                                    w += 1.0;
                                }
                            }
                        }
                    }
                    cen[0] /= std::max(1.0, w);
                    cen[1] /= std::max(1.0, w);
                    cen[2] = zref;
                }
                bool moved = false;
                for (int c = 0; c < 3; ++c) {
                    const std::vector<int> ns{clampStart(c, cen[c] - 0.5 * P[c])};
                    moved = moved || ns != starts[c];
                    starts[c] = ns;
                }
                if (!moved) {
                    out.note = s.str() + ", search stopped at the scan's edge";
                    return 0;
                }
                ++searches;
                continue;
            }
        }
        bool changed = false;
        for (int c = 0; c < 3 && round + 1 < kRounds; ++c) {
            const int S = g.S[c];
            if (S <= P[c]) {
                continue;  // one tile spans this axis
            }
            const int ulo = std::max(0, starts[c].front()), uhi = std::min(S, starts[c].back() + P[c]);
            const int elo = std::max(0, tlo[c] - margin[c]), ehi = std::min(S, thi[c] + 1 + margin[c]);
            if (elo >= ulo && ehi <= uhi) {
                continue;
            }
            const int ext = ehi - elo;
            const int n = ext <= P[c] ? 1 : 1 + static_cast<int>(std::ceil((ext - P[c]) / (0.75 * P[c])));
            std::vector<int> ns;
            for (int k = 0; k < n; ++k) {
                ns.push_back(clampStart(c, n == 1 ? 0.5 * (elo + ehi) - 0.5 * P[c]
                                                  : elo + k * static_cast<double>(ext - P[c]) / (n - 1)));
            }
            std::sort(ns.begin(), ns.end());
            ns.erase(std::unique(ns.begin(), ns.end()), ns.end());
            if (ns != starts[c]) {
                starts[c] = ns;
                changed = true;
            }
        }
        if (!changed) {
            break;
        }
    }

    if (!found) {
        out.note = "no teeth found";
        return 0;
    }

    // 3. Label counts per main-grid cell, as the grid pass gives them.
    for (int z = 0; z < box.dim(2); ++z) {
        const size_t cz = static_cast<size_t>(cellOf[2][static_cast<size_t>(z + box.lo[2])]);
        for (int y = 0; y < box.dim(1); ++y) {
            const size_t cy = static_cast<size_t>(cellOf[1][static_cast<size_t>(y + box.lo[1])]);
            for (int x = 0; x < box.dim(0); ++x) {
                const int l = lab[(static_cast<size_t>(z) * box.dim(1) + y) * box.dim(0) + x];
                if (l >= 1 && l <= 4) {
                    const size_t cell =
                        (cz * out.n[1] + cy) * out.n[0] + static_cast<size_t>(cellOf[0][static_cast<size_t>(x + box.lo[0])]);
                    ++out.counts[l][cell];
                }
            }
        }
    }
    out.centred = true;
    out.tilesRun = m->timing.tilesRun - run0;
    return 1;
}

}  // namespace ImageRegistration
