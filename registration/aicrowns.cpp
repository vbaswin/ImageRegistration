#include "aicrowns.h"

#include <vtkCellArray.h>
#include <vtkFlyingEdges3D.h>
#include <vtkImageData.h>
#include <vtkNew.h>
#include <vtkPoints.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>

#include <Eigen/Dense>

#include "cbctvolume.h"
#include "volumeops.h"

namespace ImageRegistration {
namespace {

using rm::V3;

constexpr double kPi = 3.14159265358979323846;

std::string fixed(double v, int prec) {
    std::ostringstream s;
    s << std::fixed << std::setprecision(prec) << v;
    return s.str();
}

// Nearest-voxel stored value at an LPS point; false outside the volume.
bool valueAt(const CbctVolume& vol, const V3& lps, float& value) {
    const V3 f = vol.lpsToIndex().apply(lps);
    int c[3];
    for (int a = 0; a < 3; ++a) {
        c[a] = static_cast<int>(std::lround(f[a]));
        if (c[a] < 0 || c[a] >= vol.dims()[a]) {
            return false;
        }
    }
    vol.readRow(c[1], c[2], c[0], c[0], &value);
    return true;
}

double angleDeg(const V3& a, const V3& b) {
    return std::acos(std::clamp(rm::dot(rm::normalized(a), rm::normalized(b)), -1.0, 1.0)) * 180.0 / kPi;
}

}  // namespace

bool AiCrowns::onCrownTop(const V3& lps) const {
    if (dShell2.empty()) {
        return false;
    }
    const V3 c = lpsToCanon.apply(lps);
    int x[3];
    for (int a = 0; a < 3; ++a) {
        x[a] = static_cast<int>(std::lround(c[a])) - lo[a];
        if (x[a] < 0 || x[a] >= n[a]) {
            return false;
        }
    }
    const size_t i = (static_cast<size_t>(x[2]) * n[1] + x[1]) * n[0] + x[0];
    const float d = dShell2[i];
    if (d > static_cast<float>(shellMm * shellMm)) {
        return false;
    }
    // Exactly the band the STL is trimmed to: at most depthMaxMm below the
    // local top along the occlusal normal (a little above it is fine: the
    // scan's surface can sit just outside the AI's tooth voxels).
    if (!envelope.empty()) {
        const V3 dd = lps - frameOrigin;
        const int a = static_cast<int>(std::floor((rm::dot(dd, frameE1) - envU0) / envCell));
        const int b = static_cast<int>(std::floor((rm::dot(dd, frameE2) - envV0) / envCell));
        if (a < 0 || a >= envNu || b < 0 || b >= envNv) {
            return false;
        }
        const float top = envelope[static_cast<size_t>(b) * static_cast<size_t>(envNu) + static_cast<size_t>(a)];
        if (top < -1e29f) {
            return false;
        }
        const double depth = static_cast<double>(top) - rm::dot(dd, upLps);
        if (depth > depthMaxMm || depth < -1.5) {
            return false;
        }
    }
    return dOther2.empty() || d < dOther2[i];
}

AiCrowns buildAiCrowns(const CbctVolume& vol, const CanonicalGrid& grid, const BoxLogits& box, const ModelInfo& mi,
                       const CrownLabels& L, const CrownTopParams& p) {
    AiCrowns out;
    out.shellMm = p.shellMm;
    out.lpsToCanon = grid.lpsToCanon;
    for (int a = 0; a < 3; ++a) {
        out.lo[a] = box.lo[a];
        out.n[a] = box.dim(a);
    }
    const int nx = out.n[0], ny = out.n[1];
    const size_t N = box.voxels();
    const double vox = grid.voxelMm3();
    auto fail = [&out](const std::string& e) -> AiCrowns {
        out.ok = false;
        out.error = e;
        return out;
    };
    const int maxLabel = std::max(L.ownTeeth, std::max(L.otherTeeth, L.ownBone));
    if (N == 0 || box.C <= maxLabel || box.logits.size() != N * static_cast<size_t>(box.C)) {
        return fail("The AI box is empty.");
    }

    // ---- 1. Labels: argmax of the averaged logits ----
    std::vector<uint8_t> lab(N, 0);
    const long long NN = static_cast<long long>(N);
#pragma omp parallel for schedule(static)
    for (long long ii = 0; ii < NN; ++ii) {
        const size_t i = static_cast<size_t>(ii);
        int best = 0;
        float bv = box.logits[i];
        for (int c = 1; c < box.C; ++c) {
            const float v = box.logits[static_cast<size_t>(c) * N + i];
            if (v > bv) {
                bv = v;
                best = c;
            }
        }
        lab[i] = static_cast<uint8_t>(best);
    }
    auto lpsOf = [&](size_t i) {
        const int x = static_cast<int>(i % static_cast<size_t>(nx));
        const int y = static_cast<int>((i / static_cast<size_t>(nx)) % static_cast<size_t>(ny));
        const int z = static_cast<int>(i / (static_cast<size_t>(nx) * static_cast<size_t>(ny)));
        return grid.canonToLps.apply(V3(x + box.lo[0], y + box.lo[1], z + box.lo[2]));
    };
    // Every label's volume and mean height, before anything can fail.
    {
        double w[8] = {0, 0, 0, 0, 0, 0, 0, 0}, sz[8] = {0, 0, 0, 0, 0, 0, 0, 0};
        for (size_t i = 0; i < N; ++i) {
            const int l = lab[i];
            if (l > 0 && l < 8) {
                w[l] += 1.0;
                sz[l] += lpsOf(i).z;
            }
        }
        for (int l = 0; l < 8; ++l) {
            out.labelMm3[l] = w[l] * vox;
            out.labelS[l] = w[l] > 0.0 ? sz[l] / w[l] : 0.0;
        }
    }

    // ---- 2. The chosen jaw's teeth, without islands ----
    std::vector<uint8_t> T(N, 0);
    for (size_t i = 0; i < N; ++i) {
        T[i] = (lab[i] == L.ownTeeth || (L.bothToothLabels && lab[i] == L.otherTeeth)) ? 1 : 0;
    }
    {
        std::vector<int32_t> comp;
        std::vector<int64_t> sizes;
        const int K = vol::components6(T, out.n, comp, sizes);
        const double minVox = mi.minIslandMm3 / vox;
        int dropped = 0;
        for (int k = 1; k <= K; ++k) {
            dropped += static_cast<double>(sizes[static_cast<size_t>(k)]) < minVox ? 1 : 0;
        }
        for (size_t i = 0; i < N; ++i) {
            if (comp[i] > 0 && static_cast<double>(sizes[static_cast<size_t>(comp[i])]) < minVox) {
                T[i] = 0;
            }
        }
        if (dropped > 0) {
            out.notes.push_back("Dropped " + std::to_string(dropped) + " tooth islands under " +
                                fixed(mi.minIslandMm3, 0) + " mm3.");
        }
    }
    std::vector<size_t> tv;
    for (size_t i = 0; i < N; ++i) {
        if (T[i]) {
            tv.push_back(i);
        }
    }
    out.teethMm3 = static_cast<double>(tv.size()) * vox;
    if (out.teethMm3 < p.minCrownTopMm3) {
        return fail("The AI found too little of the " + L.jawName + " teeth in this scan (" + fixed(out.teethMm3, 0) +
                    " mm3).");
    }

    // ---- 3. Occlusal up: from the tooth voxels at the jaw's own bone (roots)
    //         to those clear of it (crowns). Both sets span the arch, so their
    //         sideways offsets cancel. ----
    V3 up = rm::normalized(L.upPrior);
    {
        std::vector<uint8_t> bone(N, 0);
        size_t nb = 0;
        for (size_t i = 0; i < N; ++i) {
            bone[i] = lab[i] == L.ownBone ? 1 : 0;
            nb += bone[i];
        }
        V3 crown, root;
        double nc = 0.0, nr = 0.0;
        if (nb > 0) {
            std::vector<float> dB;
            vol::distanceSquared(bone, out.n, grid.step, dB);
            for (size_t i : tv) {
                if (dB[i] >= 4.0f) {  // >= 2 mm from the bone
                    crown = crown + lpsOf(i);
                    nc += 1.0;
                } else if (dB[i] <= 1.0f) {  // within 1 mm
                    root = root + lpsOf(i);
                    nr += 1.0;
                }
            }
        }
        const double minVoxels = 50.0 / vox;  // 50 mm3 each
        if (nc >= minVoxels && nr >= minVoxels) {
            const V3 u = rm::normalized((1.0 / nc) * crown - (1.0 / nr) * root);
            const double ang = angleDeg(u, up);
            if (ang <= 70.0) {
                up = u;
            } else {
                out.notes.push_back("The roots-to-crowns direction is " + fixed(ang, 0) +
                                    " deg from the patient axis; the patient axis is used.");
            }
        } else {
            out.notes.push_back("Too little of the jaw's own bone next to the teeth; occlusal-up is the patient axis.");
        }
    }
    // ---- 4. Crown top: within crownDepthMm of the local top, along the
    //         occlusal-plane normal ----
    // The roots-to-crowns direction above only starts it. The band is measured
    // along the normal of the plane through the teeth's top points (cusp tips,
    // incisal edges), which is how the STL is levelled, so both bands get the
    // same depth and tilt. With the roots-to-crowns direction (5.4 deg off on
    // AJAY lower) the CBCT band ran to 13 mm at the front teeth against 7 mm
    // on the trimmed STL.
    std::vector<V3> tp(tv.size());
    V3 origin;
    for (size_t q = 0; q < tv.size(); ++q) {
        tp[q] = lpsOf(tv[q]);
        origin = origin + tp[q];
    }
    origin = (1.0 / static_cast<double>(tv.size())) * origin;
    const double cell = 0.5;  // mm, in the occlusal plane
    const float kNone = -std::numeric_limits<float>::max();
    std::vector<double> ph(tv.size());
    std::vector<size_t> cellOf(tv.size());
    std::vector<float> env;
    V3 e1, e2;
    double u0 = 0.0, v0 = 0.0;
    int nu = 0, nv = 0;
    // Heights along `upv` and the local top: the highest tooth point within
    // topRadiusMm. The grid reaches past the teeth so that the surface points
    // just outside them still find their local top.
    auto envelope = [&](const V3& upv) {
        const V3 helper = std::fabs(upv.x) < 0.9 ? V3(1.0, 0.0, 0.0) : V3(0.0, 1.0, 0.0);
        e1 = rm::normalized(rm::cross(upv, helper));
        e2 = rm::cross(upv, e1);
        std::vector<double> pu(tv.size()), pv(tv.size());
        double umin = 1e300, umax = -1e300, vmin = 1e300, vmax = -1e300;
        for (size_t q = 0; q < tv.size(); ++q) {
            const V3 d = tp[q] - origin;
            pu[q] = rm::dot(d, e1);
            pv[q] = rm::dot(d, e2);
            ph[q] = rm::dot(d, upv);
            umin = std::min(umin, pu[q]);
            umax = std::max(umax, pu[q]);
            vmin = std::min(vmin, pv[q]);
            vmax = std::max(vmax, pv[q]);
        }
        const double pad = p.topRadiusMm + 1.0;
        u0 = umin - pad;
        v0 = vmin - pad;
        nu = static_cast<int>(std::floor((umax + pad - u0) / cell)) + 1;
        nv = static_cast<int>(std::floor((vmax + pad - v0) / cell)) + 1;
        std::vector<float> top(static_cast<size_t>(nu) * static_cast<size_t>(nv), kNone);
        for (size_t q = 0; q < tv.size(); ++q) {
            const int a = std::clamp(static_cast<int>(std::floor((pu[q] - u0) / cell)), 0, nu - 1);
            const int b = std::clamp(static_cast<int>(std::floor((pv[q] - v0) / cell)), 0, nv - 1);
            cellOf[q] = static_cast<size_t>(b) * static_cast<size_t>(nu) + static_cast<size_t>(a);
            top[cellOf[q]] = std::max(top[cellOf[q]], static_cast<float>(ph[q]));
        }
        const int R = static_cast<int>(std::ceil(p.topRadiusMm / cell));
        std::vector<std::pair<int, int>> off;
        for (int db = -R; db <= R; ++db) {
            for (int da = -R; da <= R; ++da) {
                if (static_cast<double>(da * da + db * db) * cell * cell <= p.topRadiusMm * p.topRadiusMm) {
                    off.emplace_back(da, db);
                }
            }
        }
        const int nOff = static_cast<int>(off.size());
        env.assign(top.size(), kNone);
        for (int b = 0; b < nv; ++b) {
            for (int a = 0; a < nu; ++a) {
                float m = kNone;
                for (int o = 0; o < nOff; ++o) {
                    const int aa = a + off[static_cast<size_t>(o)].first;
                    const int bb = b + off[static_cast<size_t>(o)].second;
                    if (aa >= 0 && aa < nu && bb >= 0 && bb < nv) {
                        m = std::max(m, top[static_cast<size_t>(bb) * static_cast<size_t>(nu) + static_cast<size_t>(aa)]);
                    }
                }
                env[static_cast<size_t>(b) * static_cast<size_t>(nu) + static_cast<size_t>(a)] = m;
            }
        }
    };
    V3 occ = up;
    envelope(occ);
    for (int it = 0; it < 2; ++it) {
        // The plane through the points within 0.5 mm of their local top.
        V3 mean;
        double cnt = 0.0;
        for (size_t q = 0; q < tv.size(); ++q) {
            if (ph[q] >= static_cast<double>(env[cellOf[q]]) - 0.5) {
                mean = mean + tp[q];
                cnt += 1.0;
            }
        }
        if (cnt < 50.0) {
            break;
        }
        mean = (1.0 / cnt) * mean;
        Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
        for (size_t q = 0; q < tv.size(); ++q) {
            if (ph[q] >= static_cast<double>(env[cellOf[q]]) - 0.5) {
                const V3 d = tp[q] - mean;
                const Eigen::Vector3d e(d.x, d.y, d.z);
                C += e * e.transpose();
            }
        }
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(C);
        V3 nrm(es.eigenvectors()(0, 0), es.eigenvectors()(1, 0), es.eigenvectors()(2, 0));
        if (rm::dot(nrm, occ) < 0.0) {
            nrm = -nrm;
        }
        nrm = rm::normalized(nrm);
        if (angleDeg(nrm, up) > 30.0) {
            out.notes.push_back("The plane through the crown tops is " + fixed(angleDeg(nrm, up), 0) +
                                " deg from the roots-to-crowns direction; the latter is kept.");
            break;
        }
        occ = nrm;
        envelope(occ);
    }
    out.upLps = occ;
    out.upFromPriorDeg = angleDeg(occ, L.upPrior);
    out.planeFromRootsDeg = angleDeg(occ, up);
    out.frameOrigin = origin;
    out.frameE1 = e1;
    out.frameE2 = e2;
    out.envU0 = u0;
    out.envV0 = v0;
    out.envCell = cell;
    out.envNu = nu;
    out.envNv = nv;
    out.envelope = env;
    out.depthMaxMm = p.crownDepthMm;

    std::vector<uint8_t> CT(N, 0);
    size_t nCT = 0;
    for (size_t q = 0; q < tv.size(); ++q) {
        if (ph[q] >= static_cast<double>(env[cellOf[q]]) - p.crownDepthMm) {
            CT[tv[q]] = 1;
            ++nCT;
        }
    }
    out.crownTopMm3 = static_cast<double>(nCT) * vox;
    if (out.crownTopMm3 < p.minCrownTopMm3) {
        return fail("The " + L.jawName + " crown tops found by the AI are too small (" + fixed(out.crownTopMm3, 0) +
                    " mm3).");
    }

    // ---- 5. Crown-top surface: crown-top voxels with a 6-neighbour that is
    //         not a chosen tooth. The cut at crownDepthMm is not a surface. ----
    std::vector<uint8_t> shell(N, 0);
    out.bbMin = V3(1e300, 1e300, 1e300);
    out.bbMax = V3(-1e300, -1e300, -1e300);
    for (size_t i : tv) {
        if (!CT[i]) {
            continue;
        }
        const int c[3] = {static_cast<int>(i % static_cast<size_t>(nx)),
                          static_cast<int>((i / static_cast<size_t>(nx)) % static_cast<size_t>(ny)),
                          static_cast<int>(i / (static_cast<size_t>(nx) * static_cast<size_t>(ny)))};
        bool outer = false;
        for (int a = 0; a < 3; ++a) {
            for (int s = -1; s <= 1; s += 2) {
                int cc[3] = {c[0], c[1], c[2]};
                cc[a] += s;
                if (cc[a] < 0 || cc[a] >= out.n[a]) {
                    out.touches[2 * a + (s > 0 ? 1 : 0)] = true;
                    continue;
                }
                if (!T[(static_cast<size_t>(cc[2]) * ny + cc[1]) * nx + cc[0]]) {
                    outer = true;
                }
            }
        }
        const V3 pt = lpsOf(i);
        for (int a = 0; a < 3; ++a) {
            out.bbMin[a] = std::min(out.bbMin[a], pt[a]);
            out.bbMax[a] = std::max(out.bbMax[a], pt[a]);
        }
        if (outer) {
            shell[i] = 1;
            out.shellLps.push_back(pt);
        }
    }
    if (out.shellLps.empty()) {
        return fail("The " + L.jawName + " crown tops have no outer surface.");
    }

    // ---- 6. Distances to the crown-top surface and to the other jaw's teeth ----
    vol::distanceSquared(shell, out.n, grid.step, out.dShell2);
    if (!L.bothToothLabels) {
        std::vector<uint8_t> other(N, 0);
        size_t no = 0;
        for (size_t i = 0; i < N; ++i) {
            other[i] = lab[i] == L.otherTeeth ? 1 : 0;
            no += other[i];
        }
        if (no > 0) {
            vol::distanceSquared(other, out.n, grid.step, out.dOther2);
        }
    }

    // ---- 7. The outer-surface level: crown tops >= 0.8 mm inside their
    //         surface against background 0.8-1.6 mm outside it ----
    std::vector<double> inside, outside;
    {
        auto isIn = [&](size_t i) { return CT[i] && out.dShell2[i] >= 0.64f; };
        auto isOut = [&](size_t i) { return lab[i] == 0 && !T[i] && out.dShell2[i] >= 0.64f && out.dShell2[i] <= 2.56f; };
        size_t nIn = 0, nOut = 0;
        for (size_t i = 0; i < N; ++i) {
            nIn += isIn(i) ? 1 : 0;
            nOut += isOut(i) ? 1 : 0;
        }
        const size_t sIn = std::max<size_t>(1, nIn / 40000), sOut = std::max<size_t>(1, nOut / 40000);
        size_t kIn = 0, kOut = 0;
        for (size_t i = 0; i < N; ++i) {
            float h = 0.0f;
            if (isIn(i)) {
                if (kIn++ % sIn == 0 && valueAt(vol, lpsOf(i), h)) {
                    inside.push_back(h);
                }
            } else if (isOut(i)) {
                if (kOut++ % sOut == 0 && valueAt(vol, lpsOf(i), h)) {
                    outside.push_back(h);
                }
            }
        }
    }
    if (inside.size() < 50 || outside.size() < 50) {
        return fail("Too few samples to place the crown surface (" + std::to_string(inside.size()) + " inside, " +
                    std::to_string(outside.size()) + " outside).");
    }
    out.insideValue = rm::medianInPlace(inside);
    out.outsideValue = rm::medianInPlace(outside);
    if (out.insideValue - out.outsideValue < 300.0) {
        return fail("The crowns do not stand out from their surroundings in this scan (" + fixed(out.insideValue, 0) +
                    " inside, " + fixed(out.outsideValue, 0) + " outside).");
    }
    out.level = 0.5 * (out.insideValue + out.outsideValue);

    std::ostringstream s;
    s << std::fixed << std::setprecision(0) << "Crowns (" << L.jawName
      << (L.bothToothLabels ? ", one-jaw scan: both tooth labels" : "") << "): teeth " << out.teethMm3
      << " mm3, crown tops " << out.crownTopMm3 << " mm3 (top " << std::setprecision(1) << p.crownDepthMm
      << " mm), occlusal plane normal " << out.upFromPriorDeg << " deg from the patient axis (" << out.planeFromRootsDeg
      << " deg from roots-to-crowns); surface level "
      << std::setprecision(0) << out.level << " (stored values: crowns " << out.insideValue << ", outside "
      << out.outsideValue << ")";
    out.notes.push_back(s.str());
    out.ok = true;
    return out;
}

vtkSmartPointer<vtkPolyData> extractCrownSurface(const CbctVolume& vol, const AiCrowns& crowns, std::string* note) {
    auto result = vtkSmartPointer<vtkPolyData>::New();
    // Index-space box around the crown tops.
    const double m = crowns.shellMm + 1.5;
    double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
    for (int corner = 0; corner < 8; ++corner) {
        const V3 c((corner & 1) ? crowns.bbMax.x + m : crowns.bbMin.x - m,
                   (corner & 2) ? crowns.bbMax.y + m : crowns.bbMin.y - m,
                   (corner & 4) ? crowns.bbMax.z + m : crowns.bbMin.z - m);
        const V3 f = vol.lpsToIndex().apply(c);
        for (int a = 0; a < 3; ++a) {
            lo[a] = std::min(lo[a], f[a]);
            hi[a] = std::max(hi[a], f[a]);
        }
    }
    int i0[3], i1[3];
    for (int a = 0; a < 3; ++a) {
        i0[a] = std::clamp(static_cast<int>(std::floor(lo[a])), 0, vol.dims()[a] - 1);
        i1[a] = std::clamp(static_cast<int>(std::ceil(hi[a])), 0, vol.dims()[a] - 1);
        if (i1[a] - i0[a] < 2) {
            if (note) {
                *note = "The crown tops lie outside the volume.";
            }
            return result;
        }
    }
    const int dx = i1[0] - i0[0] + 1, dy = i1[1] - i0[1] + 1, dz = i1[2] - i0[2] + 1;

    // Stored values on that box, placed in index coordinates.
    vtkNew<vtkImageData> img;
    img->SetDimensions(dx, dy, dz);
    img->SetOrigin(i0[0], i0[1], i0[2]);
    img->SetSpacing(1.0, 1.0, 1.0);
    img->AllocateScalars(VTK_FLOAT, 1);
    float* s = static_cast<float*>(img->GetScalarPointer());
#pragma omp parallel for schedule(static)
    for (int k = 0; k < dz; ++k) {
        for (int j = 0; j < dy; ++j) {
            vol.readRow(i0[1] + j, i0[2] + k, i0[0], i1[0],
                          s + (static_cast<size_t>(k) * static_cast<size_t>(dy) + static_cast<size_t>(j)) *
                                  static_cast<size_t>(dx));
        }
    }
    vtkNew<vtkFlyingEdges3D> fe;
    fe->SetInputData(img);
    fe->SetValue(0, crowns.level);
    fe->ComputeNormalsOff();
    fe->ComputeGradientsOff();
    fe->ComputeScalarsOff();
    fe->Update();
    vtkPolyData* surf = fe->GetOutput();

    vtkNew<vtkPoints> pts;
    pts->SetDataTypeToDouble();
    const vtkIdType total = surf->GetNumberOfPoints();
    for (vtkIdType q = 0; q < total; ++q) {
        double x[3];
        surf->GetPoint(q, x);
        const V3 lps = vol.indexToLps().apply(V3(x[0], x[1], x[2]));
        if (crowns.onCrownTop(lps)) {
            pts->InsertNextPoint(lps.x, lps.y, lps.z);
        }
    }
    vtkNew<vtkCellArray> verts;
    for (vtkIdType q = 0; q < pts->GetNumberOfPoints(); ++q) {
        verts->InsertNextCell(1);
        verts->InsertCellPoint(q);
    }
    result->SetPoints(pts);
    result->SetVerts(verts);
    if (note) {
        std::ostringstream t;
        t << "Outer surface at " << std::fixed << std::setprecision(0) << crowns.level << ": "
          << pts->GetNumberOfPoints() << " of " << total << " iso-surface points lie on the crown tops.";
        *note = t.str();
    }
    return result;
}

}  // namespace ImageRegistration
