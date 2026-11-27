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

const float kNone = -std::numeric_limits<float>::max();
const double kNaN = std::numeric_limits<double>::quiet_NaN();

// Local tops of a point set along `up`: per cell of `cell` mm in the plane
// normal to `up`, the highest point within `radius`. The cells reach past the
// points so that surface points just outside them still find their local top.
struct TopMap {
    V3 e1, e2;
    double u0 = 0.0, v0 = 0.0, cell = 0.5;
    int nu = 0, nv = 0;
    std::vector<float> env;      // local top per cell; kNone where no point is near
    std::vector<double> h;       // height of each point along `up`, from the origin
    std::vector<size_t> cellOf;  // cell of each point
    // Point q lies within `depth` of its local top.
    bool inBand(size_t q, double depth) const { return h[q] >= static_cast<double>(env[cellOf[q]]) - depth; }
};

TopMap topMap(const std::vector<V3>& pts, const V3& origin, const V3& up, double radius, double cell) {
    TopMap m;
    m.cell = cell;
    const V3 helper = std::fabs(up.x) < 0.9 ? V3(1.0, 0.0, 0.0) : V3(0.0, 1.0, 0.0);
    m.e1 = rm::normalized(rm::cross(up, helper));
    m.e2 = rm::cross(up, m.e1);
    const size_t n = pts.size();
    if (n == 0) {
        return m;
    }
    std::vector<double> pu(n), pv(n);
    m.h.resize(n);
    m.cellOf.resize(n);
    double umin = 1e300, umax = -1e300, vmin = 1e300, vmax = -1e300;
    for (size_t q = 0; q < n; ++q) {
        const V3 d = pts[q] - origin;
        pu[q] = rm::dot(d, m.e1);
        pv[q] = rm::dot(d, m.e2);
        m.h[q] = rm::dot(d, up);
        umin = std::min(umin, pu[q]);
        umax = std::max(umax, pu[q]);
        vmin = std::min(vmin, pv[q]);
        vmax = std::max(vmax, pv[q]);
    }
    const double pad = radius + 1.0;
    m.u0 = umin - pad;
    m.v0 = vmin - pad;
    m.nu = static_cast<int>(std::floor((umax + pad - m.u0) / cell)) + 1;
    m.nv = static_cast<int>(std::floor((vmax + pad - m.v0) / cell)) + 1;
    const size_t nu = static_cast<size_t>(m.nu);
    std::vector<float> top(nu * static_cast<size_t>(m.nv), kNone);
    for (size_t q = 0; q < n; ++q) {
        const int a = std::clamp(static_cast<int>(std::floor((pu[q] - m.u0) / cell)), 0, m.nu - 1);
        const int b = std::clamp(static_cast<int>(std::floor((pv[q] - m.v0) / cell)), 0, m.nv - 1);
        m.cellOf[q] = static_cast<size_t>(b) * nu + static_cast<size_t>(a);
        top[m.cellOf[q]] = std::max(top[m.cellOf[q]], static_cast<float>(m.h[q]));
    }
    const int R = static_cast<int>(std::ceil(radius / cell));
    std::vector<std::pair<int, int>> off;
    for (int db = -R; db <= R; ++db) {
        for (int da = -R; da <= R; ++da) {
            if (static_cast<double>(da * da + db * db) * cell * cell <= radius * radius) {
                off.emplace_back(da, db);
            }
        }
    }
    m.env.assign(top.size(), kNone);
    for (int b = 0; b < m.nv; ++b) {
        for (int a = 0; a < m.nu; ++a) {
            float best = kNone;
            for (const auto& o : off) {
                const int aa = a + o.first, bb = b + o.second;
                if (aa >= 0 && aa < m.nu && bb >= 0 && bb < m.nv) {
                    best = std::max(best, top[static_cast<size_t>(bb) * nu + static_cast<size_t>(aa)]);
                }
            }
            m.env[static_cast<size_t>(b) * nu + static_cast<size_t>(a)] = best;
        }
    }
    return m;
}

// Removes the 6-connected components of `mask` under minVox voxels; returns
// how many there were.
int dropIslands(std::vector<uint8_t>& mask, const int n[3], double minVox) {
    std::vector<int32_t> comp;
    std::vector<int64_t> sizes;
    const int K = vol::components6(mask, n, comp, sizes);
    int dropped = 0;
    for (int k = 1; k <= K; ++k) {
        dropped += static_cast<double>(sizes[static_cast<size_t>(k)]) < minVox ? 1 : 0;
    }
    for (size_t i = 0; i < mask.size(); ++i) {
        if (comp[i] > 0 && static_cast<double>(sizes[static_cast<size_t>(comp[i])]) < minVox) {
            mask[i] = 0;
        }
    }
    return dropped;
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

    // ---- 2. The chosen jaw's teeth: one jaw in the tiles, or two? ----
    // With both jaws in the scan the AI's upper/lower labels are right. With
    // one jaw (a segmented Mandible/Maxilla export, a crop) it calls 25-81% of
    // that jaw's teeth the other jaw's, so every tooth is this jaw's. Test,
    // along the patient axis: the crown band (top crownDepthMm under the local
    // top) of ALL teeth against the own label's. With two jaws the all-teeth
    // band is the other jaw's root tips, beyond the own crown tops and in bone;
    // with one jaw it is the same crowns. No padding and no bone label names.
    const V3 prior = rm::normalized(L.upPrior);
    const double minVox = mi.minIslandMm3 / vox;
    std::vector<uint8_t> own(N, 0), all(N, 0);
    for (size_t i = 0; i < N; ++i) {
        own[i] = lab[i] == L.ownTeeth ? 1 : 0;
        all[i] = (lab[i] == L.ownTeeth || lab[i] == L.otherTeeth) ? 1 : 0;
    }
    const int droppedOwn = dropIslands(own, out.n, minVox);
    const int droppedAll = dropIslands(all, out.n, minVox);
    auto isBone = [&](size_t i) { return lab[i] == mi.labelUpperSkull || lab[i] == mi.labelMandible; };
    out.bandOffsetMm = kNaN;
    out.boneShare = 0.0;
    {
        std::vector<size_t> ai;  // voxel of each all-teeth point
        std::vector<V3> ap, op;  // all-teeth and own-label points
        V3 c0;
        for (size_t i = 0; i < N; ++i) {
            if (all[i]) {
                ai.push_back(i);
                ap.push_back(lpsOf(i));
                c0 = c0 + ap.back();
                if (own[i]) {
                    op.push_back(ap.back());
                }
            }
        }
        if (!ap.empty()) {
            c0 = (1.0 / static_cast<double>(ap.size())) * c0;
            const TopMap am = topMap(ap, c0, prior, p.topRadiusMm, 0.5);
            const TopMap om = topMap(op, c0, prior, p.topRadiusMm, 0.5);
            std::vector<double> ha, ho;
            for (size_t q = 0; q < ap.size(); ++q) {
                if (am.inBand(q, p.crownDepthMm)) {
                    ha.push_back(am.h[q]);
                }
            }
            for (size_t q = 0; q < op.size(); ++q) {
                if (om.inBand(q, p.crownDepthMm)) {
                    ho.push_back(om.h[q]);
                }
            }
            if (!ho.empty()) {
                out.bandOffsetMm = rm::medianInPlace(ha) - rm::medianInPlace(ho);
            }
            // Bone 1 and 2 mm beyond the top surface of the all-teeth band,
            // along the canonical axis of the patient axis.
            const V3 dc = grid.lpsToCanon.apply(c0 + prior) - grid.lpsToCanon.apply(c0);
            int ax = 0;
            for (int a = 1; a < 3; ++a) {
                if (std::fabs(dc[a]) > std::fabs(dc[ax])) {
                    ax = a;
                }
            }
            const int sg = dc[ax] > 0.0 ? 1 : -1;
            const int k1 = std::max(1, static_cast<int>(std::lround(std::fabs(dc[ax]))));
            const long long stride[3] = {1, static_cast<long long>(nx),
                                         static_cast<long long>(nx) * static_cast<long long>(ny)};
            size_t valid = 0, bone = 0;
            for (size_t q = 0; q < ai.size(); ++q) {
                if (!am.inBand(q, p.crownDepthMm)) {
                    continue;
                }
                const size_t i = ai[q];
                const int c[3] = {static_cast<int>(i % static_cast<size_t>(nx)),
                                  static_cast<int>((i / static_cast<size_t>(nx)) % static_cast<size_t>(ny)),
                                  static_cast<int>(i / (static_cast<size_t>(nx) * static_cast<size_t>(ny)))};
                auto at = [&](int k) {
                    return static_cast<size_t>(static_cast<long long>(i) + static_cast<long long>(sg * k) * stride[ax]);
                };
                if (c[ax] + sg < 0 || c[ax] + sg >= out.n[ax] || all[at(1)]) {
                    continue;  // not the band's top surface, or at the tiles' edge
                }
                bool seen = false, hit = false;
                for (int k = k1; k <= 2 * k1; k += k1) {
                    if (c[ax] + sg * k >= 0 && c[ax] + sg * k < out.n[ax]) {
                        seen = true;
                        hit = hit || isBone(at(k));
                    }
                }
                valid += seen ? 1 : 0;
                bone += hit ? 1 : 0;
            }
            out.boneShare = valid > 0 ? static_cast<double>(bone) / static_cast<double>(valid) : 0.0;
        }
        const double boneMm3 = out.labelMm3[mi.labelUpperSkull] + out.labelMm3[mi.labelMandible];
        const bool twoJaws = std::isfinite(out.bandOffsetMm) && out.bandOffsetMm >= p.twoJawMinBandOffsetMm &&
                             (out.boneShare >= p.twoJawMinBoneShare || boneMm3 < p.boneTestMinMm3);
        out.oneJaw = !twoJaws;
        std::ostringstream s;
        s << std::fixed << std::setprecision(1) << "Jaws in the crown tiles: " << (out.oneJaw ? "one" : "two")
          << " - the all-teeth crown band lies ";
        if (std::isfinite(out.bandOffsetMm)) {
            s << out.bandOffsetMm << " mm beyond the " << L.jawName << "-label band";
        } else {
            s << "alone (no " << L.jawName << "-label teeth)";
        }
        s << " (two jaws from " << p.twoJawMinBandOffsetMm << " mm), " << std::setprecision(0)
          << 100.0 * out.boneShare << "% of its top faces bone (two jaws from " << 100.0 * p.twoJawMinBoneShare
          << "%" << (boneMm3 < p.boneTestMinMm3 ? "; too little bone to test" : "") << ").";
        out.notes.push_back(s.str());
    }
    std::vector<uint8_t> T = out.oneJaw ? std::move(all) : std::move(own);
    {
        const int dropped = out.oneJaw ? droppedAll : droppedOwn;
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

    // ---- 3. Which way the crowns point: from the tooth voxels next to bone
    //         (roots) to those clear of it (crowns). Any AI bone counts: on a
    //         one-jaw scan the AI often names the jaw's bone wrongly. Only a
    //         check that a one-jaw scan holds the chosen jaw; the direction is
    //         too rough for the band's axis (40-71 deg off on five raw scans). ----
    out.rootsFromPriorDeg = kNaN;
    {
        std::vector<uint8_t> bone(N, 0);
        size_t nb = 0;
        for (size_t i = 0; i < N; ++i) {
            bone[i] = isBone(i) ? 1 : 0;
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
            const V3 u = (1.0 / nc) * crown - (1.0 / nr) * root;
            if (rm::dot(u, u) > 1e-6) {
                out.rootsFromPriorDeg = angleDeg(u, prior);
            }
        }
    }
    if (out.oneJaw && std::isfinite(out.rootsFromPriorDeg) && out.rootsFromPriorDeg > p.maxCrownDirectionDeg) {
        out.wrongJaw = true;
        return fail("The teeth in this scan point away from the " + L.jawName + " crown side (roots-to-crowns " +
                    fixed(out.rootsFromPriorDeg, 0) + " deg from it): the scan seems to hold the " + L.otherJawName +
                    " jaw. Check the jaw choice.");
    }
    // ---- 4. Crown top: within crownDepthMm of the local top, along the
    //         occlusal-plane normal ----
    // The band is measured along the normal of the plane through the teeth's
    // top points (cusp tips, incisal edges), which is how the STL is levelled,
    // so both bands get the same depth and tilt. The fit starts from the
    // patient axis and may tilt up to maxOcclusalTiltDeg. It used to start
    // from roots-to-crowns, which overruled the plane when they differed by
    // more than 30 deg: ARJU lower's band was then cut 48 deg off (1.12 mm,
    // against 0.29 mm on its export with the plane accepted).
    std::vector<V3> tp(tv.size());
    V3 origin;
    for (size_t q = 0; q < tv.size(); ++q) {
        tp[q] = lpsOf(tv[q]);
        origin = origin + tp[q];
    }
    origin = (1.0 / static_cast<double>(tv.size())) * origin;
    V3 occ = prior;
    TopMap tm = topMap(tp, origin, occ, p.topRadiusMm, 0.5);
    for (int it = 0; it < 3; ++it) {
        // The plane through the points within 0.5 mm of their local top.
        V3 mean;
        double cnt = 0.0;
        for (size_t q = 0; q < tv.size(); ++q) {
            if (tm.inBand(q, 0.5)) {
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
            if (tm.inBand(q, 0.5)) {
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
        if (angleDeg(nrm, prior) > p.maxOcclusalTiltDeg) {
            out.notes.push_back("The plane through the crown tops is " + fixed(angleDeg(nrm, prior), 0) +
                                " deg from the patient axis (limit " + fixed(p.maxOcclusalTiltDeg, 0) +
                                "); the previous normal is kept.");
            break;
        }
        const bool settled = angleDeg(nrm, occ) < 0.1;
        occ = nrm;
        tm = topMap(tp, origin, occ, p.topRadiusMm, 0.5);
        if (settled) {
            break;
        }
    }
    out.upLps = occ;
    out.upFromPriorDeg = angleDeg(occ, prior);
    out.frameOrigin = origin;
    out.frameE1 = tm.e1;
    out.frameE2 = tm.e2;
    out.envU0 = tm.u0;
    out.envV0 = tm.v0;
    out.envCell = tm.cell;
    out.envNu = tm.nu;
    out.envNv = tm.nv;
    out.envelope = tm.env;
    out.depthMaxMm = p.crownDepthMm;

    std::vector<uint8_t> CT(N, 0);
    size_t nCT = 0;
    for (size_t q = 0; q < tv.size(); ++q) {
        if (tm.inBand(q, p.crownDepthMm)) {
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
    if (!out.oneJaw) {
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
      << (out.oneJaw ? ", one jaw: both tooth labels" : ", two jaws: own label") << "): teeth " << out.teethMm3
      << " mm3, crown tops " << out.crownTopMm3 << " mm3 (top " << std::setprecision(1) << p.crownDepthMm
      << " mm), occlusal plane normal " << out.upFromPriorDeg << " deg from the patient axis";
    if (std::isfinite(out.rootsFromPriorDeg)) {
        s << " (roots-to-crowns " << out.rootsFromPriorDeg << " deg)";
    }
    s << "; surface level " << std::setprecision(0) << out.level << " (stored values: crowns " << out.insideValue
      << ", outside " << out.outsideValue << ")";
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
