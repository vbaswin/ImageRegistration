#include "dentalregistrationengine.h"

#include <vtkDataArray.h>
#include <vtkPointData.h>
#include <vtkPoints.h>

#include <QString>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <utility>

#include "aicrowns.h"
#include "cbctvolume.h"
#include "dentalsegmenter.h"
#include "registrationmodel.h"
#include "stlcrownsegmenter.h"
#include "volumeops.h"

namespace ImageRegistration {
namespace {

using rm::V3;

double now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string fixed(double v, int prec) {
    std::ostringstream s;
    s << std::fixed << std::setprecision(prec) << v;
    return s.str();
}

std::vector<V3> pointsOf(vtkPolyData* pd) {
    std::vector<V3> out;
    if (pd == nullptr) {
        return out;
    }
    out.reserve(static_cast<size_t>(pd->GetNumberOfPoints()));
    for (vtkIdType i = 0; i < pd->GetNumberOfPoints(); ++i) {
        double p[3];
        pd->GetPoint(i, p);
        out.emplace_back(p[0], p[1], p[2]);
    }
    return out;
}

void writePly(const std::filesystem::path& file, const std::vector<V3>& pts) {
    std::ofstream f(file, std::ios::binary | std::ios::trunc);
    if (!f) {
        return;
    }
    f << "ply\nformat ascii 1.0\nelement vertex " << pts.size()
      << "\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
    f << std::setprecision(8);
    for (const V3& p : pts) {
        f << p.x << ' ' << p.y << ' ' << p.z << '\n';
    }
}

}  // namespace

struct DentalRegistrationEngine::Impl {
    DentalSegmenter seg;
    // Volume identity of the two caches: a second run on the same volume (the
    // other jaw, a re-run) skips the coarse pass and only adds missing tiles.
    std::string key;
    bool haveLoc = false;
    LocalisationResult loc;
    double offset = 0.0;  // value offset the AI-driven retry chose (0 = as stored)
    BoxLogits box;
};

DentalRegistrationEngine::DentalRegistrationEngine() : m(std::make_unique<Impl>()) {}

DentalRegistrationEngine::~DentalRegistrationEngine() = default;

RegistrationResult DentalRegistrationEngine::registerStlToImage(const RegistrationInput& input,
                                                                const RegistrationSettings& settings) {
    RegistrationResult res;
    const double t0 = now();
    double tStage = t0;
    const CrownTopParams& cp = settings.crowns;
    const bool upperJaw = input.jaw == Jaw::Upper;
    const std::string jawName = upperJaw ? "upper" : "lower";
    std::vector<std::string> reasons;
    std::vector<V3> diagShell, diagSurface;

    auto cancelled = [&]() { return input.cancel != nullptr && input.cancel->load(); };
    auto report = [&](double f, const std::string& s) {
        if (input.progress) {
            input.progress(std::clamp(f, 0.0, 1.0), s);
        }
        return !cancelled();
    };
    auto stage = [&](const char* name) {
        const double t = now();
        res.timings.emplace_back(name, t - tStage);
        tStage = t;
    };
    auto writeDiagnostics = [&]() {
        if (!settings.enableDiagnostics || settings.diagnosticsDirectory.empty()) {
            return;
        }
        try {
            const std::filesystem::path dir = std::filesystem::u8path(settings.diagnosticsDirectory);
            std::filesystem::create_directories(dir);
            std::ofstream f(dir / "registration_summary.txt", std::ios::trunc);
            f << (res.success ? "OK: " : "FAILED: ") << res.message << "\n"
              << "jaw: " << jawName << "\npath: " << res.path << "\ndevice: " << res.device
              << "\nmodel: " << res.modelHash << "\nconfident: " << (res.confident ? "yes" : "no") << "\n";
            for (const std::string& r : res.reasons) {
                f << "reason: " << r << "\n";
            }
            f << std::fixed << std::setprecision(3) << "residual p50 mm: " << res.scores.residualP50Mm
              << "\nresidual rms mm: " << res.scores.residualRmsMm << "\nwithin 0.5 mm %: " << res.scores.within05
              << "\ncrown points: " << res.scores.crownPoints << "\nsurface level: " << res.scores.surfaceLevel
              << "\ncrown top mm3: " << res.scores.crownTopMm3 << "\n";
            for (const auto& t : res.timings) {
                f << "time " << t.first << ": " << t.second << " s\n";
            }
            f << "\n[STL]\n" << res.stlSummary << "\n\n[volume]\n" << res.volumeSummary << "\n\n[AI]\n"
              << res.aiSummary << "\n";
            if (!diagShell.empty()) {
                writePly(dir / "cbct_crown_top_shell_lps.ply", diagShell);
            }
            if (!diagSurface.empty()) {
                writePly(dir / "cbct_crown_surface_lps.ply", diagSurface);
            }
        } catch (...) {
            // Diagnostics never fail a registration.
        }
    };
    auto fail = [&](const std::string& msg) {
        res.success = false;
        res.message = msg;
        res.timings.emplace_back("total", now() - t0);
        writeDiagnostics();
        return res;
    };

    try {
        // ---- 0. Inputs ----
        if (!input.sourceStl || input.sourceStl->GetNumberOfPoints() == 0) {
            return fail("The STL is empty.");
        }
        if (!input.targetImage || input.targetImage->GetNumberOfPoints() == 0) {
            return fail("The volume is empty.");
        }
        if (!input.indexToLps) {
            return fail("The volume geometry (voxel index to patient coordinates) is missing.");
        }

        // ---- 0b. The STL: millimetres, one arch ----
        if (!report(0.0, "Checking the STL")) {
            return fail("Cancelled.");
        }
        {
            double b[6];
            input.sourceStl->GetBounds(b);
            const double extent = std::max(b[1] - b[0], std::max(b[3] - b[2], b[5] - b[4]));
            if (extent < 15.0 || extent > 150.0) {
                return fail("The STL is " + fixed(extent, 0) +
                            " mm across, but a dental arch is 15-150 mm. Check that it is in millimetres.");
            }
            // Levelling only (no segmentation): the full crop runs in the matching.
            const StlCrownSegmenter::Result lv =
                StlCrownSegmenter::run(input.sourceStl, settings.crownCrop.classical, false);
            if (lv.bothArches) {
                return fail("The STL seems to hold both arches (" + fixed(100.0 * lv.downFacingShare, 0) +
                            "% of its tooth surface faces down). Load one arch.");
            }
        }
        stage("stl-check");
        if (!report(0.01, "Reading the volume")) {
            return fail("Cancelled.");
        }

        // ---- 1. Volume: geometry in LPS, padding; values as stored ----
        double i2l16[16];
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                i2l16[4 * r + c] = input.indexToLps->GetElement(r, c);
            }
        }
        CbctVolume vol;
        std::string err;
        if (!vol.init(input.targetImage, i2l16, &err)) {
            return fail(err);
        }
        res.volumeSummary = vol.summary();
        if (vol.maxSpacing() > cp.maxSliceMm) {
            reasons.push_back("The voxels are " + fixed(vol.maxSpacing(), 2) + " mm; the AI was trained on " +
                              fixed(cp.maxSliceMm, 2) + " mm or finer.");
        }
        stage("volume");

        // ---- 2. AI runtime and model ----
        if (!report(0.03, "Starting the AI")) {
            return fail("Cancelled.");
        }
        DentalSegmenter::Config cfg;
        cfg.modelDir = settings.modelDirectory;
        cfg.runtimeDir = settings.runtimeDirectory;
        cfg.cacheDir = settings.cacheDirectory;
        cfg.device = settings.device;
        cfg.cpuThreads = settings.cpuThreads;
        if (!m->seg.ensureReady(cfg, &err)) {
            res.aiSummary = m->seg.log();
            return fail("AI unavailable: " + err);
        }
        const ModelInfo& mi = m->seg.model();
        res.device = m->seg.deviceDescription();
        res.modelHash = m->seg.modelHash16();
        const CanonicalGrid grid = m->seg.makeGrid(vol, 1.0);
        if (grid.obliqueDeg > cp.maxObliqueDeg) {
            reasons.push_back("The volume axes are " + fixed(grid.obliqueDeg, 0) +
                              " deg from the patient axes; the AI was trained on axis-aligned scans.");
        }
        {
            std::ostringstream k;
            vtkDataArray* sc = input.targetImage->GetPointData()->GetScalars();
            k << static_cast<const void*>(input.targetImage->GetScalarPointer()) << '|'
              << (sc ? sc->GetMTime() : 0) << '|' << vol.dims()[0] << 'x' << vol.dims()[1] << 'x' << vol.dims()[2]
              << '|' << res.modelHash << '|' << std::setprecision(10);
            for (double e : i2l16) {
                k << e << ',';
            }
            if (k.str() != m->key) {
                m->key = k.str();
                m->haveLoc = false;
                m->loc = LocalisationResult();
                m->offset = 0.0;
                m->box = BoxLogits();
            }
        }
        stage("ai-setup");

        // Volume (mm3) and mean height (LPS S) of each label of a coarse pass.
        struct LabelStats {
            double mm3[5] = {0, 0, 0, 0, 0};
            double s[5] = {0, 0, 0, 0, 0};
        };
        const double locVoxMm3 = grid.voxelMm3() * 1.25 * 1.25 * 1.25;
        auto statsOf = [&](const LocalisationResult& lr) {
            LabelStats st;
            for (int l = 1; l <= 4; ++l) {
                double w = 0.0, s = 0.0;
                for (int cz = 0; cz < lr.n[2]; ++cz) {
                    for (int cy = 0; cy < lr.n[1]; ++cy) {
                        for (int cx = 0; cx < lr.n[0]; ++cx) {
                            const uint32_t c =
                                lr.counts[l][(static_cast<size_t>(cz) * lr.n[1] + cy) * lr.n[0] + cx];
                            if (c > 0) {
                                const V3 p = grid.canonToLps.apply(V3((cx + 0.5) * lr.cell - 0.5,
                                                                      (cy + 0.5) * lr.cell - 0.5,
                                                                      (cz + 0.5) * lr.cell - 0.5));
                                s += c * p.z;
                                w += c;
                            }
                        }
                    }
                }
                st.mm3[l] = w * locVoxMm3;
                st.s[l] = w > 0.0 ? s / w : 0.0;
            }
            return st;
        };
        auto teethMm3 = [&](const LabelStats& st) {
            return st.mm3[mi.labelUpperTeeth] + st.mm3[mi.labelLowerTeeth];
        };
        auto localise = [&](LocalisationResult& lr) {
            return m->seg.localise(vol, grid, lr,
                                   [&](double f, const std::string& s) { return report(0.05 + 0.25 * f, s); },
                                   input.cancel, &err);
        };

        // ---- 3. Coarse AI pass over the whole scan: where are the teeth? ----
        if (m->haveLoc) {
            vol.setValueOffset(m->offset);
        } else {
            vol.setValueOffset(0.0);
            if (!localise(m->loc)) {
                res.aiSummary += m->seg.log();
                return fail(err);
            }
            m->offset = 0.0;
            // AI-driven retry: the stored values gave no teeth at all, so the
            // scan may store them unlike the AI's training scans (air near 0
            // instead of -1000). Each of the lowest histogram peaks is tried as
            // the scan's air; the AI's own result picks the offset.
            const double teeth0 = teethMm3(statsOf(m->loc));
            if (teeth0 < cp.minCrownTopMm3) {
                std::ostringstream note;
                note << std::fixed << std::setprecision(1) << "No teeth on the stored values (" << teeth0 / 1000.0
                     << " cm3); retried with value offsets:";
                double bestTeeth = teeth0, bestOffset = 0.0;
                int tried = 0;
                for (double peak : vol.histogramPeaks()) {
                    const double offset = -1000.0 - peak;
                    if (tried == 3) {
                        break;
                    }
                    if (std::fabs(offset) < 100.0) {
                        continue;  // that peak already sits where air does
                    }
                    ++tried;
                    vol.setValueOffset(offset);
                    LocalisationResult lr;
                    if (!localise(lr)) {
                        res.aiSummary += m->seg.log();
                        return fail(err);
                    }
                    const double t = teethMm3(statsOf(lr));
                    note << std::setprecision(0) << " " << offset << " -> " << std::setprecision(1) << t / 1000.0
                         << " cm3;";
                    if (t > bestTeeth) {
                        bestTeeth = t;
                        bestOffset = offset;
                        m->loc = std::move(lr);
                    }
                }
                vol.setValueOffset(bestOffset);
                m->offset = bestOffset;
                res.aiSummary += note.str() + (tried == 0 ? " none to try" : "") + "\n";
            }
            m->haveLoc = true;
        }
        if (m->offset != 0.0) {
            reasons.push_back("The AI found teeth only after shifting this scan's values by " + fixed(m->offset, 0) +
                              "; check the result.");
        }
        const LocalisationResult& loc = m->loc;
        stage("ai-localise");
        const LabelStats st = statsOf(loc);
        const double* labelMm3 = st.mm3;
        const double* labelS = st.s;

        // Which labels are the chosen jaw.
        CrownLabels L;
        L.jawName = jawName;
        L.ownTeeth = upperJaw ? mi.labelUpperTeeth : mi.labelLowerTeeth;
        L.otherTeeth = upperJaw ? mi.labelLowerTeeth : mi.labelUpperTeeth;
        L.ownBone = upperJaw ? mi.labelUpperSkull : mi.labelMandible;
        int otherBone = upperJaw ? mi.labelMandible : mi.labelUpperSkull;
        L.upPrior = upperJaw ? V3(0.0, 0.0, -1.0) : V3(0.0, 0.0, 1.0);
        const int upT = mi.labelUpperTeeth, loT = mi.labelLowerTeeth;
        if (labelMm3[upT] >= 2000.0 && labelMm3[loT] >= 2000.0 && labelS[upT] < labelS[loT] - 1.0) {
            // Upper teeth below the lower ones: the AI saw the scan upside
            // down (wrong orientation tags). Its labels are swapped.
            std::swap(L.ownTeeth, L.otherTeeth);
            std::swap(L.ownBone, otherBone);
            reasons.push_back("The AI's upper and lower labels were upside down in this scan; check its orientation.");
        }
        const double otherBoneCm3 = labelMm3[otherBone] / 1000.0;
        const bool overlap = labelMm3[L.ownTeeth] < 500.0 || labelMm3[L.otherTeeth] < 500.0 ||
                             std::fabs(labelS[L.otherTeeth] - labelS[L.ownTeeth]) < 10.0;
        L.bothToothLabels = otherBoneCm3 < cp.oneJawMaxOtherBoneCm3 && overlap;
        {
            std::ostringstream s;
            s << std::fixed << std::setprecision(1) << "Coarse AI pass (cm3): upper skull "
              << labelMm3[mi.labelUpperSkull] / 1000.0 << ", mandible " << labelMm3[mi.labelMandible] / 1000.0
              << ", upper teeth " << labelMm3[upT] / 1000.0 << ", lower teeth " << labelMm3[loT] / 1000.0
              << (L.bothToothLabels ? "; one-jaw scan: both tooth labels are the chosen jaw" : "") << "\n";
            res.aiSummary += s.str();
        }
        const double ownTeethMm3 = labelMm3[L.ownTeeth] + (L.bothToothLabels ? labelMm3[L.otherTeeth] : 0.0);
        if (ownTeethMm3 < cp.minCrownTopMm3) {
            if (!L.bothToothLabels && labelMm3[L.otherTeeth] >= 1000.0) {
                return fail("The " + jawName + " teeth were not found in this scan (only " +
                            (upperJaw ? std::string("lower") : std::string("upper")) +
                            " teeth were). Check the jaw choice.");
            }
            return fail("The AI found no " + jawName + " teeth in this scan (toothless jaws are not supported).");
        }

        // ---- 4. Full-resolution AI on a box around the chosen teeth ----
        int lo[3], hi[3];
        {
            const size_t cells = loc.counts[1].size();
            std::vector<uint8_t> mask(cells, 0);
            std::vector<uint32_t> cnt(cells, 0);
            for (size_t c = 0; c < cells; ++c) {
                cnt[c] = loc.counts[L.ownTeeth][c] + (L.bothToothLabels ? loc.counts[L.otherTeeth][c] : 0u);
                mask[c] = cnt[c] >= 4 ? 1 : 0;
            }
            std::vector<int32_t> comp;
            std::vector<int64_t> sizes;
            const int K = vol::components6(mask, loc.n, comp, sizes);
            if (K == 0) {
                return fail("The AI found no " + jawName + " teeth in this scan (toothless jaws are not supported).");
            }
            std::vector<double> weight(static_cast<size_t>(K) + 1, 0.0);
            for (size_t c = 0; c < cells; ++c) {
                if (comp[c] > 0) {
                    weight[static_cast<size_t>(comp[c])] += cnt[c];
                }
            }
            const double wMax = *std::max_element(weight.begin() + 1, weight.end());
            int cmin[3] = {loc.n[0], loc.n[1], loc.n[2]}, cmax[3] = {-1, -1, -1};
            for (int cz = 0; cz < loc.n[2]; ++cz) {
                for (int cy = 0; cy < loc.n[1]; ++cy) {
                    for (int cx = 0; cx < loc.n[0]; ++cx) {
                        const int32_t k = comp[(static_cast<size_t>(cz) * loc.n[1] + cy) * loc.n[0] + cx];
                        // The arch may come apart at gaps; keep every real piece.
                        if (k > 0 && weight[static_cast<size_t>(k)] >= 0.1 * wMax) {
                            const int c[3] = {cx, cy, cz};
                            for (int a = 0; a < 3; ++a) {
                                cmin[a] = std::min(cmin[a], c[a]);
                                cmax[a] = std::max(cmax[a], c[a]);
                            }
                        }
                    }
                }
            }
            for (int a = 0; a < 3; ++a) {
                const int mgn = static_cast<int>(std::ceil(cp.boxMarginMm / grid.step[a]));
                lo[a] = std::clamp(cmin[a] * loc.cell - mgn, 0, grid.S[a] - 1);
                hi[a] = std::clamp((cmax[a] + 1) * loc.cell + mgn, lo[a] + 1, grid.S[a]);
            }
        }
        AiCrowns crowns;
        for (int round = 0; round < 4; ++round) {
            BoxLogits logits;
            const BoxLogits* previous = m->box.logits.empty() ? nullptr : &m->box;
            if (!m->seg.computeBox(vol, grid, lo, hi, previous, logits,
                                   [&](double f, const std::string& s) { return report(0.30 + 0.38 * f, s); },
                                   input.cancel, &err)) {
                res.aiSummary += m->seg.log();
                return fail(err);
            }
            m->box = std::move(logits);
            crowns = buildAiCrowns(vol, grid, m->box, mi, L, cp);
            if (!crowns.ok) {
                break;
            }
            // Grow the box where the crown tops run into its faces.
            bool grew = false;
            for (int a = 0; a < 3; ++a) {
                const int half = std::max(1, mi.patchLps[a] / 2);
                if (crowns.touches[2 * a] && lo[a] > 0) {
                    lo[a] = std::max(0, lo[a] - half);
                    grew = true;
                }
                if (crowns.touches[2 * a + 1] && hi[a] < grid.S[a]) {
                    hi[a] = std::min(grid.S[a], hi[a] + half);
                    grew = true;
                }
            }
            if (!grew) {
                break;
            }
            res.aiSummary += "AI box grown to cover the crowns.\n";
        }
        for (const std::string& n : crowns.notes) {
            res.aiSummary += n + "\n";
        }
        res.aiSummary += m->seg.log();
        stage("ai-box");
        if (cancelled()) {
            return fail("Cancelled.");
        }
        if (!crowns.ok) {
            return fail(crowns.error);
        }
        diagShell = crowns.shellLps;
        res.scores.crownTopMm3 = crowns.crownTopMm3;
        res.scores.surfaceLevel = crowns.level;

        // ---- 5. The scan's own outer surface on the crown tops ----
        if (!report(0.70, "Extracting the crown surface")) {
            return fail("Cancelled.");
        }
        std::string note;
        vtkSmartPointer<vtkPolyData> target = extractCrownSurface(vol, crowns, &note);
        res.aiSummary += note + "\n";
        diagSurface = pointsOf(target);
        if (target->GetNumberOfPoints() < cp.minSurfacePoints) {
            return fail("Too little crown surface was found in the scan (" +
                        std::to_string(target->GetNumberOfPoints()) + " points).");
        }
        stage("crown-surface");

        // ---- 6. STL crop, FPFH + TEASER++, mutual support, cascaded ICP (in LPS) ----
        if (!report(0.74, "Matching the crowns (TEASER++, ICP)")) {
            return fail("Cancelled.");
        }
        RegistrationSettings eff = settings;
        eff.occlusalUpWorld[0] = crowns.upLps.x;
        eff.occlusalUpWorld[1] = crowns.upLps.y;
        eff.occlusalUpWorld[2] = crowns.upLps.z;
        if (settings.stlAsLoaded) {
            eff.crownCrop.method = RegistrationSettings::CrownCrop::Method::Off;
        }
        RegistrationModel model;
        model.configureDiagnostics(eff.enableDiagnostics, QString::fromStdString(eff.diagnosticsDirectory));
        const RegistrationResult r = model.computeTransform(input.sourceStl, target, target, true, eff);
        stage("teaser-icp");
        res.stlCropMethod = r.stlCropMethod;
        res.stlCropSummary = r.stlCropSummary;
        res.stlSummary = "STL crop [" + r.stlCropMethod + "]: " + r.stlCropSummary;
        res.autoResidualValid = r.autoResidualValid;
        res.autoResidualRms = r.autoResidualRms;
        res.autoResidualP50 = r.autoResidualP50;
        res.autoResidualWithin05 = r.autoResidualWithin05;
        res.autoResidualPoints = r.autoResidualPoints;
        if (!r.success) {
            return fail(r.message);
        }
        if (cancelled()) {
            return fail("Cancelled.");
        }

        // ---- 7. Result and confidence ----
        double e[16];
        for (int row = 0; row < 4; ++row) {
            for (int col = 0; col < 4; ++col) {
                e[4 * row + col] = r.transformMatrix->GetElement(row, col);
            }
        }
        const rm::Affine stlToLps = rm::affineFrom16(e);
        const rm::Affine lpsToData = rm::compose(vol.indexToData(), vol.lpsToIndex());
        const rm::Affine stlToData = rm::compose(lpsToData, stlToLps);
        res.transformMatrix->DeepCopy(r.transformMatrix);
        rm::affineTo16(stlToLps, e);
        res.stlToLps->DeepCopy(e);
        rm::affineTo16(stlToData, e);
        res.stlToData->DeepCopy(e);
        res.success = true;
        res.path = "ai-teaser-icp";
        res.scores.residualRmsMm = r.autoResidualRms;
        res.scores.residualP50Mm = r.autoResidualP50;
        res.scores.within05 = r.autoResidualWithin05;
        res.scores.crownPoints = r.autoResidualPoints;

        const ConfidenceParams& cf = settings.confidence;
        if (!r.autoResidualValid) {
            reasons.push_back("The fit could not be measured.");
        } else {
            if (r.autoResidualP50 > cf.maxResidualP50Mm) {
                reasons.push_back("The median distance from the CBCT crowns to the STL is " +
                                  fixed(r.autoResidualP50, 2) + " mm.");
            }
            if (r.autoResidualWithin05 < cf.minWithin05) {
                reasons.push_back("Only " + fixed(r.autoResidualWithin05, 0) +
                                  "% of the CBCT crown points lie within 0.5 mm of the STL.");
            }
        }
        if (r.message.find("Warning:") != std::string::npos) {
            reasons.push_back("The STL crown crop looks wrong; check it in the diagnostics.");
        }
        res.reasons = reasons;
        res.confident = reasons.empty();
        res.message = "Registered the " + jawName + " arch: median residual " + fixed(r.autoResidualP50, 2) +
                      " mm, " + fixed(r.autoResidualWithin05, 0) + "% of CBCT crown points within 0.5 mm" +
                      (res.confident ? " (confident)." : " (NOT confident).");
        res.timings.emplace_back("total", now() - t0);
        writeDiagnostics();
        return res;
    } catch (const std::exception& ex) {
        return fail(std::string("Registration error: ") + ex.what());
    } catch (...) {
        return fail("Registration error.");
    }
}

}  // namespace ImageRegistration
