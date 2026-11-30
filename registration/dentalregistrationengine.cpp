#include "dentalregistrationengine.h"

#include <vtkDataArray.h>
#include <vtkPointData.h>
#include <vtkPoints.h>

#include <QString>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <future>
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

// The STL's own work, done on a second thread while the AI runs.
struct StlPrep {
    RegistrationModel::PreparedSource source;
    double seconds = 0.0;
};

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
    // Set by the STL thread when the STL fails its check (see 0b). Declared
    // before stlTask, whose destructor waits for that thread.
    std::string stlError;
    std::atomic<bool> stlFailed{false};
    std::future<StlPrep> stlTask;

    auto cancelled = [&]() { return input.cancel != nullptr && input.cancel->load(); };
    auto report = [&](double f, const std::string& s) {
        if (input.progress) {
            input.progress(std::clamp(f, 0.0, 1.0), s);
        }
        return !cancelled() && !stlFailed.load();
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
            if (res.success) {
                // STL -> LPS, row-major: compare with a reference pose (e.g. the
                // identity for STLs pre-placed on the raw scan).
                f << "stl to lps:" << std::setprecision(6);
                for (int r = 0; r < 4; ++r) {
                    for (int c = 0; c < 4; ++c) {
                        f << ' ' << res.stlToLps->GetElement(r, c);
                    }
                }
                f << "\n" << std::setprecision(3);
            }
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
        // A failed STL check stops the AI as "Cancelled."; say why instead.
        res.message = stlFailed.load() ? stlError : msg;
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
        }
        // The STL's own work - the one-arch check (levelling only), then the
        // crown crop and its trim - reads nothing of the scan, so it runs on
        // its own thread while the volume and the AI run here. A failed check
        // stops the AI at its next tile: report() turns false and fail() gives
        // the STL's message.
        stlTask = std::async(std::launch::async, [&]() {
            StlPrep p;
            const double ts = now();
            const StlCrownSegmenter::Result lv =
                StlCrownSegmenter::run(input.sourceStl, settings.crownCrop.classical, false);
            if (lv.bothArches) {
                stlError = "The STL seems to hold both arches (" + fixed(100.0 * lv.downFacingShare, 0) +
                           "% of its tooth surface faces down). Load one arch.";
                stlFailed = true;
                return p;
            }
            RegistrationSettings s = settings;
            if (settings.stlAsLoaded) {
                s.crownCrop.method = RegistrationSettings::CrownCrop::Method::Off;
            }
            RegistrationModel model;
            model.configureDiagnostics(s.enableDiagnostics, QString::fromStdString(s.diagnosticsDirectory));
            p.source = model.prepareSource(input.sourceStl, s);
            p.seconds = now() - ts;
            return p;
        });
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
              << '|' << res.modelHash << '|' << (cp.locateGrow ? "grow" : "all") << '|'
              << (cp.locateCentred ? "centred" : "grid") << '|' << std::setprecision(10);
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
        auto statsOf = [&](const LocalisationResult& lr) {
            LabelStats st;
            const double voxMm3 = grid.voxelMm3() * lr.scale * lr.scale * lr.scale;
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
                st.mm3[l] = w * voxMm3;
                st.s[l] = w > 0.0 ? s / w : 0.0;
            }
            return st;
        };
        const int upT = mi.labelUpperTeeth, loT = mi.labelLowerTeeth;
        auto teethMm3 = [&](const LocalisationResult& lr) {
            const LabelStats st = statsOf(lr);
            return st.mm3[upT] + st.mm3[loT];
        };
        LocateOptions lopt;
        lopt.grow = cp.locateGrow;
        lopt.growMarginMm = cp.locateGrowMarginMm;
        lopt.seedMm3 = cp.locateSeedMm3;
        lopt.brightShare = cp.locateBrightShare;
        lopt.centredMarginMm = cp.locateCentredMarginMm;
        lopt.centredAcceptMm3 = cp.minCrownTopMm3;
        auto locate = [&](double scale, LocalisationResult& lr) {
            // Centred tiles at the main scale only; the fallback scale is the
            // safety net and keeps the grid.
            LocateOptions o = lopt;
            o.centred = cp.locateCentred && scale >= cp.locateScale;
            return m->seg.localise(vol, grid, scale, o, lr,
                                   [&](double f, const std::string& s) { return report(0.05 + 0.25 * f, s); },
                                   input.cancel, &err);
        };

        // Crown tiles already run in this registration (same grid and value
        // offset): a grown crown row runs only its new tiles.
        TileCache crownCache;
        // Timing lines of the AI's own steps (bench JSON "timings_s").
        auto aiDetail = [&](const std::string& name, double crownTopsS) {
            const AiTiming& t = m->seg.timing();
            if (t.loopS > 0.0) {
                const std::string p = "ai-detail " + name + " ";
                res.timings.emplace_back(p + "resample", t.resampleS);
                if (t.brightS > 0.0) {
                    res.timings.emplace_back(p + "bright", t.brightS);
                }
                res.timings.emplace_back(p + "loop", t.loopS);
                res.timings.emplace_back(p + "ai-wait", t.waitS);
                if (t.finishS > 0.0) {
                    res.timings.emplace_back(p + "finish", t.finishS);
                }
            }
            if (crownTopsS > 0.0) {
                res.timings.emplace_back("ai-detail " + name + " crown-tops", crownTopsS);
            }
            m->seg.resetTiming();
        };
        m->seg.resetTiming();

        // ---- 3. Locate the teeth: a coarse AI pass over the whole scan ----
        // At locateScale (2x) it finds every tooth but may mix up upper and
        // lower; the full-resolution crown tiles below label them. When it finds
        // no teeth: the fallback scale, then the AI-driven value-offset retry.
        auto locateTeeth = [&](double scale) -> bool {
            vol.setValueOffset(0.0);
            m->offset = 0.0;
            m->box = BoxLogits();
            crownCache.clear();
            if (!locate(scale, m->loc)) {
                return false;
            }
            std::ostringstream note;
            note << std::fixed << std::setprecision(1);
            double best = teethMm3(m->loc);
            if (best < cp.minCrownTopMm3 && scale > cp.locateFallbackScale) {
                LocalisationResult lr;
                if (!locate(cp.locateFallbackScale, lr)) {
                    return false;
                }
                const double t = teethMm3(lr);
                note << "Coarse pass at " << scale << "x found " << best / 1000.0 << " cm3 of teeth; at "
                     << cp.locateFallbackScale << "x " << t / 1000.0 << " cm3.\n";
                if (t > best) {
                    best = t;
                    m->loc = std::move(lr);
                }
            }
            if (best < cp.minCrownTopMm3) {
                // The scan may store its values unlike the AI's training scans
                // (air near 0 instead of -1000). Each of the lowest histogram
                // peaks is tried as the scan's air; the AI's result picks.
                note << "No teeth on the stored values; retried with value offsets:";
                double bestOffset = 0.0;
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
                    if (!locate(m->loc.scale, lr)) {
                        return false;
                    }
                    const double t = teethMm3(lr);
                    note << std::setprecision(0) << " " << offset << " -> " << std::setprecision(1) << t / 1000.0
                         << " cm3;";
                    if (t > best) {
                        best = t;
                        bestOffset = offset;
                        m->loc = std::move(lr);
                    }
                }
                note << (tried == 0 ? " none to try" : "") << "\n";
                vol.setValueOffset(bestOffset);
                m->offset = bestOffset;
            }
            res.aiSummary += note.str();
            m->haveLoc = true;
            return true;
        };
        if (m->haveLoc) {
            vol.setValueOffset(m->offset);
        } else if (!locateTeeth(cp.locateScale)) {
            res.aiSummary += m->seg.log();
            return fail(err);
        }
        stage("ai-locate");
        aiDetail("locate", 0.0);

        // Which labels are the chosen jaw.
        CrownLabels L;
        L.jawName = jawName;
        L.otherJawName = upperJaw ? "lower" : "upper";
        L.ownTeeth = upperJaw ? upT : loT;
        L.otherTeeth = upperJaw ? loT : upT;
        L.ownBone = upperJaw ? mi.labelUpperSkull : mi.labelMandible;
        int otherBone = upperJaw ? mi.labelMandible : mi.labelUpperSkull;
        L.upPrior = upperJaw ? V3(0.0, 0.0, -1.0) : V3(0.0, 0.0, 1.0);

        // ---- 4. Crown tiles: one row of full-resolution tiles on the crowns ----
        // The box of ALL teeth (both labels) and their median height: both
        // jaws' crowns lie within about 13 mm of it (ground-truth scans) and a
        // tile is 50 mm tall. The row covers the box in x and y with half a
        // tile of overlap. Crown tops on a face of the tiles' box add tiles.
        std::vector<int> starts[3];
        auto layout = [&](const LocalisationResult& loc, std::string* error) -> bool {
            const size_t cells = loc.counts[1].size();
            const double perCell = std::pow(loc.cell / loc.scale, 3.0);
            const uint32_t thr = static_cast<uint32_t>(std::max(1.0, std::round(0.12 * perCell)));
            std::vector<uint8_t> mask(cells, 0);
            std::vector<uint32_t> cnt(cells, 0);
            for (size_t c = 0; c < cells; ++c) {
                cnt[c] = loc.counts[upT][c] + loc.counts[loT][c];
                mask[c] = cnt[c] >= thr ? 1 : 0;
            }
            std::vector<int32_t> comp;
            std::vector<int64_t> sizes;
            const int K = vol::components6(mask, loc.n, comp, sizes);
            if (K == 0) {
                *error = "The AI found no teeth in this scan (toothless jaws are not supported).";
                return false;
            }
            std::vector<double> weight(static_cast<size_t>(K) + 1, 0.0);
            for (size_t c = 0; c < cells; ++c) {
                if (comp[c] > 0) {
                    weight[static_cast<size_t>(comp[c])] += cnt[c];
                }
            }
            const double wMax = *std::max_element(weight.begin() + 1, weight.end());
            // Main tooth components only: stray labels elsewhere would stretch
            // the box and move the height.
            int cmin[3] = {loc.n[0], loc.n[1], loc.n[2]}, cmax[3] = {-1, -1, -1};
            std::vector<std::pair<int, double>> heights;  // canonical z of the cell, weight
            for (int cz = 0; cz < loc.n[2]; ++cz) {
                for (int cy = 0; cy < loc.n[1]; ++cy) {
                    for (int cx = 0; cx < loc.n[0]; ++cx) {
                        const size_t c = (static_cast<size_t>(cz) * loc.n[1] + cy) * loc.n[0] + cx;
                        if (comp[c] > 0 && weight[static_cast<size_t>(comp[c])] >= 0.1 * wMax) {
                            const int q[3] = {cx, cy, cz};
                            for (int a = 0; a < 3; ++a) {
                                cmin[a] = std::min(cmin[a], q[a]);
                                cmax[a] = std::max(cmax[a], q[a]);
                            }
                            heights.emplace_back(cz, static_cast<double>(cnt[c]));
                        }
                    }
                }
            }
            std::sort(heights.begin(), heights.end());
            double total = 0.0;
            for (const auto& h : heights) {
                total += h.second;
            }
            double acc = 0.0, zc = 0.0;
            for (const auto& h : heights) {
                acc += h.second;
                if (acc >= 0.5 * total) {
                    zc = (h.first + 0.5) * loc.cell - 0.5;
                    break;
                }
            }
            for (int a = 0; a < 3; ++a) {
                const int P = mi.patchLps[a], S = grid.S[a];
                auto clampStart = [&](double v) {
                    return S <= P ? -((P - S) / 2) : std::clamp(static_cast<int>(std::lround(v)), 0, S - P);
                };
                starts[a].clear();
                if (a == 2) {
                    starts[a].push_back(clampStart(zc - 0.5 * P));
                } else {
                    const int mgn = static_cast<int>(std::ceil(cp.boxMarginMm / grid.step[a]));
                    const double lo = cmin[a] * loc.cell - mgn, hi = (cmax[a] + 1) * loc.cell + mgn;
                    const double ext = hi - lo;
                    const int n = ext <= P ? 1 : static_cast<int>(std::ceil((ext - P) / (0.5 * P))) + 1;
                    for (int k = 0; k < n; ++k) {
                        starts[a].push_back(clampStart(n == 1 ? 0.5 * (lo + hi) - 0.5 * P : lo + k * (ext - P) / (n - 1)));
                    }
                }
                std::sort(starts[a].begin(), starts[a].end());
                starts[a].erase(std::unique(starts[a].begin(), starts[a].end()), starts[a].end());
            }
            return true;
        };
        double crownTopsS = 0.0;
        auto crownsOf = [&]() {
            const double b0 = now();
            AiCrowns c = buildAiCrowns(vol, grid, m->box, mi, L, cp);
            crownTopsS += now() - b0;
            return c;
        };
        auto runCrowns = [&](AiCrowns& crowns, std::string* error) -> bool {
            for (int round = 0; round < 3; ++round) {
                if (m->box.logits.empty()) {
                    std::vector<std::array<int, 3>> tiles;
                    for (int sz : starts[2]) {
                        for (int sy : starts[1]) {
                            for (int sx : starts[0]) {
                                tiles.push_back({sx, sy, sz});
                            }
                        }
                    }
                    const int reused0 = m->seg.timing().tilesCached;
                    if (!m->seg.computeTiles(vol, grid, tiles, m->box,
                                             [&](double f, const std::string& s) { return report(0.30 + 0.38 * f, s); },
                                             input.cancel, error, &crownCache)) {
                        return false;
                    }
                    const int reused = m->seg.timing().tilesCached - reused0;
                    res.aiSummary += "Crown tiles: " + std::to_string(tiles.size()) + " (" +
                                     std::to_string(starts[0].size()) + " x " + std::to_string(starts[1].size()) +
                                     " x " + std::to_string(starts[2].size()) + ")" +
                                     (reused > 0 ? ", " + std::to_string(reused) + " of them reused" : std::string()) +
                                     ".\n";
                }
                crowns = crownsOf();
                if (!crowns.ok) {
                    return true;
                }
                // Crown tops on a face of the tiles' box: add tiles half a tile out.
                bool grew = false;
                for (int a = 0; a < 3; ++a) {
                    const int P = mi.patchLps[a], S = grid.S[a];
                    if (S <= P) {
                        continue;
                    }
                    const int nxt[2] = {std::max(0, starts[a].front() - P / 2), std::min(S - P, starts[a].back() + P / 2)};
                    if (crowns.touches[2 * a] && nxt[0] < starts[a].front()) {
                        starts[a].insert(starts[a].begin(), nxt[0]);
                        grew = true;
                    }
                    if (crowns.touches[2 * a + 1] && nxt[1] > starts[a].back()) {
                        starts[a].push_back(nxt[1]);
                        grew = true;
                    }
                }
                if (!grew) {
                    return true;
                }
                m->box = BoxLogits();
                res.aiSummary += "Crown tiles grown to cover the crowns.\n";
            }
            return true;
        };

        AiCrowns crowns;
        for (int attempt = 0; attempt < 2; ++attempt) {
            const LabelStats st = statsOf(m->loc);
            {
                std::ostringstream s;
                s << std::fixed << std::setprecision(1) << "Coarse AI pass at " << m->loc.scale
                  << "x (cm3): upper skull " << st.mm3[mi.labelUpperSkull] / 1000.0 << ", mandible "
                  << st.mm3[mi.labelMandible] / 1000.0 << ", teeth " << (st.mm3[upT] + st.mm3[loT]) / 1000.0
                  << "; " << m->loc.tilesRun
                  << (m->loc.centred ? " tiles centred on the teeth (the grid has " +
                                           std::to_string(m->loc.tilesTotal) + ")"
                                     : " of " + std::to_string(m->loc.tilesTotal) + " tiles run" +
                                           (cp.locateGrow ? " (grown from the teeth)" : " (all)"))
                  << (m->loc.note.empty() ? std::string() : "; centred tiles not used: " + m->loc.note) << "\n";
                res.aiSummary += s.str();
            }
            // One jaw or two is decided on the full-resolution crown tiles
            // (buildAiCrowns, step 2): with one jaw both tooth labels are this
            // jaw's teeth, with two the AI's own label is used.
            if (!layout(m->loc, &err)) {
                return fail(err);
            }
            if (!runCrowns(crowns, &err)) {
                res.aiSummary += m->seg.log();
                return fail(err);
            }
            // Full-resolution labels of a two-jaw scan: upper teeth below the
            // lower ones mean the scan's orientation tags are wrong; the labels
            // are then swapped. (On a one-jaw scan the labels are mixed anyway.)
            const double* bm = crowns.labelMm3;
            const double* bs = crowns.labelS;
            if (!crowns.oneJaw && bm[upT] >= 2000.0 && bm[loT] >= 2000.0 && bs[upT] < bs[loT] - 1.0 &&
                L.ownTeeth == (upperJaw ? upT : loT)) {
                std::swap(L.ownTeeth, L.otherTeeth);
                std::swap(L.ownBone, otherBone);
                reasons.push_back("The AI's upper and lower labels were upside down in this scan; check its orientation.");
                crowns = crownsOf();
            }
            const bool tooFew = !crowns.ok && !crowns.wrongJaw &&
                                (crowns.teethMm3 < cp.minCrownTopMm3 || crowns.crownTopMm3 < cp.minCrownTopMm3);
            if (tooFew && !crowns.oneJaw && bm[L.otherTeeth] >= 1000.0 && bm[L.ownTeeth] < cp.minCrownTopMm3) {
                return fail("The " + jawName + " teeth were not found in this scan (only " +
                            (upperJaw ? std::string("lower") : std::string("upper")) +
                            " teeth were). Check the jaw choice.");
            }
            if (tooFew && attempt == 0 && m->loc.scale > cp.locateFallbackScale) {
                // Retry finer: the locating pass may have put the tiles off the crowns.
                res.aiSummary += "Too few " + jawName + " crowns in the tiles; locating again at the fallback scale.\n";
                if (!locateTeeth(cp.locateFallbackScale)) {
                    res.aiSummary += m->seg.log();
                    return fail(err);
                }
                continue;
            }
            break;
        }
        if (m->offset != 0.0) {
            reasons.push_back("The AI found teeth only after shifting this scan's values by " + fixed(m->offset, 0) +
                              "; check the result.");
        }
        if (crowns.oneJaw) {
            res.aiSummary += "One jaw in the crown tiles: both tooth labels are the " + jawName + " teeth.\n";
        }
        for (const std::string& n : crowns.notes) {
            res.aiSummary += n + "\n";
        }
        res.aiSummary += m->seg.log();
        stage("ai-crowns");
        aiDetail("crowns", crownTopsS);
        crownCache.clear();  // the blended crown box (m->box) is kept; the raw tiles are not needed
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
        // The STL crop from its own thread, normally finished long before.
        const StlPrep prep = stlTask.get();
        if (stlFailed.load()) {
            return fail(stlError);
        }
        res.timings.emplace_back("stl-prep (parallel)", prep.seconds);
        RegistrationSettings eff = settings;
        eff.occlusalUpWorld[0] = crowns.upLps.x;
        eff.occlusalUpWorld[1] = crowns.upLps.y;
        eff.occlusalUpWorld[2] = crowns.upLps.z;
        if (settings.stlAsLoaded) {
            eff.crownCrop.method = RegistrationSettings::CrownCrop::Method::Off;
        }
        RegistrationModel model;
        model.configureDiagnostics(eff.enableDiagnostics, QString::fromStdString(eff.diagnosticsDirectory));
        const RegistrationResult r =
            model.computeTransform(input.sourceStl, target, target, true, eff, &prep.source);
        stage("teaser-icp");
        if (!r.searchSummary.empty()) {
            res.aiSummary += r.searchSummary + "\n";
        }
        res.searchSummary = r.searchSummary;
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
