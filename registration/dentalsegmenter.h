#pragma once

// DentalSegmentator (nnU-Net v2, 3d_fullres, fold 0) through ONNX Runtime, on
// a self-tested DirectML GPU or the CPU - whichever passed and is faster. The
// method is identical on every PC (fp32, the same tiles, data-driven
// decisions); only the time differs. See AUTO_REGISTRATION_PLAN.md sections
// 2 (step 4), 3 and 4.

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "RegistrationTypes.h"
#include "cbctvolume.h"
#include "regmath.h"

namespace ImageRegistration {

struct ModelInfo {
    std::string name;
    std::string onnxFile;
    std::string onnxSha256;
    // Optional 2-D form of the same network (same weights, input and output;
    // export_onnx.py TwoDForm). Each device self-tests both forms and keeps
    // the faster one that passes.
    std::string onnx2dFile;
    std::string onnx2dSha256;
    int transposeForward[3] = {0, 1, 2};  // nnU-Net, relative to SimpleITK (z, y, x)
    int patch[3] = {0, 0, 0};             // tensor order
    double spacing[3] = {1.0, 1.0, 1.0};  // tensor order, mm
    double clipLow = -1024.0, clipHigh = 3071.0, mean = 0.0, stdDev = 1.0;
    int numClasses = 6;
    int labelUpperSkull = 1, labelMandible = 2, labelUpperTeeth = 3, labelLowerTeeth = 4;
    double tileStep = 0.5;
    double sigmaScale = 0.125;
    double gaussianMax = 10.0;
    bool useMirroring = false;
    std::vector<int> mirrorAxes;
    double minIslandMm3 = 60.0;
    std::string selftestInput, selftestReference;
    double selftestMaxAbsLogit = 0.01, selftestMinAgreement = 0.9999;

    // Derived: tensor dim d holds canonical (LPS-aligned) axis tensorToLps[d].
    int tensorToLps[3] = {0, 1, 2};
    int patchLps[3] = {0, 0, 0};
    double spacingLps[3] = {1.0, 1.0, 1.0};
};

// The AI grid of one volume: index axes permuted/flipped onto the patient
// axes (x, y, z of LPS) and resampled to the model spacing as nnU-Net does.
struct CanonicalGrid {
    int axisOf[3] = {0, 1, 2};  // index axis feeding canonical axis c
    bool flip[3] = {false, false, false};
    int n[3] = {0, 0, 0};       // index samples along axisOf[c]
    int S[3] = {0, 0, 0};       // canonical samples
    double step[3] = {1, 1, 1}; // mm per canonical voxel
    double scale = 1.0;
    double obliqueDeg = 0.0;
    rm::Affine canonToIndex, canonToLps, lpsToCanon;
    double voxelMm3() const { return step[0] * step[1] * step[2]; }
};

// Averaged logits on the canonical box [lo, hi):
// logits[((c * nz + z) * ny + y) * nx + x] with x = canonical x - lo[0] etc.
struct BoxLogits {
    int lo[3] = {0, 0, 0}, hi[3] = {0, 0, 0};
    int C = 0;
    std::vector<float> logits;
    int dim(int a) const { return hi[a] - lo[a]; }
    size_t voxels() const { return static_cast<size_t>(dim(0)) * dim(1) * dim(2); }
    bool contains(int x, int y, int z) const {
        return x >= lo[0] && x < hi[0] && y >= lo[1] && y < hi[1] && z >= lo[2] && z < hi[2];
    }
};

// Whole-volume, coarse AI pass (`scale` x the model spacing, no tile
// overlap): counts of argmax labels 1..4 on cells of `cell` main-grid
// voxels. One count = one voxel of the pass, (scale)^3 main-grid voxels.
struct LocalisationResult {
    int cell = 4;
    double scale = 2.0;
    int n[3] = {0, 0, 0};
    std::vector<uint32_t> counts[5];
    int tilesRun = 0;    // tiles the AI ran (all-air ones are skipped)
    int tilesTotal = 0;  // tiles of the whole-scan grid
    bool centred = false;  // tiles centred on the teeth (LocateOptions::centred), not the grid
    std::string note;      // why the centred tiles were not used, if they were tried
};

// Raw logits of tiles already run, by canonical tile start, on one grid and
// one value offset (the caller clears it when either changes). A grown tile
// set then runs only its new tiles and blends all of them in the same order,
// so the result equals running the whole set at once.
struct TileCache {
    std::map<std::array<int, 3>, std::shared_ptr<std::vector<float>>> logits;
    void clear() { logits.clear(); }
};

// Time spent in the AI calls since resetTiming(), for the timing lines.
struct AiTiming {
    double resampleS = 0.0;  // the scan resampled onto the AI grid
    double brightS = 0.0;    // locating: bright-voxel level and per-tile counts
    double loopS = 0.0;      // the tile loop: AI runs, input filling, blending
    double waitS = 0.0;      // part of the loop spent waiting for the AI to finish a tile
    double finishS = 0.0;    // averaging after the last tile
    int tilesRun = 0, tilesCached = 0;
};

// Which tiles the locating pass runs (CrownTopParams::locate*).
struct LocateOptions {
    bool grow = true;
    double growMarginMm = 20.0;
    double seedMm3 = 1000.0;
    double brightShare = 0.25;
    // Tiles centred on the teeth instead of the whole-scan grid: one tile on
    // the densest bright region, then tiles laid over the teeth found until
    // none lie within centredMarginMm of the tiles' faces. Fewer than seedMm3
    // of teeth in the first tile: the grid pass (grow) runs instead.
    bool centred = true;
    double centredMarginMm = 10.0;
    // A centred tile with at least this much teeth starts the layout (one-jaw
    // crops hold little); with less, the next tile moves towards the teeth
    // (the teeth found, else the bottom of the upper skull or the top of the
    // mandible), at most 3 times, before the grid pass takes over.
    double centredAcceptMm3 = 300.0;
};

class DentalSegmenter {
   public:
    struct Config {
        std::string modelDir, runtimeDir, cacheDir;
        ComputeDevice device = ComputeDevice::Auto;
        int cpuThreads = 0;
    };
    // Returns false to cancel.
    using Progress = std::function<bool(double, const std::string&)>;

    DentalSegmenter();
    ~DentalSegmenter();
    DentalSegmenter(const DentalSegmenter&) = delete;
    DentalSegmenter& operator=(const DentalSegmenter&) = delete;

    // Loads the runtime and the model, runs or reuses the self-tests and picks
    // the device. Cheap after the first successful call with the same config.
    bool ensureReady(const Config& config, std::string* error);

    const ModelInfo& model() const;
    std::string deviceDescription() const;
    std::string modelHash16() const;
    std::string log() const;  // what the runtime did, for the result summary
    int tilesRun() const;

    CanonicalGrid makeGrid(const CbctVolume& vol, double scale) const;
    static std::vector<int> tileStarts(int S, int P, int step);

    // Averaged logits on [lo, hi) of `grid`. Where `previous` (same grid)
    // covers part of the box its values are reused and only tiles touching the
    // rest are run, so the result equals a whole-volume fixed-grid run there.
    bool computeBox(const CbctVolume& vol, const CanonicalGrid& grid, const int lo[3], const int hi[3],
                    const BoxLogits* previous, BoxLogits& out, const Progress& progress,
                    const std::atomic<bool>* cancel, std::string* error);

    // Averaged logits of exactly these tiles (canonical start positions,
    // e.g. one row on the crowns) on the box they span, clipped to the grid.
    // Voxels no tile reached are background. With `cache`, tiles it holds
    // are not run again and the tiles run now are added to it.
    bool computeTiles(const CbctVolume& vol, const CanonicalGrid& grid, const std::vector<std::array<int, 3>>& tiles,
                      BoxLogits& out, const Progress& progress, const std::atomic<bool>* cancel,
                      std::string* error, TileCache* cache = nullptr);
    bool localise(const CbctVolume& vol, const CanonicalGrid& mainGrid, double scale, const LocateOptions& opt,
                  LocalisationResult& out, const Progress& progress, const std::atomic<bool>* cancel,
                  std::string* error);

    const AiTiming& timing() const;
    void resetTiming();

   private:
    bool runTodo(const CbctVolume& vol, const CanonicalGrid& g, const std::vector<std::array<int, 3>>& todo,
                 BoxLogits& res, bool reuse, const int dl[3], const int dh[3], const Progress& progress,
                 const std::atomic<bool>* cancel, std::string* error, TileCache* cache);
    // 1: done; 0: run the grid pass instead (out.note says why); -1: error.
    int localiseCentred(const CbctVolume& vol, const CanonicalGrid& g, const LocateOptions& opt,
                        const std::vector<int> cellOf[3], LocalisationResult& out, const Progress& progress,
                        const std::atomic<bool>* cancel, std::string* error);
    struct Impl;
    std::unique_ptr<Impl> m;
};

}  // namespace ImageRegistration
