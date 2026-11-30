#pragma once

// Public types of the automatic STL -> CBCT/CT registration module. See
// RegistrationUsage.txt for the VTPS guide and AUTO_REGISTRATION_PLAN.md
// ("Redesign 2026-11-26") for the method:
//   STL crowns (classical crop) and CBCT crown tops (DentalSegmentator AI,
//   placed on the scan's own outer surface) -> FPFH + TEASER++ -> cascaded ICP.

#include <vtkImageData.h>
#include <vtkMatrix4x4.h>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

#include <atomic>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace ImageRegistration {

enum class Jaw { Upper, Lower };

struct RegistrationInput {
    // The intraoral / model scan, in millimetres, in any frame.
    vtkSmartPointer<vtkPolyData> sourceStl;

    // The CBCT/CT volume. Read only; pass a shallow copy when running on a
    // worker thread. One scalar component, any scalar type.
    vtkSmartPointer<vtkImageData> targetImage;

    // Maps voxel index (i, j, k, 1) to DICOM patient coordinates (LPS, mm).
    // Its columns must be orthogonal (gantry tilt rectified by the host) and
    // their lengths equal to the voxel spacing.
    vtkSmartPointer<vtkMatrix4x4> indexToLps;

    // The operator's choice. Never guessed.
    Jaw jaw = Jaw::Upper;

    // Called from the thread that runs the registration: fraction in [0, 1]
    // and a short stage name. May be empty.
    std::function<void(double, const std::string&)> progress;

    // Set to true from any thread to cancel. May be null. TEASER++ and ICP
    // cannot be interrupted; the cancel takes effect after them.
    const std::atomic<bool>* cancel = nullptr;
};

enum class ComputeDevice { Auto, CpuOnly, GpuOnly };

// The CBCT side (aicrowns.h). Provisional values; plan step R7 calibrates
// them on the five ground-truth cases.
struct CrownTopParams {
    // Locating pass: DentalSegmentator over the whole scan at this multiple of
    // its spacing, no tile overlap. At 2x it finds every tooth (it may mix up
    // upper and lower, which the full-resolution crown tiles then resolve);
    // 2.5x already loses teeth (4 ground-truth scans, plan "AI speed"). If it
    // finds no teeth, the pass is repeated at the fallback scale.
    double locateScale = 2.0;
    double locateFallbackScale = 1.25;

    // Which locating tiles run (2026-11-27, kept only if the bench matches
    // the full pass). Tiles are tried brightest first until locateSeedMm3 of
    // teeth is found; after that only tiles that teeth come within
    // locateGrowMarginMm of, or that are at least locateBrightShare as bright
    // as the brightest tile with teeth, run. Labels in the tiles that run are
    // identical; only teeth labels far from all the others are left out.
    // Less teeth than the seed in the bright tiles: every tile runs, as before.
    // false: every tile runs (the pass before 2026-11-27).
    bool locateGrow = true;
    double locateGrowMarginMm = 20.0;
    double locateSeedMm3 = 1000.0;
    double locateBrightShare = 0.25;
    // Locating tiles centred on the teeth (2026-11-30, plan "AI speed 2";
    // kept only if the bench accuracy is not worse): one tile on the densest
    // bright region (enamel), then tiles laid over the teeth found until none
    // lie within locateCentredMarginMm of the tiles' faces; 1-3 tiles instead
    // of 6-18. Fewer than locateSeedMm3 of teeth in the first tile: the grid
    // pass above. Only at locateScale; the fallback scale uses the grid.
    // Bench switch "locate_mode": "grid" | "teeth".
    bool locateCentred = true;
    double locateCentredMarginMm = 10.0;

    // Full-resolution crown tiles: one row centred on the teeth's median
    // height, covering the box of all teeth plus this margin.
    double boxMarginMm = 10.0;

    // Crown top: tooth voxels within crownDepthMm below the local top, which
    // is the highest tooth point within topRadiusMm in the occlusal plane.
    // Clinical crowns stand 6-10 mm above the gum; deeper the CBCT shows tooth
    // where the STL shows gum. Chosen by the bench (8 ground-truth jaws, plan
    // "TEASER++ inputs"): every jaw fits best at 5 mm, residuals grow with
    // depth (e.g. ansh lower 0.57 / 0.73 / 0.92 mm at 5 / 6 / 7 mm), and bashir
    // lower drifts 3-4 degrees at 6-7 mm. AJAY lower, CBCT points to the STL:
    //   5 mm: median 0.56, 10% > 1.5 mm;  6 mm: 0.60, 13%;  7 mm: 0.67, 19%;  8 mm: 0.75, 24%.
    double crownDepthMm = 5.0;
    double topRadiusMm = 2.5;

    // Trim the STL crown crop by the same rule (top crownDepthMm under its own
    // cusp envelope, along its occlusal-up) so that TEASER++ and ICP compare
    // the same part of each crown. The deeper STL parts, toward the gum line,
    // had a CBCT surface point within 1 mm for only 69% of their vertices
    // (AJAY lower), against 81% within the top 5 mm.
    bool trimStlToCrownTops = true;

    // Outer-surface points are kept within this of the crown-top surface.
    double shellMm = 1.0;

    // One jaw or two in the crown tiles (aicrowns.cpp, step 2). With both jaws
    // the AI's upper/lower labels are right; with one jaw (a segmented
    // Mandible/Maxilla export, a crop) it calls 25-81% of that jaw's teeth the
    // other jaw's, so all teeth are used. Two jaws when the crown band of ALL
    // teeth (top crownDepthMm along the patient axis) lies at least
    // twoJawMinBandOffsetMm beyond the own label's band - it is then the other
    // jaw's root tips - and at least twoJawMinBoneShare of its top faces AI bone
    // 1-2 mm further out. Measured (plan "Segmented inputs", 60 jaws): offset
    // +7.2 to +25.9 mm on 21 two-jaw scans, -8.1 to +0.9 mm on 39 one-jaw
    // exports; bone share 0.28-0.79 vs 0.00-0.18. The bone test is skipped when
    // the tiles hold less bone than boneTestMinMm3 (a teeth-only volume).
    double twoJawMinBandOffsetMm = 4.0;
    double twoJawMinBoneShare = 0.20;
    double boneTestMinMm3 = 2000.0;

    // The occlusal plane (through the cusp tips) is fitted starting from the
    // patient axis and may tilt this far from it; a larger tilt keeps the last
    // accepted normal. On one-jaw scans the roots-to-crowns direction must lie
    // within maxCrownDirectionDeg of the chosen jaw's crown side, or the scan
    // holds the other jaw (one-jaw exports: 7-55 deg).
    double maxOcclusalTiltDeg = 45.0;
    double maxCrownDirectionDeg = 90.0;

    // Too little crown top or outer surface means no usable teeth: an error.
    double minCrownTopMm3 = 300.0;
    int minSurfacePoints = 1500;

    // Volume checks: axes further than this from the patient axes, or slices
    // thicker than this, are outside the AI's training and lower confidence.
    double maxObliqueDeg = 30.0;
    double maxSliceMm = 1.25;
};

struct ConfidenceParams {
    double maxResidualP50Mm = 0.5;  // median CBCT crown point -> placed STL, after ICP
    double minWithin05 = 50.0;      // percent of CBCT crown points within 0.5 mm
};

struct RegistrationSettings {
    // ---- AI (dentalsegmenter.h) ----
    // Folder holding model.json, the ONNX file and the self-test files.
    std::string modelDirectory;
    // Folder holding onnxruntime.dll and DirectML.dll. Empty = the folder of
    // the running executable.
    std::string runtimeDirectory;
    // Writable folder for the per-device self-test verdicts and timings.
    std::string cacheDirectory;
    // Auto uses the faster self-tested device; the other two are for tests.
    ComputeDevice device = ComputeDevice::Auto;
    int cpuThreads = 0;  // 0 = physical cores

    // The STL is already cut down to the crowns: use it as loaded
    // (crownCrop.method = Off).
    bool stlAsLoaded = false;

    CrownTopParams crowns;
    ConfidenceParams confidence;

    // ---- STL crop, TEASER++ and ICP (registrationmodel.cpp, as before) ----
    // Set by the engine: unit vector from the gums toward the crowns of the
    // CBCT teeth, in the frame of the target points (LPS).
    double occlusalUpWorld[3] = {0.0, 0.0, 0.0};

    // ---- Stage 3: crown extraction from the STL ----
    struct CrownCrop {
        // Which crop runs.
        //   Classical - 3-D tooth/gum segmentation of the mesh itself
        //               (registration/stlcrownsegmenter.h). The default.
        //   Legacy    - the 2.5-D height-field crop further down
        //               (selectCrownBand), kept for A/B comparison.
        //   Off       - the STL is used exactly as loaded, for scans already
        //               cut down to the crowns. Only the occlusal axis is
        //               estimated from it.
        // If Classical cannot level the scan or its crowns fail the sanity
        // gates, Legacy runs instead and the result message says so.
        enum class Method { Classical, Legacy, Off };
        Method method = Method::Classical;

        // ---- Classical ----
        // Every number is millimetres or anatomy, never a scanner calibration.
        // Measured on 20 Dolphin arches (closed bases, open flanges, brackets,
        // stray plates); see STL_CROWN_EXTRACTION_NOTES.md sections 7-8.
        struct Classical {
            // Pieces that are not anatomy: a connected piece under this share
            // of the total area is debris, and one thinner than this is a flat
            // plate exported along with the model.
            double junkMinAreaFraction = 0.01;
            double junkMinThicknessMm = 0.3;

            // Exactly flat regions - model bases, trimming flaps, plates.
            // Anatomy is never flat to within 2 degrees over 20 mm2, so these
            // neither vote for the axis nor yield cusp tips, and they are gum.
            double flatMinAreaMm2 = 20.0;
            double flatMaxAngleDeg = 2.0;

            // Levelling. The rough part of the surface (the top 20 % by
            // curvature at 0.8 mm) is the teeth, and the side those faces
            // look towards is occlusal: no open mesh boundary is needed, so a
            // model with a closed base levels like any other.
            double roughnessScaleMm = 0.8;
            double roughQuantile = 0.80;

            // An open scan cannot prove its triangle winding, but its free edge
            // is the gum or flange edge and must end up below the teeth. The
            // levelling is redone with the winding reversed only when the free
            // edge sits at least this far ABOVE the mean height, and the redo
            // is kept only if it puts the edge this far below. Measured: the
            // free edge sat 3.9-8.7 mm below on all 15 open arches.
            double windingEvidenceMm = 2.0;

            // Cusp tips: maxima of the occlusal height field (1 mm cells) that
            // stand 1 mm above everything else within 3 mm. The robust plane
            // through them is the occlusal plane. It is accepted only if at
            // least 6 tips agree, spread like an arch rather than along one
            // edge, and the teeth still face up within 45 degrees.
            double tipCellMm = 1.0;
            double tipRadiusMm = 3.0;
            double tipProminenceMm = 1.0;
            int minCuspTips = 6;
            double minTipSpreadMm = 5.0;
            double maxFacingDeviationDeg = 45.0;
            double maxTiltStepDeg = 30.0;

            // Segmentation: a random walk from tooth seeds and gum seeds,
            // slowed across concave creases - the gingival margin is one.
            // Edge weight exp(-beta * concavity), concavity in 1/mm measured
            // with normals smoothed over 0.5 mm, never below the floor.
            double creaseScaleMm = 0.5;
            double creaseBetaMm = 10.0;
            double creaseWeightFloor = 1e-3;

            // Tooth seeds: within 1.2 mm of a cusp tip, and the occlusal
            // envelope - anything within 1.5 mm below the occlusal surface and
            // 10 mm of a tip. Incisal edges are rarely strict maxima, so
            // without the envelope whole incisors go unseeded.
            double tipSeedRadiusMm = 1.2;
            double envelopeBandMm = 1.5;
            double envelopeReachMm = 10.0;

            // Gum seeds: deeper than any clinical crown below the occlusal
            // surface, further than 14 mm from every tip (palate centre,
            // vestibule floor, base land), or on the scan's free edge more than
            // 4 mm down.
            double gumDepthMm = 13.0;
            double boundaryGumDepthMm = 4.0;
            double farFromTipsMm = 14.0;

            double solverTolerance = 1e-5;
            int solverMaxIterations = 6000;

            // Sanity gate on the result. A full arch measured 1431-2679 mm2 of
            // crown surface (triangles wholly on the crowns); the lower bound
            // still admits a short segment.
            double minCrownAreaMm2 = 400.0;
            double maxCrownAreaMm2 = 5000.0;

            // Share of the rough (tooth) surface facing away from occlusal-up
            // above which the STL is taken to hold both arches; registration
            // then stops and asks for one arch.
            double bothArchesMaxDownShare = 0.30;
        } classical;

        // ---- Legacy (2.5-D height field, options C + D) ----
        //
        // The gum surface is estimated as a grayscale morphological opening of
        // the occlusal height field, and the crop cuts AT that surface instead
        // of a fixed depth below the cusps. An opening is blind to absolute
        // height and sees only what rises above its own surroundings at crown
        // scale, so a palate, a plaster flange or a retromolar plateau reads as
        // background however high it sits.
        //
        // Every number here is anatomy, not scanner calibration.

        // Occlusal grid. 1 mm resolves the interproximal grooves that separate
        // touching crowns; the 2 mm the old crop used did not.
        double cellSizeMm = 1.0;

        // Structuring radius of the background estimate. It must exceed half
        // the bucco-lingual width of the dentition band (~5.5 mm at the molars)
        // so that no disk of this size fits on top of the arch, and stay under
        // half the shortest span that should still read as background. 8-12 mm
        // all behaved the same on the reference arches.
        double backgroundRadiusMm = 9.0;

        // The background may not sit further than this below the surface. A
        // mandibular model's lingual trench is ~20 mm deep and would otherwise
        // drag the estimate down with it, so the cut would take 20 mm of
        // gingiva along with the crown. No clinical crown stands more than
        // about 12 mm above its gingival margin. Measured: retained vertices
        // fell 63.9% -> 48.9% on the ramandeep mandible, and changed by less
        // than 0.5% on every other reference arch.
        double maxCrownReliefMm = 12.0;

        // Hysteresis on the elevation above the background. A cell at or above
        // `seed` starts a crown; the region then grows through cells at or
        // above `flood`, which carries it down the crown walls.
        double seedElevationMm = 2.5;
        double floodElevationMm = 0.75;

        // A basin has to rise this far above the background somewhere, and
        // cover this much occlusal area, to be a tooth rather than speckle or a
        // low swell of gingiva.
        double minBasinReliefMm = 3.0;
        double minBasinAreaMm2 = 18.0;

        // Upper bounds on a basin. OFF by default (<= 0 disables), and that is
        // deliberate: measured on this dataset neither footprint nor inscribed
        // radius separates crowns from broad non-tooth structures. Real molars
        // reached 210 mm2 / 7.7 mm while a palatal mass measured 281 mm2 /
        // 7.1 mm, so any cap tight enough to reject the palate also drops real
        // teeth. The palate and the retromolar region need the arch corridor
        // (option E) or CBCT calibration (option G), not a size cap. Left here
        // because they cost nothing and a future arch may want them.
        double maxBasinAreaMm2 = 0.0;
        double maxBasinRadiusMm = 0.0;

        // The cut sits this far above the estimated gum surface.
        double cutOffsetMm = 0.5;

        // Sanity gates on the result. A full arch is 14-16 crowns covering
        // 1345-1641 mm2, measured from the CBCT tooth labels of four patients.
        // Outside these the crop is reported implausible so the caller can say
        // so rather than registering against gingiva.
        int minCrowns = 3;
        int maxCrowns = 24;
        double minFootprintMm2 = 250.0;
        double maxFootprintMm2 = 2600.0;
    } crownCrop;

    // Stage 4: both clouds are thinned to this voxel size (mm) for the FPFH
    // features and TEASER++; the cascaded ICP refines on the full clouds.
    double teaserVoxelMm = 0.6;

    // Stage 4 multi-start ICP. Around each rough pose (the two arch frames
    // and TEASER), every combination of turns about the CBCT occlusal axis
    // and shifts along and across the arch. An ICP start converges only from
    // about +-4 deg and +-2-3 mm (probe 2026-11-27), and with the old grid
    // (each direction alone: +-4/+-8 deg, +-3 mm) 14 of 22 raw jaws won at
    // its edge, so the steps stay within the basin and the range is wider.
    // Every start first gets screenIterations of ICP; the best screenKeep
    // (by median) then get the full refinement and the score that picks the
    // pose. screenIterations 0: every start gets the full refinement.
    // Bench 2026-11-27 (64 jaws): the dense grid changed no residual by more
    // than 0.02 mm in 60 of 63 jaws, no confidence flag and no export's
    // agreement with its raw pose; bashir lower took an equal-score fit
    // 3.4 mm from the Dolphin pose instead of 1.7 mm; +1.5 s. The cascaded
    // ICP (first gate 10 mm) already pulls nearby starts into the same fit.
    // So the old grid stays the default; dense = true (bench "start_grid":
    // "dense") for experiments.
    struct MultiStart {
        bool dense = false;
        double turnMaxDeg = 12.0, turnStepDeg = 4.0;
        double alongMaxMm = 6.0, alongStepMm = 3.0;
        double acrossMaxMm = 4.0, acrossStepMm = 2.0;
        int screenIterations = 10;
        int screenKeep = 24;
    } multiStart;

    // Stage 4b wide search (2026-11-30). The CBCT crown points (1 mm) are
    // pulled onto a distance map of the STL crowns from starts all round the
    // CBCT occlusal axis (every turnStepDeg) and shifted 0, +-shiftMm (per
    // step, shiftSteps a side) along and across the arch from the centroid
    // match, the closest keepShare of the points fitted; each fit is scored by
    // the median CBCT->STL crown distance. The Stage 4 winner and up to
    // maxFinalists distinct wide fits (more than distinctMm apart, median
    // within (1 + finalistMargin) x the best) each go through Stage 5 + 6; a
    // wide fit replaces the Stage 4 fit only when its final median is at
    // least minFinalGain lower.
    // Why: a partial CBCT crown set (rajeev lower: front teeth and left
    // molars) left every Stage 4 start in a fit 20 mm off (median 2.05 mm);
    // the wide search finds 0.79 mm from any start rotation.
    // Bench 2026-11-30 (77 jaws): rounding alone moves the final median of
    // one fit by up to 2 % (95 % of jaws < 0.8 %), and switching on smaller
    // gains moved bashir lower to its other fit (3.3 mm from the Dolphin pose
    // instead of 1.7); every switch of 2.4 % or more that has a reference
    // (Dolphin, the jaw's exports) improved. Of 13 jaws gaining >= 2 %, the
    // first wide finalist gets 11; the 2nd and 3rd added the phantom and arju
    // lower (2.1 %, then 0.6 mm from its own exports instead of 0.3), at
    // ~0.5 s per final. So one finalist.
    struct WideSearch {
        bool enabled = true;
        double turnStepDeg = 20.0;
        double shiftMm = 10.0;
        int shiftSteps = 1;
        double mapVoxelMm = 0.5;
        double mapMarginMm = 15.0;
        double keepShare = 0.8;
        int iterations = 15;
        double maxTiltDeg = 45.0;  // fits tilted further from the occlusal axis are dropped
        int maxFinalists = 1;
        double distinctMm = 1.0;
        double finalistMargin = 0.5;
        double minFinalGain = 0.02;  // share of the current choice's final median
    } wideSearch;

    // Stage 6: true = the same annealed trimmed point-to-plane ICP as PCL's
    // (same correspondences, rejector, solver and stop rules) with the
    // KD-trees built once and the nearest-point searches in parallel;
    // false = PCL's own loop (bench "final_icp": "pcl").
    bool fastFinalIcp = true;

    // Stage 5: mutual-support radius.
    double mutualSupportRadiusMm = 1.5;

    bool enableDiagnostics = false;
    std::string diagnosticsDirectory;
};

struct RegistrationScores {
    // After ICP, from each CBCT crown point to the placed STL crowns.
    double residualRmsMm = 0.0;  // trimmed RMS over the best 50 %
    double residualP50Mm = 0.0;
    double within05 = 0.0;       // percent within 0.5 mm
    int crownPoints = 0;         // CBCT crown points measured
    // The CBCT side: the measured outer-surface level (in the scan's stored
    // values) and the crown-top volume.
    double surfaceLevel = 0.0;
    double crownTopMm3 = 0.0;
};

struct RegistrationResult {
    // A transform was produced (and should be applied). False = error,
    // nothing applied; read `message`.
    bool success = false;
    std::string message;

    // Written by RegistrationModel: STL -> the frame of the target points,
    // which the engine passes in LPS. Hosts use stlToData / stlToLps.
    vtkSmartPointer<vtkMatrix4x4> transformMatrix = vtkSmartPointer<vtkMatrix4x4>::New();
    std::string stlCropMethod;
    std::string stlCropSummary;
    std::string searchSummary;  // Stage 4b and the finals, one line
    bool autoResidualValid = false;
    double autoResidualRms = 0.0;        // over the best 50% of points
    double autoResidualP50 = 0.0;        // median, mm
    double autoResidualWithin05 = 0.0;   // percent under 0.5 mm
    int autoResidualPoints = 0;

    // STL -> the vtkImageData's own physical frame (origin + direction *
    // index * spacing), i.e. what VTK renders. May include a reflection if
    // the index axes are left-handed in patient space.
    vtkSmartPointer<vtkMatrix4x4> stlToData = vtkSmartPointer<vtkMatrix4x4>::New();
    // STL -> DICOM patient coordinates (LPS). Always a proper rigid motion.
    vtkSmartPointer<vtkMatrix4x4> stlToLps = vtkSmartPointer<vtkMatrix4x4>::New();

    // When false the host applies the result and shows its scores in red.
    bool confident = false;
    std::vector<std::string> reasons;

    std::string path;        // what ran, e.g. "ai-teaser-icp"
    std::string device;      // what ran the AI
    std::string modelHash;   // SHA-256 of the ONNX file (first 16 hex digits)
    RegistrationScores scores;
    std::vector<std::pair<std::string, double>> timings;  // stage, seconds

    std::string stlSummary;
    std::string volumeSummary;
    std::string aiSummary;
};

}  // namespace ImageRegistration
