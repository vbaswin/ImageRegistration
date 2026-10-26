#pragma once

#include <vtkImageData.h>
#include <vtkMatrix4x4.h>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

#include <memory>
#include <string>

namespace ImageRegistration {

class ToothLabelVolume;

struct RegistrationInput {
    vtkSmartPointer<vtkPolyData> sourceStl;
    vtkSmartPointer<vtkImageData> targetImage;

    // Null means no usable label file sat beside the DICOM folder, so the
    // engine takes the old threshold path instead.
    std::shared_ptr<const ToothLabelVolume> toothLabels;
};

struct RegistrationSettings {
    // Calibrated, not guessed, and NOT a tissue selector. The masked volume
    // steps from tooth to -1000 in a single voxel, so this positions the
    // contour WITHIN that voxel. Swept against the CBCT->STL residual: at 400
    // the pulp chamber falls below the isovalue and a spurious surface is
    // contoured inside every tooth (P50 1.39 mm); below about -350 the surface
    // pins to the flat mask face and the normals degrade (P50 0.35 mm at -900).
    //
    // MainWindow seeds the "Full jaw isovalue" spin box from this value, so
    // this is the single source of truth - changing it here does change what
    // Auto Register uses.
    double fullJawIsoValue = -350.0;

    // ---- fallback path only (no label file) ----
    // Retained because the label file carries a temp_ prefix and may be treated
    // as scratch upstream. thresholdMin/Max encode one machine and one protocol
    // and are not meaningful when labels are available.
    //
    // enamelIsoValue is 400, not 1800, and that is deliberate: vtkImageThreshold
    // runs with ReplaceOutOn() only, so in-range voxels keep their original
    // values and the field is {-1000} u [1800, 6000]. The contour value merely
    // has to sit in that gap, which is why 400 works.
    double enamelIsoValue = 400.0;
    double thresholdMin = 1800.0;
    double thresholdMax = 6000.0;

    // Filled by the engine from the tooth labels: unit vector from crest toward
    // crowns in the target volume's frame. All zeros when unknown (fallback).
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

    // Stage 5: mutual-support radius.
    double mutualSupportRadiusMm = 1.5;

    bool imageAlreadyThresholded = false;
    bool enableDiagnostics = false;
    std::string diagnosticsDirectory;
};

struct RegistrationResult {
    bool success = false;
    std::string message;

    vtkSmartPointer<vtkMatrix4x4> transformMatrix =
        vtkSmartPointer<vtkMatrix4x4>::New();

    bool coarseIcpConverged = false;
    bool fineIcpConverged = false;
    double coarseFitnessScore = 0.0;
    double fineFitnessScore = 0.0;

    // Automatic self-check: distance from every CBCT crown point to the nearest
    // registered STL point. Independent of the manual point picking, and based
    // on tens of thousands of points rather than a handful, so it is the better
    // number of the two - but it only measures the surfaces the pipeline chose
    // to register, whereas picked points can be placed anywhere.
    // Which STL crown crop ran ("classical", "legacy", "off", or
    // "legacy, after classical failed") and one line on what it found.
    std::string stlCropMethod;
    std::string stlCropSummary;

    bool autoResidualValid = false;
    double autoResidualRms = 0.0;        // over the best 50% of points
    double autoResidualP50 = 0.0;        // median, mm
    double autoResidualWithin05 = 0.0;   // percent under 0.5 mm
    int autoResidualPoints = 0;
};

}  // namespace ImageRegistration
