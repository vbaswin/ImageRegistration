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

    // ---- Stage 3: crown-band extraction from the STL (C + D) ----
    //
    // The gum surface is estimated as a grayscale morphological opening of the
    // occlusal height field, and the crop cuts AT that surface instead of a
    // fixed depth below the cusps. That is the whole difference: an opening is
    // blind to absolute height and sees only what rises above its own
    // surroundings at crown scale, so a palate, a plaster flange or a
    // retromolar plateau reads as background however high it sits.
    //
    // Every number here is anatomy, not scanner calibration.
    struct CrownCrop {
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
    bool autoResidualValid = false;
    double autoResidualRms = 0.0;        // over the best 50% of points
    double autoResidualP50 = 0.0;        // median, mm
    double autoResidualWithin05 = 0.0;   // percent under 0.5 mm
    int autoResidualPoints = 0;
};

}  // namespace ImageRegistration
