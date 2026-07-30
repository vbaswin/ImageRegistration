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

    // Stage 3: how far below each occlusal cell's own top the STL is kept.
    // Deliberately generous - Stage 5 does the exact trimming.
    double stlCropDescentMm = 10.0;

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
