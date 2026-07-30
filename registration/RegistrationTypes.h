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
    // Calibrated, not guessed. The masked volume steps from tooth to -1000 in a
    // single voxel, so this positions the contour WITHIN that voxel rather than
    // selecting a tissue. Swept against the CBCT->STL residual: 400 leaves the
    // pulp chamber below the isovalue and so contours a spurious surface inside
    // every tooth (P50 1.39 mm); below -300 the surface pins to the flat mask
    // face and the normals degrade (P50 0.35 mm at -900). -300 is the minimum.
    double fullJawIsoValue = -300.0;

    // ---- fallback path only (no label file) ----
    // Retained because the label file carries a temp_ prefix and may be treated
    // as scratch upstream. These numbers encode one machine and one protocol;
    // they are not meaningful when labels are available.
    double enamelIsoValue = 1800.0;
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
};

}  // namespace ImageRegistration
