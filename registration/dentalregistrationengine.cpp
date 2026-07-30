#include "DentalRegistrationEngine.h"

#include <QString>

#include "VtkImageSurfaceExtractor.h"
#include "registrationmodel.h"
#include "toothlabelvolume.h"

namespace ImageRegistration {
namespace {

bool isEmpty(vtkPolyData* polyData) {
    return !polyData || polyData->GetNumberOfPoints() == 0;
}

bool isEmpty(vtkImageData* imageData) {
    return !imageData || imageData->GetNumberOfPoints() == 0;
}

}  // namespace

DentalRegistrationEngine::DentalRegistrationEngine()
    : m_registrationModel(std::make_unique<RegistrationModel>()) {}

DentalRegistrationEngine::~DentalRegistrationEngine() = default;

RegistrationResult DentalRegistrationEngine::registerStlToImage(
    const RegistrationInput& input, const RegistrationSettings& settings) {
    RegistrationResult result;
    result.transformMatrix->Identity();

    if (isEmpty(input.sourceStl)) {
        result.message = "Source STL is empty.";
        return result;
    }

    if (isEmpty(input.targetImage)) {
        result.message = "Target image data is empty.";
        return result;
    }

    // Stage 1: contour the loaded (masked) volume. Justified by the measurement
    // that the CNN's mask edge follows the partial-volume transition, so this
    // lands on real grey-value gradients - blocky binary-label geometry would
    // quantise the normals and hurt point-to-plane ICP.
    vtkSmartPointer<vtkPolyData> targetEntireJaw =
        VtkImageSurfaceExtractor::extractRawSurface(input.targetImage,
                                                    settings.fullJawIsoValue);

    if (isEmpty(targetEntireJaw)) {
        result.message = "Could not extract full jaw surface from target image.";
        return result;
    }

    vtkSmartPointer<vtkPolyData> targetTeeth;
    bool teethFromLabels = false;

    if (input.toothLabels) {
        // Keep the contour points sitting on the teeth label's dilated boundary
        // shell and beyond the alveolar crest. These are already points of the
        // dense full-jaw surface, so there is no locator-then-transfer step.
        targetTeeth = input.toothLabels->extractCrownSurface(targetEntireJaw);
        teethFromLabels = true;

        if (isEmpty(targetTeeth)) {
            result.message =
                "Tooth labels loaded but produced an empty crown surface.";
            return result;
        }
    } else if (settings.imageAlreadyThresholded) {
        targetTeeth = VtkImageSurfaceExtractor::extractRawSurface(
            input.targetImage, settings.enamelIsoValue);
    } else {
        targetTeeth = VtkImageSurfaceExtractor::extractThresholdedSurface(
            input.targetImage, settings.thresholdMin, settings.thresholdMax,
            settings.enamelIsoValue);
    }

    if (isEmpty(targetTeeth)) {
        result.message = "Could not extract a teeth surface from target image.";
        return result;
    }

    m_registrationModel->configureDiagnostics(
        settings.enableDiagnostics,
        QString::fromStdString(settings.diagnosticsDirectory));

    RegistrationSettings effective = settings;
    if (input.toothLabels) {
        input.toothLabels->occlusalUpWorld(effective.occlusalUpWorld);
    }

    m_registrationModel->configureDiagnostics(
        effective.enableDiagnostics,
        QString::fromStdString(effective.diagnosticsDirectory));

    return m_registrationModel->computeTransform(input.sourceStl, targetTeeth,
                                                 targetEntireJaw,
                                                 teethFromLabels, effective);
}

}  // namespace ImageRegistration
