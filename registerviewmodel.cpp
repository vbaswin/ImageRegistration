#include "registerviewmodel.h"

RegisterViewModel::RegisterViewModel(std::shared_ptr<DataLoader> dl,
                                     QObject* parent)
    : QObject(parent), m_dataLoader(dl) {}

vtkSmartPointer<vtkPolyData> RegisterViewModel::getStlData()
{
    return m_dataLoader->getStlData();
}

vtkSmartPointer<vtkImageData> RegisterViewModel::getDicomData()
{
    return m_dataLoader->getDicomData();
}

vtkSmartPointer<vtkImageData> RegisterViewModel::getRawDicomData()
{
    return m_dataLoader->getDicomDataNoFilter();
}

vtkSmartPointer<vtkPolyData> RegisterViewModel::getSurfaceData(double contourValue)
{
    return m_dataLoader->getSurfaceData(contourValue);
}

vtkSmartPointer<vtkPolyData> RegisterViewModel::getRawSurfaceData(
    double contourValue) {
    return m_dataLoader->getRawSurfaceData(contourValue);
}

vtkSmartPointer<vtkVolumeProperty> RegisterViewModel::getVolProps()
{
    return m_dataLoader->getVolProps();
}

vtkSmartPointer<vtkProperty> RegisterViewModel::getSurfaceProps()
{
    return m_dataLoader->getSurfaceProps();
}

void RegisterViewModel::setVolumeRangeShift(double shift)
{
    m_dataLoader->setVolumeRangeShift(shift);
}

double RegisterViewModel::suggestVolumeRangeShift() const
{
    return m_dataLoader->suggestVolumeRangeShift();
}
ImageRegistration::RegistrationResult RegisterViewModel::performRegistration(
    double enamelIso, double fullJawIso) {
    if (!hasStl() || !hasDicom()) {
        ImageRegistration::RegistrationResult guard;
        guard.success = false;
        guard.message = "Load both an STL and a DICOM folder first.";
        m_pointEvaluator.setTransform(nullptr);
        return guard;
    }

    ImageRegistration::RegistrationInput input;
    input.sourceStl = getStlData();
    input.targetImage = m_dataLoader->getDicomDataNoFilter();

    ImageRegistration::RegistrationSettings settings;
    settings.enamelIsoValue = enamelIso;
    settings.fullJawIsoValue = fullJawIso;
    settings.thresholdMin = 1800.0;
    settings.thresholdMax = 6000.0;
    settings.imageAlreadyThresholded = false;
    settings.enableDiagnostics = false;
    settings.enableDiagnostics = true;
    settings.diagnosticsDirectory = "D:/Aswin/ImageRegistration-main/ImageRegistration-main/debug_dump";  // must already exist

    ImageRegistration::RegistrationResult result =
        m_registrationEngine.registerStlToImage(input, settings);

    m_pointEvaluator.setTransform(
        result.success ? result.transformMatrix.GetPointer() : nullptr);

    return result;
}

void RegisterViewModel::clearPoints() { m_pointEvaluator.clearPoints(); }

ImageRegistration::RmsResult RegisterViewModel::calculateRMS() {
    return m_pointEvaluator.calculateRMS();
}

void RegisterViewModel::savePoint(std::array<double, 3> newPoint, bool isStl) {
    m_pointEvaluator.savePoint(newPoint, isStl);
}

bool RegisterViewModel::loadStlFile(const QString& filePath) {
    if (!m_dataLoader->loadStl(filePath)) {
        return false;
    }

    // New data invalidates the previous registration and every picked point.
    m_pointEvaluator.clearPoints();
    m_pointEvaluator.setTransform(nullptr);
    emit dataLoaded();
    return true;
}

bool RegisterViewModel::loadDicomFolder(const QString& folderPath) {
    if (!m_dataLoader->loadDicom(folderPath)) {
        return false;
    }

    m_pointEvaluator.clearPoints();
    m_pointEvaluator.setTransform(nullptr);
    emit dataLoaded();
    return true;
}

bool RegisterViewModel::hasStl() const { return m_dataLoader->hasStl(); }

bool RegisterViewModel::hasDicom() const { return m_dataLoader->hasDicom(); }
