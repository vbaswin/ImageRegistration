#include "dataloader.h"

#include <vtkBox.h>
#include <vtkCellData.h>
#include <vtkClipPolyData.h>
#include <vtkColorTransferFunction.h>
#include <vtkFloatArray.h>
#include <vtkMath.h>
#include <vtkPlane.h>
#include <vtkPolyDataConnectivityFilter.h>
#include <vtkPolyDataNormals.h>
#include <vtkSTLWriter.h>
#include <vtkStringArray.h>
#include <vtkTransform.h>
#include <vtkTransformPolyDataFilter.h>
#include <vtkTriangle.h>
#include <vtkTriangleFilter.h>

#include <Eigen/Dense>
#include <QDebug>
#include <QDir>
#include <QFile>

#include "registration/vtkimagesurfaceextractor.h"
#include "vtkSmartPointer.h"

DataLoader::DataLoader(QObject *parent)
    : QObject{parent}
{
    m_opacityPiecewiseFunction = vtkSmartPointer<vtkPiecewiseFunction>::New();
    m_colorTransferFunction = vtkSmartPointer<vtkColorTransferFunction>::New();

    m_prop = vtkSmartPointer<vtkVolumeProperty>::New();
    m_isoProp = vtkSmartPointer<vtkProperty>::New();

    // 1. Turn on shading (Absolutely required for 3D depth)
    m_prop->ShadeOn();

    // 2. Ambient light (Keep low so the dark brown shadows we set earlier stay dark)
    m_prop->SetAmbient(0.15);

    // 3. Diffuse light (How much the main color shows up when hit by light)
    m_prop->SetDiffuse(0.80);

    // 4. Specular light (This creates the bright, glossy "shiny" reflections on the metal and bone edges)
    m_prop->SetSpecular(0.45);

    // 5. Specular Power (How sharp/pinpoint the shiny reflection is. Higher = glossier/more metallic)
    m_prop->SetSpecularPower(70.0);
    // m_prop->SetInterpolationTypeToNearest();

    m_isoProp->SetOpacity(1.0);
    m_isoProp->SetAmbient(0.1);
    m_isoProp->SetDiffuse(0.8);
    m_isoProp->SetSpecular(0.25);
    m_isoProp->SetSpecularPower(35.0);
    m_isoProp->SetInterpolationToPhong();

    // No dataset is loaded at construction any more — the user picks STL and
    // DICOM at runtime via the Load buttons.
    setupTransferFunctions();
}
struct TransferPoint
{
    double hu; // hounsfield units
    double opacity;
    double r, g, b;
};

// prevent multiple definition linker errors
inline const std::vector<TransferPoint> preset
    = {{-100, 0.00, 205, 153, 46}, // fat
       {-50, 0.2, 227, 211, 178},
       {10, 0.21, 222, 142, 142}, // muscle/ blood/ soft tissue
       {40, 0.4, 215, 109, 84},
       {150, 0.41, 254, 210, 161}, // spongy bone/ cartilage
       {300, 0.6, 219, 183, 127},
       {700, 0.61, 251, 236, 206}, // dense cortical bone
       {1500, 0.8, 167, 163, 152},
       {2000, 0.81, 230, 230, 232}, // solid metal
       {3000, 1.0, 111, 105, 107}};

void DataLoader::setupTransferFunctions()
{
    m_opacityPiecewiseFunction->RemoveAllPoints();
    m_colorTransferFunction->RemoveAllPoints();

    qDebug() << "Transfer function range shift:" << m_rangeShift;

    // --- DIAGNOSTIC MAPPING (BROAD RANGE) ---
    // If data is negative (-1000) or a mask (255), we make sure it forces visibility.
    // 0 or -1000 is still invisible (bg), but everything else shows up.
    // m_opacityPiecewiseFunction->AddPoint(-1500, 0.0); // True Air
    // m_opacityPiecewiseFunction->AddPoint(0, 0.0);     // Background/Water
    // m_opacityPiecewiseFunction->AddPoint(150, 0.8);   // Tissue / Mask Value Start
    // m_opacityPiecewiseFunction->AddPoint(1000, 0.9);  // Bone
    // m_opacityPiecewiseFunction->AddPoint(3000, 1.0);  // Metal
    // m_colorTransferFunction->AddRGBPoint(-1500, 0.0, 0.0, 0.0);
    // m_colorTransferFunction->AddRGBPoint(0, 0.0, 0.0, 0.0);
    // m_colorTransferFunction->AddRGBPoint(150, 0.85, 0.55, 0.55);  // Flesh tone
    // m_colorTransferFunction->AddRGBPoint(1000, 0.95, 0.85, 0.75); // Bone
    // m_colorTransferFunction->AddRGBPoint(3000, 1.0, 1.0, 1.0);    // Metal

    for (const auto &point : preset) {
        const double shiftedHU = point.hu + m_rangeShift;

        m_opacityPiecewiseFunction->AddPoint(shiftedHU, point.opacity);
        m_colorTransferFunction->AddRGBPoint(shiftedHU,
                                             static_cast<double>(point.r) / 255.0,
                                             static_cast<double>(point.g) / 255.0,
                                             static_cast<double>(point.b) / 255.0);
    }

    m_prop->SetScalarOpacity(m_opacityPiecewiseFunction);
    m_prop->SetColor(m_colorTransferFunction);

    // isoSurface properties
    // m_isoProp->SetColor(255.0 / 255.0, 255.0 / 255.0, 255.0 / 255.0);
    m_isoProp->SetColor(1.0, 0.0, 0.0);
}
bool DataLoader::loadStl(const QString &filePath)
{
    if (filePath.isEmpty() || !QFile::exists(filePath)) {
        qWarning() << "STL path does not exist:" << filePath;
        return false;
    }

    // Fresh reader every call: no state carried over from a previous load.
    vtkNew<vtkSTLReader> reader;
    reader->SetFileName(filePath.toUtf8().constData());
    reader->Update();

    vtkPolyData *out = reader->GetOutput();
    if (out == nullptr || out->GetNumberOfPoints() == 0) {
        qWarning() << "STL load produced no points:" << filePath;
        return false;   // previous good m_stlData is left untouched
    }

    // DeepCopy detaches our data from the reader's internal output object,
    // which dies when `reader` goes out of scope.
    vtkSmartPointer<vtkPolyData> fresh = vtkSmartPointer<vtkPolyData>::New();
    fresh->DeepCopy(out);
    m_stlData = fresh;

    emit stlLoaded();
    return true;
}

bool DataLoader::loadDicom(const QString &folderPath)
{
    QDir dir(folderPath);
    if (!dir.exists()) {
        qWarning() << "DICOM folder does not exist:" << folderPath;
        return false;
    }

    dir.setNameFilters(QStringList() << "*.dcm" << "*.ima");
    dir.setFilter(QDir::Files | QDir::NoSymLinks);
    dir.setSorting(QDir::Name);

    QFileInfoList fileList = dir.entryInfoList();

    // if no files have extensions, grab everything
    if (fileList.isEmpty()) {
        dir.setNameFilters(QStringList());
        fileList = dir.entryInfoList();
    }
    if (fileList.isEmpty()) {
        qWarning() << "No files found in dir";
        return false;
    }

    qDebug() << "No of files: " << fileList.size();
    vtkNew<vtkStringArray> fileNames;
    for (const QFileInfo &fileInfo : fileList) {
        fileNames->InsertNextValue(fileInfo.absoluteFilePath().toUtf8().constData());
    }

    // Fresh reader every call.
    vtkNew<vtkDICOMReader> reader;
    reader->SetFileNames(fileNames);
    reader->Update();

    vtkImageData *raw = reader->GetOutput();
    if (raw == nullptr || raw->GetNumberOfPoints() == 0) {
        qWarning() << "DICOM read produced no points:" << folderPath;
        return false;   // previous good volume left untouched
    }

    // MANDATORY 3D Validation for vtkFlyingEdges3D — check BEFORE using the data.
    int dims[3];
    raw->GetDimensions(dims);
    qDebug() << "DICOM Grid Dimensions: X=" << dims[0] << " Y=" << dims[1] << " Z=" << dims[2];
    if (dims[2] <= 1) {
        qWarning() << "CRITICAL: vtkFlyingEdges3D requires a 3D volume, but received 2D data (Z <= 1). "
                   << "Check if multiple DICOM slices exist in the folder.";
        return false;
    }

    // --- Teeth Isolation Guardrail ---
    // SetInputData (not SetInputConnection) so the thresholder does not hold a
    // live pipeline link to a reader that is about to be destroyed.
    vtkNew<vtkImageThreshold> thresholder;
    thresholder->SetInputData(raw);
    thresholder->ThresholdBetween(1800.0, 6000.0);
    thresholder->ReplaceOutOn();
    thresholder->SetOutValue(-1000);
    thresholder->Update();

    vtkImageData *filtered = thresholder->GetOutput();
    if (filtered == nullptr || filtered->GetNumberOfPoints() == 0) {
        qWarning() << "Threshold stage produced no points.";
        return false;
    }

    // DeepCopy both so nothing aliases reader/thresholder internals.
    vtkSmartPointer<vtkImageData> freshRaw = vtkSmartPointer<vtkImageData>::New();
    freshRaw->DeepCopy(raw);
    vtkSmartPointer<vtkImageData> freshFiltered = vtkSmartPointer<vtkImageData>::New();
    freshFiltered->DeepCopy(filtered);

    // Commit only after everything succeeded — a failed load never corrupts state.
    m_dicomDataNoFilter = freshRaw;
    m_dicomData = freshFiltered;

    double range[2];
    m_dicomData->GetScalarRange(range);
    qDebug() << "Scalar range:" << range[0] << " , " << range[1];

    emit cbctLoaded();
    return true;
}

bool DataLoader::hasStl() const
{
    return m_stlData != nullptr && m_stlData->GetNumberOfPoints() > 0;
}

bool DataLoader::hasDicom() const
{
    return m_dicomDataNoFilter != nullptr &&
           m_dicomDataNoFilter->GetNumberOfPoints() > 0;
}

vtkSmartPointer<vtkPolyData> DataLoader::getStlData()
{
    return m_stlData;
}
vtkSmartPointer<vtkImageData> DataLoader::getDicomData()
{
    return m_dicomData;
}

vtkSmartPointer<vtkImageData> DataLoader::getDicomDataNoFilter() {
    return m_dicomDataNoFilter;
}

vtkSmartPointer<vtkVolumeProperty> DataLoader::getVolProps()
{
    return m_prop;
}

void DataLoader::setVolumeRangeShift(double shift)
{
    m_rangeShift = shift;

    // m_prop keeps pointers to these two functions, so rebuilding the points
    // in place is enough - the mapper picks up the new modification time.
    setupTransferFunctions();
}

double DataLoader::getVolumeRangeShift() const
{
    return m_rangeShift;
}

double DataLoader::suggestVolumeRangeShift() const
{
    if (m_dicomDataNoFilter == nullptr) {
        return 0.0;
    }

    double range[2];
    m_dicomDataNoFilter->GetScalarRange(range);

    // Anything reaching well below zero is already Hounsfield-like and needs
    // no shift. Testing against -500 rather than -1000 keeps the padding
    // values CT scanners write outside the FOV (-2048, -3024, ...) from
    // dragging the preset down into nonsense.
    if (range[0] < -500.0) {
        return 0.0;
    }

    // Otherwise the series is offset - line the preset's air point up with
    // the darkest voxel present.
    return range[0] + 1000.0;
}

vtkSmartPointer<vtkPolyData> DataLoader::getSurfaceData(double contourValue) {
    return ImageRegistration::VtkImageSurfaceExtractor::
        extractThresholdedSurface(m_dicomDataNoFilter, 1800.0, 6000.0,
                                  contourValue);
}

vtkSmartPointer<vtkPolyData> DataLoader::getRawSurfaceData(
    double contourValue) {
    return ImageRegistration::VtkImageSurfaceExtractor::extractRawSurface(
        m_dicomDataNoFilter, contourValue);
}

vtkSmartPointer<vtkProperty> DataLoader::getSurfaceProps()
{
    return m_isoProp;
}
