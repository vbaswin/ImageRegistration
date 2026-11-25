#include "dataloader.h"

#include <vtkBox.h>
#include <vtkCellData.h>
#include <vtkClipPolyData.h>
#include <vtkColorTransferFunction.h>
#include <vtkDICOMMetaData.h>
#include <vtkErrorCode.h>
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

#include <map>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <QDebug>
#include <QDir>
#include <QFile>
#include <QFileInfo>

#include "registration/vtkimagesurfaceextractor.h"
#include "vtkSmartPointer.h"

DataLoader::DataLoader(QObject *parent)
    : QObject{parent}
{
    m_opacityPiecewiseFunction = vtkSmartPointer<vtkPiecewiseFunction>::New();
    m_colorTransferFunction = vtkSmartPointer<vtkColorTransferFunction>::New();
    m_gradientOpacityFunction = vtkSmartPointer<vtkPiecewiseFunction>::New();

    m_prop = vtkSmartPointer<vtkVolumeProperty>::New();
    m_isoProp = vtkSmartPointer<vtkProperty>::New();

    m_prop->ShadeOn();
    m_prop->SetInterpolationTypeToLinear();

    // Specular 0.45 at power 70 turns per-voxel noise into glitter - it is the
    // second big contributor to the rugged look. CBCT wants a matte surface,
    // with the lost contrast made up in ambient.
    m_prop->SetAmbient(0.25);
    m_prop->SetDiffuse(0.75);
    m_prop->SetSpecular(0.12);
    m_prop->SetSpecularPower(15.0);

    // Opacity is defined per unit distance, so pinning it to the voxel size
    // keeps the accumulated opacity independent of the ray step above.
    m_prop->SetScalarOpacityUnitDistance(0.43);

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

    // CBCT noise sits in low-gradient regions; genuine surfaces have a high
    // gradient. Fading out the former is the single biggest win against the
    // speckle, and unlike smoothing it costs no memory and blurs no edges.
    m_gradientOpacityFunction->RemoveAllPoints();
    m_gradientOpacityFunction->AddPoint(0.0, 0.0);
    m_gradientOpacityFunction->AddPoint(40.0, 0.35);
    m_gradientOpacityFunction->AddPoint(150.0, 1.0);
    m_prop->SetGradientOpacity(m_gradientOpacityFunction);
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

    // An export folder can hold more than the volume - HDXWILL CDs put 256x256
    // RGB screenshots, each a series of its own, beside the CT slices.
    // vtkDICOMReader rejects a file list whose images differ in size or pixel
    // format ("Inconsistent pixel info") and hands back an empty volume, so
    // sort the folder into series and read only the volume. vtkDICOMDirectory
    // also skips non-DICOM files (a temp_seg_5class.nii.gz left in the folder)
    // and follows a DICOMDIR when the folder has one.
    vtkNew<vtkDICOMDirectory> finder;
    finder->SetDirectoryName(folderPath.toUtf8().constData());
    finder->RequirePixelDataOn();
    finder->Update();

    const int numSeries = finder->GetNumberOfSeries();
    if (numSeries == 0) {
        qWarning() << "No DICOM images found in:" << folderPath;
        return false;
    }

    // vtkDICOMDirectory moves a file whose SOPInstanceUID is already in the
    // series into a series of its own, to keep duplicate copies apart. The
    // Seema_Seg exports (Mandible, Maxilla and the two masks) give every slice
    // the same SOPInstanceUID, so each slice comes back as a one-file series -
    // 259 of them, all with the same SeriesInstanceUID. Join one-file series
    // of the same study and series back together; vtkDICOMReader sorts the
    // slices by position, so the order they are joined in does not matter.
    // A split-off series of several files is a real second copy and stays
    // apart.
    struct Candidate {
        vtkSmartPointer<vtkStringArray> files = vtkSmartPointer<vtkStringArray>::New();
        qint64 bytes = 0;
        int parts = 0;   // vtkDICOMDirectory series joined into this one
    };
    std::vector<Candidate> candidates;
    std::map<std::string, int> oneFileSeries;   // study|series|number -> candidate
    for (int i = 0; i < numSeries; ++i) {
        vtkStringArray *files = finder->GetFileNamesForSeries(i);
        const int next = static_cast<int>(candidates.size());
        int c = next;
        if (files->GetNumberOfValues() == 1) {
            vtkDICOMMetaData *meta = finder->GetMetaDataForSeries(i);
            const std::string key = meta->Get(DC::StudyInstanceUID).AsString() + '|' +
                                    meta->Get(DC::SeriesInstanceUID).AsString() + '|' +
                                    meta->Get(DC::SeriesNumber).AsString();
            c = oneFileSeries.emplace(key, next).first->second;
        }
        if (c == next) {
            candidates.emplace_back();
        }
        Candidate &cand = candidates[c];
        for (vtkIdType f = 0; f < files->GetNumberOfValues(); ++f) {
            cand.files->InsertNextValue(files->GetValue(f));
            cand.bytes += QFileInfo(QString::fromStdString(files->GetValue(f))).size();
        }
        ++cand.parts;
    }

    // The volume is the candidate with the most bytes on disk. A file count
    // would do here, but would pick three screenshots over a volume stored
    // as one multi-frame file.
    const int numCandidates = static_cast<int>(candidates.size());
    int volume = 0;
    for (int c = 0; c < numCandidates; ++c) {
        const Candidate &cand = candidates[c];
        qDebug().noquote() << "DICOM series" << c << ":" << cand.files->GetNumberOfValues()
                           << "files," << cand.bytes / 1024 << "KB"
                           << (cand.parts > 1
                                   ? QString("- joined from %1 one-file series").arg(cand.parts)
                                   : QString());
        if (cand.bytes > candidates[volume].bytes) {
            volume = c;
        }
    }

    vtkStringArray *fileNames = candidates[volume].files;
    qDebug() << "Reading DICOM series" << volume << "of" << numCandidates << "-"
             << fileNames->GetNumberOfValues() << "files";

    // Fresh reader every call.
    vtkNew<vtkDICOMReader> reader;
    reader->SetFileNames(fileNames);
    reader->Update();

    vtkImageData *raw = reader->GetOutput();
    if (raw == nullptr || raw->GetNumberOfPoints() == 0) {
        qWarning() << "DICOM read produced no points:" << folderPath << "-"
                   << vtkErrorCode::GetStringFromErrorCode(reader->GetErrorCode());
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

    // The 1800-6000 threshold that used to live here fed m_dicomData, which no
    // consumer reads: the right-hand view renders m_dicomDataNoFilter and
    // registration takes it too. Building a second 233 MB copy to threshold it
    // at a number that does not generalise bought nothing.
    vtkSmartPointer<vtkImageData> freshRaw = vtkSmartPointer<vtkImageData>::New();
    freshRaw->DeepCopy(raw);

    // Commit only after everything succeeded - a failed load never corrupts state.
    m_dicomDataNoFilter = freshRaw;
    m_dicomData = freshRaw;

    // Stage 0: the CNN already separated teeth from bone; pick that up if the
    // pipeline left the file behind. Never fatal - a failure just means the
    // engine falls back to the threshold path.
    m_toothLabels.reset();
    std::string labelReport;
    m_toothLabels = ImageRegistration::ToothLabelVolume::loadFor(
        folderPath.toStdString(), m_dicomDataNoFilter, &labelReport);
    m_labelStatus = QString::fromStdString(labelReport);
    qDebug().noquote() << "Tooth labels:" << m_labelStatus;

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

bool DataLoader::hasToothLabels() const { return m_toothLabels != nullptr; }

std::shared_ptr<ImageRegistration::ToothLabelVolume> DataLoader::toothLabels() const {
    return m_toothLabels;
}

QString DataLoader::labelStatus() const { return m_labelStatus; }

vtkSmartPointer<vtkPolyData> DataLoader::getRawSurfaceData(double contourValue) {
    return ImageRegistration::VtkImageSurfaceExtractor::extractRawSurface(
        m_dicomDataNoFilter, contourValue);
}

vtkSmartPointer<vtkProperty> DataLoader::getSurfaceProps()
{
    return m_isoProp;
}
