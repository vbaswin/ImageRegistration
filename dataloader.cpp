#include "dataloader.h"

#include <vtkDICOMCTRectifier.h>
#include <vtkDICOMDirectory.h>
#include <vtkDICOMItem.h>
#include <vtkDICOMMetaData.h>
#include <vtkDICOMReader.h>
#include <vtkDICOMValue.h>
#include <vtkErrorCode.h>
#include <vtkIntArray.h>
#include <vtkMatrix3x3.h>
#include <vtkNew.h>
#include <vtkStringArray.h>

#include <QDebug>
#include <QDir>
#include <QFile>
#include <QFileInfo>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "registration/vtkimagesurfaceextractor.h"
#include "vtkSmartPointer.h"

namespace {

using Vec = std::array<double, 3>;

Vec sub(const Vec &a, const Vec &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec add(const Vec &a, const Vec &b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vec mul(double s, const Vec &a) { return {s * a[0], s * a[1], s * a[2]}; }
double dot(const Vec &a, const Vec &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double len(const Vec &a) { return std::sqrt(dot(a, a)); }
Vec cross(const Vec &a, const Vec &b)
{
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
Vec unit(const Vec &a)
{
    const double n = len(a);
    return n > 0 ? mul(1.0 / n, a) : a;
}

// index -> data (VTK physical) frame of an image: origin + direction * (index * spacing).
void indexToData(vtkImageData *img, vtkMatrix4x4 *out)
{
    double sp[3], o[3];
    img->GetSpacing(sp);
    img->GetOrigin(o);
    vtkMatrix3x3 *d = img->GetDirectionMatrix();
    out->Identity();
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            out->SetElement(r, c, (d ? d->GetElement(r, c) : (r == c ? 1.0 : 0.0)) * sp[c]);
        }
        out->SetElement(r, 3, o[r]);
    }
}

// Columns of the 3x3 part orthogonal to within ~0.1 degree.
bool orthogonalColumns(vtkMatrix4x4 *m)
{
    Vec c[3];
    for (int a = 0; a < 3; ++a) {
        c[a] = {m->GetElement(0, a), m->GetElement(1, a), m->GetElement(2, a)};
        if (len(c[a]) <= 0) {
            return false;
        }
    }
    for (int a = 0; a < 3; ++a) {
        for (int b = a + 1; b < 3; ++b) {
            if (std::fabs(dot(c[a], c[b])) / (len(c[a]) * len(c[b])) > 2e-3) {
                return false;
            }
        }
    }
    return true;
}

struct Geometry {
    vtkSmartPointer<vtkMatrix4x4> indexToLps = vtkSmartPointer<vtkMatrix4x4>::New();
    // data -> LPS, possibly sheared (gantry tilt), for vtkDICOMCTRectifier
    vtkSmartPointer<vtkMatrix4x4> dataToLps = vtkSmartPointer<vtkMatrix4x4>::New();
    bool tilted = false;
    double tiltDeg = 0.0;
    QString report;
};

// Index -> LPS from every slice's ImagePositionPatient (the reader's slice
// order and row order taken into account), checked against the reader's own
// patient matrix. Falls back to the reader's matrix for files without
// per-file positions (enhanced multi-frame).
bool computeGeometry(vtkDICOMReader *reader, vtkImageData *img, Geometry &g, QString *error)
{
    int dims[3];
    img->GetDimensions(dims);
    double sp[3];
    img->GetSpacing(sp);
    vtkNew<vtkMatrix4x4> i2d;
    indexToData(img, i2d);

    vtkDICOMMetaData *meta = reader->GetMetaData();
    vtkIntArray *fileIndex = reader->GetFileIndexArray();
    const bool bottomUp = reader->GetMemoryRowOrder() == vtkDICOMReader::BottomUp;

    bool perSlice = meta != nullptr && fileIndex != nullptr && fileIndex->GetNumberOfTuples() == dims[2] &&
                    meta->GetNumberOfInstances() >= dims[2];
    std::vector<Vec> ipp(static_cast<size_t>(dims[2]));
    Vec rowDir{}, colDir{};
    int rows = dims[1];
    if (perSlice) {
        for (int k = 0; k < dims[2] && perSlice; ++k) {
            const int f = static_cast<int>(fileIndex->GetComponent(k, 0));
            const vtkDICOMValue &v = meta->Get(f, DC::ImagePositionPatient);
            if (!v.IsValid() || v.GetNumberOfValues() != 3) {
                perSlice = false;
                break;
            }
            ipp[static_cast<size_t>(k)] = {v.GetDouble(0), v.GetDouble(1), v.GetDouble(2)};
        }
        const int f0 = static_cast<int>(fileIndex->GetComponent(0, 0));
        const vtkDICOMValue &iop = meta->Get(f0, DC::ImageOrientationPatient);
        if (perSlice && iop.IsValid() && iop.GetNumberOfValues() == 6) {
            rowDir = unit({iop.GetDouble(0), iop.GetDouble(1), iop.GetDouble(2)});
            colDir = unit({iop.GetDouble(3), iop.GetDouble(4), iop.GetDouble(5)});
            const vtkDICOMValue &r = meta->Get(f0, DC::Rows);
            if (r.IsValid()) {
                rows = r.AsInt();
            }
        } else {
            perSlice = false;
        }
    }

    vtkMatrix4x4 *pm = reader->GetPatientMatrix();
    vtkNew<vtkMatrix4x4> fromReader;
    if (pm) {
        vtkMatrix4x4::Multiply4x4(pm, i2d, fromReader);
    }

    if (!perSlice) {
        if (!pm) {
            *error = "The series has no patient position information.";
            return false;
        }
        g.indexToLps->DeepCopy(fromReader);
        g.dataToLps->DeepCopy(pm);
        g.tilted = !orthogonalColumns(fromReader);
        g.report = "geometry from the reader's patient matrix (no per-slice positions to check)";
        return true;
    }
    if (rows != dims[1] || dims[2] < 2) {
        *error = "The series' row count or slice count does not match the image.";
        return false;
    }

    const Vec a = mul(sp[0], rowDir);
    const Vec b = mul((bottomUp ? -1.0 : 1.0) * sp[1], colDir);
    const Vec origin = bottomUp ? add(ipp[0], mul((rows - 1) * sp[1], colDir)) : ipp[0];
    const Vec c = mul(1.0 / (dims[2] - 1), sub(ipp[static_cast<size_t>(dims[2] - 1)], ipp[0]));
    double worst = 0.0;
    for (int k = 0; k < dims[2]; ++k) {
        worst = std::max(worst, len(sub(ipp[static_cast<size_t>(k)], add(ipp[0], mul(k, c)))));
    }
    if (worst > std::max(0.05, 0.05 * len(c))) {
        *error = QString("The slices are not evenly spaced (a slice is %1 mm off). Load a complete series.")
                     .arg(worst, 0, 'f', 2);
        return false;
    }
    const Vec n = unit(cross(rowDir, colDir));
    const double cosTilt = std::fabs(dot(c, n)) / len(c);
    g.tiltDeg = std::acos(std::min(1.0, cosTilt)) * 180.0 / 3.14159265358979323846;
    g.tilted = g.tiltDeg > 0.05;
    // The reader's slice spacing is either the step or its perpendicular part.
    if (std::fabs(len(c) - sp[2]) > 0.02 * sp[2] && std::fabs(len(c) * cosTilt - sp[2]) > 0.02 * sp[2]) {
        *error = "The slice positions do not match the reader's slice spacing.";
        return false;
    }
    g.indexToLps->Identity();
    for (int r = 0; r < 3; ++r) {
        g.indexToLps->SetElement(r, 0, a[static_cast<size_t>(r)]);
        g.indexToLps->SetElement(r, 1, b[static_cast<size_t>(r)]);
        g.indexToLps->SetElement(r, 2, c[static_cast<size_t>(r)]);
        g.indexToLps->SetElement(r, 3, origin[static_cast<size_t>(r)]);
    }
    // data -> LPS = indexToLps * dataToIndex.
    vtkNew<vtkMatrix4x4> d2i;
    vtkMatrix4x4::Invert(i2d, d2i);
    vtkMatrix4x4::Multiply4x4(g.indexToLps, d2i, g.dataToLps);

    // Cross-check with the reader's patient matrix at the volume corners.
    double maxDiff = 0.0;
    if (pm) {
        for (int corner = 0; corner < 8; ++corner) {
            const double idx[4] = {(corner & 1) ? dims[0] - 1.0 : 0.0, (corner & 2) ? dims[1] - 1.0 : 0.0,
                                   (corner & 4) ? dims[2] - 1.0 : 0.0, 1.0};
            double p1[4], p2[4];
            g.indexToLps->MultiplyPoint(idx, p1);
            fromReader->MultiplyPoint(idx, p2);
            maxDiff = std::max(maxDiff, std::sqrt((p1[0] - p2[0]) * (p1[0] - p2[0]) + (p1[1] - p2[1]) * (p1[1] - p2[1]) +
                                                  (p1[2] - p2[2]) * (p1[2] - p2[2])));
        }
    }
    g.report = QString("geometry from %1 slice positions (%2 rows, worst slice %3 mm off, tilt %4 deg, "
                       "reader matrix differs by %5 mm)")
                   .arg(dims[2])
                   .arg(bottomUp ? "bottom-up" : "top-down")
                   .arg(worst, 0, 'f', 3)
                   .arg(g.tiltDeg, 0, 'f', 2)
                   .arg(maxDiff, 0, 'f', 2);
    if (maxDiff > 0.5) {
        qWarning().noquote() << "DICOM geometry: the reader's patient matrix disagrees with the slice positions by"
                             << maxDiff << "mm; the slice positions are used.";
    }
    return true;
}

}  // namespace

DataLoader::DataLoader(QObject *parent)
    : QObject{parent}
{
    m_opacityPiecewiseFunction = vtkSmartPointer<vtkPiecewiseFunction>::New();
    m_colorTransferFunction = vtkSmartPointer<vtkColorTransferFunction>::New();
    m_gradientOpacityFunction = vtkSmartPointer<vtkPiecewiseFunction>::New();
    m_indexToLps = vtkSmartPointer<vtkMatrix4x4>::New();

    m_prop = vtkSmartPointer<vtkVolumeProperty>::New();
    m_isoProp = vtkSmartPointer<vtkProperty>::New();

    m_prop->ShadeOn();
    m_prop->SetInterpolationTypeToLinear();

    // CBCT wants a matte surface, with the lost contrast made up in ambient.
    m_prop->SetAmbient(0.25);
    m_prop->SetDiffuse(0.75);
    m_prop->SetSpecular(0.12);
    m_prop->SetSpecularPower(15.0);

    // Opacity is per unit distance; pinning it to the voxel size keeps the
    // accumulated opacity independent of the ray step.
    m_prop->SetScalarOpacityUnitDistance(0.43);

    m_isoProp->SetOpacity(1.0);
    m_isoProp->SetAmbient(0.1);
    m_isoProp->SetDiffuse(0.8);
    m_isoProp->SetSpecular(0.25);
    m_isoProp->SetSpecularPower(35.0);
    m_isoProp->SetInterpolationToPhong();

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
    m_isoProp->SetColor(1.0, 0.0, 0.0);

    // Fading out low-gradient regions removes CBCT speckle without blurring edges.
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

    vtkNew<vtkSTLReader> reader;
    reader->SetFileName(filePath.toUtf8().constData());
    reader->Update();

    vtkPolyData *out = reader->GetOutput();
    if (out == nullptr || out->GetNumberOfPoints() == 0) {
        qWarning() << "STL load produced no points:" << filePath;
        return false;
    }

    vtkSmartPointer<vtkPolyData> fresh = vtkSmartPointer<vtkPolyData>::New();
    fresh->DeepCopy(out);
    m_stlData = fresh;

    emit stlLoaded();
    return true;
}

QVector<DicomSeriesInfo> DataLoader::scanDicomFolder(const QString &folderPath, QString *error) const
{
    QVector<DicomSeriesInfo> out;
    if (!QDir(folderPath).exists()) {
        if (error) {
            *error = "The folder does not exist.";
        }
        return out;
    }
    // vtkDICOMDirectory sorts the folder into series, skips non-DICOM files
    // (a temp_seg_5class.nii.gz left beside the slices) and follows a DICOMDIR.
    // An export folder can hold more than the volume: HDXWILL CDs put 256x256
    // RGB screenshots, each a series of its own, beside the CT slices.
    vtkNew<vtkDICOMDirectory> dir;
    dir->SetDirectoryName(QDir::toNativeSeparators(folderPath).toUtf8().constData());
    dir->SetScanDepth(2);
    dir->RequirePixelDataOn();
    dir->Update();

    // vtkDICOMDirectory moves a file whose SOPInstanceUID is already in the
    // series into a series of its own, to keep duplicate copies apart. The
    // Seema_Seg exports (Mandible, Maxilla and the two masks) give every slice
    // the same SOPInstanceUID, so each slice comes back as a one-file series -
    // 259 of them, all with the same SeriesInstanceUID. One-file series of the
    // same study, series and number are joined back together; vtkDICOMReader
    // sorts the slices by position. A split-off series of several files is a
    // real second copy and stays apart.
    struct Text {
        QString name, modality, number, desc;
    };
    std::vector<Text> text;
    std::map<std::string, int> oneFileSeries;  // study|series|number -> entry
    for (int study = 0; study < dir->GetNumberOfStudies(); ++study) {
        const vtkDICOMItem &patient = dir->GetPatientRecordForStudy(study);
        const QString name = QString::fromStdString(patient.Get(DC::PatientName).AsUTF8String());
        for (int s = dir->GetFirstSeriesForStudy(study); s <= dir->GetLastSeriesForStudy(study); ++s) {
            vtkStringArray *files = dir->GetFileNamesForSeries(s);
            if (files == nullptr || files->GetNumberOfValues() == 0) {
                continue;
            }
            const vtkDICOMItem &rec = dir->GetSeriesRecord(s);
            int entry = -1;
            std::string key;
            if (files->GetNumberOfValues() == 1) {
                vtkDICOMMetaData *meta = dir->GetMetaDataForSeries(s);
                if (meta != nullptr) {
                    key = meta->Get(DC::StudyInstanceUID).AsString() + '|' +
                          meta->Get(DC::SeriesInstanceUID).AsString() + '|' +
                          meta->Get(DC::SeriesNumber).AsString();
                    auto it = oneFileSeries.find(key);
                    if (it != oneFileSeries.end()) {
                        entry = it->second;
                    }
                }
            }
            if (entry < 0) {
                DicomSeriesInfo info;
                info.uid = QString::fromStdString(rec.Get(DC::SeriesInstanceUID).AsString());
                out.push_back(info);
                text.push_back({name, QString::fromStdString(rec.Get(DC::Modality).AsString()).trimmed(),
                                QString::fromStdString(rec.Get(DC::SeriesNumber).AsString()).trimmed(),
                                QString::fromStdString(rec.Get(DC::SeriesDescription).AsUTF8String()).trimmed()});
                entry = static_cast<int>(out.size()) - 1;
                if (!key.empty()) {
                    oneFileSeries[key] = entry;
                }
            }
            DicomSeriesInfo &info = out[entry];
            for (vtkIdType f = 0; f < files->GetNumberOfValues(); ++f) {
                const QString path = QString::fromUtf8(files->GetValue(f).c_str());
                info.files << path;
                info.bytes += QFileInfo(path).size();
            }
            info.instances = static_cast<int>(info.files.size());
            ++info.parts;
        }
    }
    for (int e = 0; e < out.size(); ++e) {
        DicomSeriesInfo &info = out[e];
        const Text &t = text[static_cast<size_t>(e)];
        const QString folder = QFileInfo(info.files.first()).dir().dirName();
        const QString joined = info.parts > 1 ? QString(" (joined from %1 one-file series)").arg(info.parts) : QString();
        // One arg() call, so '%' in a description is never substituted.
        info.label = QString("%1 | %2 #%3 %4 | %5 files, %6 MB%7 | %8")
                         .arg(t.name.isEmpty() ? QString("?") : t.name, t.modality.isEmpty() ? QString("?") : t.modality,
                              t.number, t.desc.isEmpty() ? QString("(no description)") : t.desc,
                              QString::number(info.instances), QString::number(info.bytes / (1024.0 * 1024.0), 'f', 1),
                              joined, folder);
        qDebug().noquote() << "DICOM series" << e << ":" << info.label;
    }
    if (out.isEmpty() && error) {
        *error = "No DICOM image series was found in the folder or its subfolders.";
    }
    return out;
}

bool DataLoader::loadDicomSeries(const DicomSeriesInfo &series, QString *error)
{
    auto failWith = [error](const QString &text) {
        if (error) {
            *error = text;
        }
        qWarning().noquote() << "DICOM load failed:" << text;
        return false;
    };
    if (series.files.isEmpty()) {
        return failWith("The series has no files.");
    }
    vtkNew<vtkStringArray> fileNames;
    for (const QString &f : series.files) {
        fileNames->InsertNextValue(QDir::toNativeSeparators(f).toUtf8().constData());
    }
    vtkNew<vtkDICOMReader> reader;
    reader->SetFileNames(fileNames);
    reader->Update();

    vtkImageData *raw = reader->GetOutput();
    if (raw == nullptr || raw->GetNumberOfPoints() == 0) {
        return failWith(QString("The series could not be read (%1).")
                            .arg(vtkErrorCode::GetStringFromErrorCode(reader->GetErrorCode())));
    }
    int dims[3];
    raw->GetDimensions(dims);
    if (dims[2] <= 1) {
        return failWith("The series holds a single slice, not a volume.");
    }
    if (raw->GetNumberOfScalarComponents() != 1) {
        return failWith("The series is not a greyscale volume.");
    }

    Geometry geo;
    QString err;
    if (!computeGeometry(reader, raw, geo, &err)) {
        return failWith(err);
    }

    vtkSmartPointer<vtkImageData> image = vtkSmartPointer<vtkImageData>::New();
    vtkSmartPointer<vtkMatrix4x4> i2l = geo.indexToLps;
    if (geo.tilted) {
        // Gantry tilt: resample onto slices perpendicular to the stack.
        vtkNew<vtkDICOMCTRectifier> rect;
        rect->SetVolumeMatrix(geo.dataToLps);
        rect->SetInputData(raw);
        rect->Update();
        vtkImageData *rectified = rect->GetOutput();
        if (rectified == nullptr || rectified->GetNumberOfPoints() == 0) {
            return failWith("The gantry-tilted series could not be rectified.");
        }
        image->DeepCopy(rectified);
        vtkNew<vtkMatrix4x4> i2d;
        indexToData(image, i2d);
        i2l = vtkSmartPointer<vtkMatrix4x4>::New();
        vtkMatrix4x4::Multiply4x4(rect->GetRectifiedMatrix(), i2d, i2l);
        geo.report += QString("; gantry tilt of %1 deg rectified").arg(geo.tiltDeg, 0, 'f', 2);
    } else {
        image->DeepCopy(raw);
    }
    if (!orthogonalColumns(i2l)) {
        return failWith("The volume axes are not orthogonal after rectification.");
    }

    m_dicomDataNoFilter = image;
    m_dicomData = image;
    m_indexToLps = i2l;
    m_geometryReport = geo.report;
    qDebug().noquote() << "DICOM:" << series.label << "|" << m_geometryReport;

    emit cbctLoaded();
    return true;
}

bool DataLoader::hasStl() const
{
    return m_stlData != nullptr && m_stlData->GetNumberOfPoints() > 0;
}

bool DataLoader::hasDicom() const
{
    return m_dicomDataNoFilter != nullptr && m_dicomDataNoFilter->GetNumberOfPoints() > 0;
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

vtkSmartPointer<vtkMatrix4x4> DataLoader::indexToLps() const
{
    return m_indexToLps;
}

QString DataLoader::geometryReport() const
{
    return m_geometryReport;
}

void DataLoader::setVolumeRangeShift(double shift)
{
    m_rangeShift = shift;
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

    // Anything reaching well below zero is Hounsfield-like already.
    if (range[0] < -500.0) {
        return 0.0;
    }
    return range[0] + 1000.0;
}

vtkSmartPointer<vtkPolyData> DataLoader::getRawSurfaceData(double contourValue) {
    return ImageRegistration::VtkImageSurfaceExtractor::extractRawSurface(
        m_dicomDataNoFilter, contourValue);
}

vtkSmartPointer<vtkProperty> DataLoader::getSurfaceProps()
{
    return m_isoProp;
}
