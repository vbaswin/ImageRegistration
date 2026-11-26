#pragma once
#include <vtkColorTransferFunction.h>
#include <vtkImageData.h>
#include <vtkImageGaussianSmooth.h>
#include <vtkImageThreshold.h>
#include <vtkMatrix4x4.h>
#include <vtkPiecewiseFunction.h>
#include <vtkPolyData.h>
#include <vtkPolyDataNormals.h>
#include <vtkProperty.h>
#include <vtkVolumeProperty.h>
#include <vtkWindowedSincPolyDataFilter.h>

#include <QObject>
#include <QString>
#include <QStringList>
#include <QVector>

#include "vtkFlyingEdges3D.h"
#include "vtkSTLReader.h"

// One image series found under a folder.
struct DicomSeriesInfo {
    QString label;      // what the operator sees in the picker
    QString uid;        // SeriesInstanceUID
    QStringList files;
    int instances = 0;
    qint64 bytes = 0;   // on disk; the volume is normally the largest series
    int parts = 0;      // vtkDICOMDirectory series joined into this one
};

class DataLoader : public QObject
{
    Q_OBJECT
public:
    explicit DataLoader(QObject *parent = nullptr);
    bool loadStl(const QString &filePath);

    // Image series in `folderPath` and its subfolders (two levels). The
    // operator picks one when there are several; nothing is guessed.
    QVector<DicomSeriesInfo> scanDicomFolder(const QString &folderPath, QString *error) const;

    // Reads one series, builds the index -> patient (LPS) matrix from the
    // per-slice positions and checks it, and rectifies gantry tilt.
    bool loadDicomSeries(const DicomSeriesInfo &series, QString *error);

    void setupTransferFunctions();

    // The transfer-function preset is written in Hounsfield units; series
    // stored with air near 0 need the preset slid along the scalar axis.
    void setVolumeRangeShift(double shift);
    double getVolumeRangeShift() const;
    double suggestVolumeRangeShift() const;

    bool hasStl() const;
    bool hasDicom() const;

    vtkSmartPointer<vtkPolyData> getStlData();
    vtkSmartPointer<vtkImageData> getDicomData();
    vtkSmartPointer<vtkImageData> getDicomDataNoFilter();
    vtkSmartPointer<vtkVolumeProperty> getVolProps();

    // Voxel index (i, j, k, 1) -> DICOM patient coordinates (LPS, mm).
    vtkSmartPointer<vtkMatrix4x4> indexToLps() const;
    // How the matrix was obtained and checked, for the log.
    QString geometryReport() const;

    vtkSmartPointer<vtkPolyData> getRawSurfaceData(double contourValue);
    vtkSmartPointer<vtkProperty> getSurfaceProps();
signals:
    void stlLoaded();
    void cbctLoaded();

private:
    vtkSmartPointer<vtkPolyData> m_stlData;
    vtkSmartPointer<vtkImageData> m_dicomData;
    vtkSmartPointer<vtkImageData> m_dicomDataNoFilter;
    vtkSmartPointer<vtkMatrix4x4> m_indexToLps;
    QString m_geometryReport;

    double m_rangeShift = 0.0;

    vtkSmartPointer<vtkPiecewiseFunction> m_opacityPiecewiseFunction;
    vtkSmartPointer<vtkColorTransferFunction> m_colorTransferFunction;
    vtkSmartPointer<vtkVolumeProperty> m_prop;
    vtkSmartPointer<vtkPiecewiseFunction> m_gradientOpacityFunction;

    vtkSmartPointer<vtkProperty> m_isoProp;
};
