#pragma once
#include <vtkColorTransferFunction.h>
#include <vtkDICOMDirectory.h>
#include <vtkDICOMReader.h>
#include <vtkImageGaussianSmooth.h>
#include <vtkImageData.h>
#include <vtkImageThreshold.h>
#include <vtkPiecewiseFunction.h>
#include <vtkPolyData.h>
#include <vtkPolyDataNormals.h>
#include <vtkProperty.h>
#include <vtkVolumeProperty.h>
#include <vtkWindowedSincPolyDataFilter.h>

#include <QObject>

#include "vtkFlyingEdges3D.h"
#include "vtkSTLReader.h"
#include "registration/toothlabelvolume.h"

class DataLoader : public QObject
{
    Q_OBJECT
public:
    explicit DataLoader(QObject *parent = nullptr);
    bool loadStl(const QString &filePath);
    bool loadDicom(const QString &folderPath);
    void setupTransferFunctions();

    // The transfer-function preset below is written in true Hounsfield units,
    // where air sits at -1000. Plenty of CBCT series come off the reader
    // offset (air at 0), which would push every voxel past the first opacity
    // point and render the volume as a solid fog block. The shift slides the
    // whole preset along the scalar axis to line it back up.
    void setVolumeRangeShift(double shift);
    double getVolumeRangeShift() const;
    double suggestVolumeRangeShift() const;

    bool hasStl() const;
    bool hasDicom() const;
    bool hasToothLabels() const;

    // Null until a DICOM folder with a usable temp_seg_5class.nii.gz is loaded.
    std::shared_ptr<ImageRegistration::ToothLabelVolume> toothLabels() const;

    // Human-readable outcome of the last label-loading attempt.
    QString labelStatus() const;

    vtkSmartPointer<vtkPolyData> getStlData();
    vtkSmartPointer<vtkImageData> getDicomData();
    vtkSmartPointer<vtkImageData> getDicomDataNoFilter();
    vtkSmartPointer<vtkVolumeProperty> getVolProps();

    vtkSmartPointer<vtkPolyData> getRawSurfaceData(double contourValue);
    vtkSmartPointer<vtkProperty> getSurfaceProps();
signals:
    void stlLoaded();
    void cbctLoaded();

private:
    vtkSmartPointer<vtkPolyData> m_stlData;
    vtkSmartPointer<vtkImageData> m_dicomData;
    vtkSmartPointer<vtkImageData> m_dicomDataNoFilter;

    std::shared_ptr<ImageRegistration::ToothLabelVolume> m_toothLabels;
    QString m_labelStatus;

    // Readers are now created fresh inside loadStl()/loadDicom() so that no
    // pipeline state survives between loads and no member aliases a reader's
    // internal output object.

    double m_rangeShift = 0.0;

    vtkSmartPointer<vtkPiecewiseFunction> m_opacityPiecewiseFunction;
    vtkSmartPointer<vtkColorTransferFunction> m_colorTransferFunction;
    vtkSmartPointer<vtkVolumeProperty> m_prop;
    vtkSmartPointer<vtkPiecewiseFunction> m_gradientOpacityFunction;

    // isosurface extraction
    vtkNew<vtkImageGaussianSmooth> m_surfaceAntiAliasFilter;
    vtkNew<vtkFlyingEdges3D> m_isoAlgo;
    vtkSmartPointer<vtkProperty> m_isoProp;
    vtkNew<vtkWindowedSincPolyDataFilter> m_isoFilter;
    vtkNew<vtkPolyDataNormals> m_normalsCalc;
    vtkSmartPointer<vtkImageThreshold> m_thresholder;
};
