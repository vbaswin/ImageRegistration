#pragma once
#include <QObject>
#include <QString>

#include "dataloader.h"
#include "registration/DentalRegistrationEngine.h"
// #include "registrationmodel.h"
#include "registration/RegistrationPointEvaluator.h"

class RegisterViewModel : public QObject
{
    Q_OBJECT
public:
 explicit RegisterViewModel(std::shared_ptr<DataLoader> dl,
                            QObject* parent = nullptr);

 vtkSmartPointer<vtkPolyData> getStlData();
 vtkSmartPointer<vtkImageData> getDicomData();
 // The volume exactly as it came off the reader - no thresholding, no
 // smoothing. This is what the right-hand renderer displays.
 vtkSmartPointer<vtkImageData> getRawDicomData();
 vtkSmartPointer<vtkPolyData> getRawSurfaceData(double contourValue);
 QString labelStatus() const;
 vtkSmartPointer<vtkVolumeProperty> getVolProps();
 vtkSmartPointer<vtkProperty> getSurfaceProps();

 // Slides the volume transfer functions along the scalar axis so the preset
 // lines up with series that are not in true Hounsfield units.
 void setVolumeRangeShift(double shift);
 double suggestVolumeRangeShift() const;
 void savePoint(std::array<double, 3>, bool);
 ImageRegistration::RmsResult calculateRMS();
 void clearPoints();

 // Drops the stored transform. Must be called whenever the STL is shown
 // unregistered, otherwise calculateRMS() keeps reporting against a
 // registration the user is no longer looking at.
 void clearRegistration();

 // Everything is loaded explicitly by the user at runtime.
 bool loadStlFile(const QString& filePath);
 bool loadDicomFolder(const QString& folderPath);
 bool hasStl() const;
 bool hasDicom() const;

 ImageRegistration::RegistrationResult performRegistration(
     double enamelIso, double fullJawIso,
     ImageRegistration::RegistrationSettings::CrownCrop::Method stlCropMethod =
         ImageRegistration::RegistrationSettings::CrownCrop::Method::Classical);

signals:
 void dataLoaded();

private:
    std::shared_ptr<DataLoader> m_dataLoader;
    ImageRegistration::DentalRegistrationEngine m_registrationEngine;
    ImageRegistration::RegistrationPointEvaluator m_pointEvaluator;
};
