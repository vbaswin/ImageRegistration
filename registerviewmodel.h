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
 vtkSmartPointer<vtkPolyData> getSurfaceData(double contourValue);
 vtkSmartPointer<vtkPolyData> getRawSurfaceData(double contourValue);
 vtkSmartPointer<vtkVolumeProperty> getVolProps();
 vtkSmartPointer<vtkProperty> getSurfaceProps();
 void savePoint(std::array<double, 3>, bool);
 ImageRegistration::RmsResult calculateRMS();
 void clearPoints();

 // Everything is loaded explicitly by the user at runtime.
 bool loadStlFile(const QString& filePath);
 bool loadDicomFolder(const QString& folderPath);
 bool hasStl() const;
 bool hasDicom() const;

 ImageRegistration::RegistrationResult performRegistration(double isoValue);

signals:
 void dataLoaded();

private:
    std::shared_ptr<DataLoader> m_dataLoader;
    ImageRegistration::DentalRegistrationEngine m_registrationEngine;
    ImageRegistration::RegistrationPointEvaluator m_pointEvaluator;
};
