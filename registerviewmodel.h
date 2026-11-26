#pragma once
#include <QFutureWatcher>
#include <QObject>
#include <QString>
#include <QVector>

#include <atomic>

#include "dataloader.h"
#include "registration/RegistrationPointEvaluator.h"
#include "registration/RegistrationTypes.h"
#include "registration/dentalregistrationengine.h"

class RegisterViewModel : public QObject
{
    Q_OBJECT
public:
    explicit RegisterViewModel(std::shared_ptr<DataLoader> dl, QObject *parent = nullptr);
    ~RegisterViewModel() override;

    vtkSmartPointer<vtkPolyData> getStlData();
    vtkSmartPointer<vtkImageData> getDicomData();
    // The volume exactly as read; what the right-hand renderer displays.
    vtkSmartPointer<vtkImageData> getRawDicomData();
    vtkSmartPointer<vtkPolyData> getRawSurfaceData(double contourValue);
    vtkSmartPointer<vtkVolumeProperty> getVolProps();
    vtkSmartPointer<vtkProperty> getSurfaceProps();
    QString geometryReport() const;

    void setVolumeRangeShift(double shift);
    double suggestVolumeRangeShift() const;
    void savePoint(std::array<double, 3>, bool);
    ImageRegistration::RmsResult calculateRMS();
    void clearPoints();

    // Drops the stored transform; call whenever the STL is shown unregistered.
    void clearRegistration();

    bool loadStlFile(const QString &filePath);
    QVector<DicomSeriesInfo> scanDicomFolder(const QString &folderPath, QString *error) const;
    bool loadDicomSeries(const DicomSeriesInfo &series, QString *error);
    bool hasStl() const;
    bool hasDicom() const;

    // Runs the registration on a worker thread. registrationFinished() fires
    // on the GUI thread when it is done (also after cancel).
    bool startRegistration(ImageRegistration::Jaw jaw, bool stlAsLoaded);
    void cancelRegistration();
    bool isRegistering() const;
    // Applies (or clears) the transform the point evaluator measures against.
    void acceptResult(const ImageRegistration::RegistrationResult &result);

signals:
    void dataLoaded();
    void registrationProgress(double fraction, const QString &stage);
    void registrationFinished(const ImageRegistration::RegistrationResult &result);

private:
    ImageRegistration::RegistrationSettings defaultSettings() const;

    std::shared_ptr<DataLoader> m_dataLoader;
    ImageRegistration::DentalRegistrationEngine m_registrationEngine;
    ImageRegistration::RegistrationPointEvaluator m_pointEvaluator;
    QFutureWatcher<ImageRegistration::RegistrationResult> m_watcher;
    std::atomic<bool> m_cancel{false};
    bool m_running = false;
};
