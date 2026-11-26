#include "registerviewmodel.h"

#include <QCoreApplication>
#include <QDir>
#include <QMetaObject>
#include <QStandardPaths>
#include <QtConcurrent/QtConcurrentRun>

RegisterViewModel::RegisterViewModel(std::shared_ptr<DataLoader> dl, QObject *parent)
    : QObject(parent), m_dataLoader(dl)
{
    connect(&m_watcher, &QFutureWatcher<ImageRegistration::RegistrationResult>::finished, this, [this]() {
        m_running = false;
        emit registrationFinished(m_watcher.result());
    });
}

RegisterViewModel::~RegisterViewModel()
{
    // Never leave a worker running against data that is about to go away.
    m_cancel = true;
    m_watcher.waitForFinished();
}

vtkSmartPointer<vtkPolyData> RegisterViewModel::getStlData() { return m_dataLoader->getStlData(); }
vtkSmartPointer<vtkImageData> RegisterViewModel::getDicomData() { return m_dataLoader->getDicomData(); }
vtkSmartPointer<vtkImageData> RegisterViewModel::getRawDicomData() { return m_dataLoader->getDicomDataNoFilter(); }
vtkSmartPointer<vtkPolyData> RegisterViewModel::getRawSurfaceData(double contourValue)
{
    return m_dataLoader->getRawSurfaceData(contourValue);
}
vtkSmartPointer<vtkVolumeProperty> RegisterViewModel::getVolProps() { return m_dataLoader->getVolProps(); }
vtkSmartPointer<vtkProperty> RegisterViewModel::getSurfaceProps() { return m_dataLoader->getSurfaceProps(); }
QString RegisterViewModel::geometryReport() const { return m_dataLoader->geometryReport(); }
void RegisterViewModel::setVolumeRangeShift(double shift) { m_dataLoader->setVolumeRangeShift(shift); }
double RegisterViewModel::suggestVolumeRangeShift() const { return m_dataLoader->suggestVolumeRangeShift(); }

ImageRegistration::RegistrationSettings RegisterViewModel::defaultSettings() const
{
    ImageRegistration::RegistrationSettings s;
    const QDir appDir(QCoreApplication::applicationDirPath());
    s.modelDirectory = appDir.filePath("dentalseg").toStdString();
    s.runtimeDirectory = QCoreApplication::applicationDirPath().toStdString();
    QString cache = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation);
    if (cache.isEmpty()) {
        cache = appDir.filePath("cache");
    }
    s.cacheDirectory = QDir(cache).filePath("dentalseg-cache").toStdString();
    QDir().mkpath(QString::fromStdString(s.cacheDirectory));
    s.enableDiagnostics = true;
    s.diagnosticsDirectory = appDir.filePath("debug_dump").toStdString();
    QDir().mkpath(QString::fromStdString(s.diagnosticsDirectory));
    return s;
}

bool RegisterViewModel::startRegistration(ImageRegistration::Jaw jaw, bool stlAsLoaded)
{
    if (m_running || !hasStl() || !hasDicom()) {
        return false;
    }
    ImageRegistration::RegistrationInput input;
    // The worker gets its own STL copy (small) and a shallow copy of the
    // volume: it only reads the voxels, and never runs a pipeline on objects
    // the renderer is using.
    input.sourceStl = vtkSmartPointer<vtkPolyData>::New();
    input.sourceStl->DeepCopy(getStlData());
    input.targetImage = vtkSmartPointer<vtkImageData>::New();
    input.targetImage->ShallowCopy(m_dataLoader->getDicomDataNoFilter());
    input.indexToLps = vtkSmartPointer<vtkMatrix4x4>::New();
    input.indexToLps->DeepCopy(m_dataLoader->indexToLps());
    input.jaw = jaw;
    input.cancel = &m_cancel;
    input.progress = [this](double f, const std::string &stage) {
        const QString text = QString::fromStdString(stage);
        QMetaObject::invokeMethod(this, [this, f, text]() { emit registrationProgress(f, text); },
                                  Qt::QueuedConnection);
    };
    ImageRegistration::RegistrationSettings settings = defaultSettings();
    settings.stlAsLoaded = stlAsLoaded;

    m_cancel = false;
    m_running = true;
    m_pointEvaluator.setTransform(nullptr);
    m_watcher.setFuture(QtConcurrent::run([this, input, settings]() {
        return m_registrationEngine.registerStlToImage(input, settings);
    }));
    return true;
}

void RegisterViewModel::cancelRegistration() { m_cancel = true; }

bool RegisterViewModel::isRegistering() const { return m_running; }

void RegisterViewModel::acceptResult(const ImageRegistration::RegistrationResult &result)
{
    m_pointEvaluator.setTransform(result.success ? result.stlToData.GetPointer() : nullptr);
}

void RegisterViewModel::clearPoints() { m_pointEvaluator.clearPoints(); }

void RegisterViewModel::clearRegistration() { m_pointEvaluator.setTransform(nullptr); }

ImageRegistration::RmsResult RegisterViewModel::calculateRMS() { return m_pointEvaluator.calculateRMS(); }

void RegisterViewModel::savePoint(std::array<double, 3> newPoint, bool isStl)
{
    m_pointEvaluator.savePoint(newPoint, isStl);
}

bool RegisterViewModel::loadStlFile(const QString &filePath)
{
    if (m_running || !m_dataLoader->loadStl(filePath)) {
        return false;
    }
    m_pointEvaluator.clearPoints();
    m_pointEvaluator.setTransform(nullptr);
    emit dataLoaded();
    return true;
}

QVector<DicomSeriesInfo> RegisterViewModel::scanDicomFolder(const QString &folderPath, QString *error) const
{
    return m_dataLoader->scanDicomFolder(folderPath, error);
}

bool RegisterViewModel::loadDicomSeries(const DicomSeriesInfo &series, QString *error)
{
    if (m_running) {
        if (error) {
            *error = "A registration is running.";
        }
        return false;
    }
    if (!m_dataLoader->loadDicomSeries(series, error)) {
        return false;
    }
    m_pointEvaluator.clearPoints();
    m_pointEvaluator.setTransform(nullptr);
    emit dataLoaded();
    return true;
}

bool RegisterViewModel::hasStl() const { return m_dataLoader->hasStl(); }

bool RegisterViewModel::hasDicom() const { return m_dataLoader->hasDicom(); }
