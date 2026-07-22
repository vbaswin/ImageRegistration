#pragma once
#include <QVTKOpenGLNativeWidget.h>
#include <vtkActor.h>
#include <vtkCellPicker.h>
#include <vtkGPUVolumeRayCastMapper.h>
#include <vtkProperty.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkSmartPointer.h>
#include <vtkSphereSource.h>

#include <QGroupBox>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QSlider>
#include <QString>
#include <memory>

#include "registerviewmodel.h"
#include "registration/RegistrationTypes.h"
#include "vtkFlyingEdges3D.h"
#include "vtkGenericOpenGLRenderWindow.h"
#include "vtkImageData.h"
#include "vtkPolyDataMapper.h"
#include "vtkRenderer.h"

struct PointMarker {
    vtkSmartPointer<vtkActor> actor;
    vtkRenderer* renderer = nullptr;
    bool isStl;
};

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    MainWindow(std::shared_ptr<RegisterViewModel> rVm, QWidget *parent = nullptr);
    ~MainWindow();

    void setupUI();
    void setupData();
public slots:
    void onSliderChanged(int val);
    void onAutoRegisterClicked(bool checked);
    void onSelectPointsToggled(bool checked);
    void onLoadStlClicked();
    void onLoadDicomClicked();

   private:
    void resetSelectPointsMode();
    bool eventFilter(QObject* watched, QEvent* event) override;
    bool handlePointSelectionClick(QMouseEvent* mouseEvent);
    void addPointMarker(vtkRenderer* renderer, const double point[3], bool);
    void clearPointMarkers();
    void setStlRegistrationState(vtkMatrix4x4* matrix, bool registered);

    void refreshScene(bool resetCameras);
    void updateRmsDisplay(const ImageRegistration::RmsResult& result);
    void showRmsMessage(const QString& text);
    void updateControlsEnabled();

    vtkNew<vtkCellPicker> m_cellPicker;
    std::vector<PointMarker> m_pointMarkers;

    bool m_selectPointsMode = false;

    QWidget* m_container = nullptr;
    QVTKOpenGLNativeWidget *m_vtkWidget = nullptr;
    QWidget *m_rightControlsWidget = nullptr;
    QSlider *m_isoSlider = nullptr;
    QPushButton *m_autoRegisterBtn = nullptr;
    QPushButton* m_selectPointsBtn = nullptr;
    QPushButton* m_clearSelectPointsBtn = nullptr;
    QPushButton* m_loadStlBtn = nullptr;
    QPushButton* m_loadDicomBtn = nullptr;

    QGroupBox* m_rmsBox = nullptr;
    QLabel* m_rmsValueLabel = nullptr;
    QLabel* m_rmsDetailLabel = nullptr;

    QString m_lastStlDir;
    QString m_lastDicomDir;

    vtkNew<vtkGenericOpenGLRenderWindow> m_renderWindow;
    vtkNew<vtkRenderer> m_leftRenderer;
    vtkNew<vtkRenderer> m_rightRenderer;

    vtkNew<vtkPolyDataMapper> m_stlMapper;
    vtkNew<vtkActor> m_stlActor;

    vtkNew<vtkGPUVolumeRayCastMapper> m_dicomMapper;
    vtkNew<vtkVolume> m_dicomVolume;

    // iso surface
    vtkNew<vtkActor> m_dicomActor;
    vtkNew<vtkPolyDataMapper> m_dicomSurfaceMapper;

    std::shared_ptr<RegisterViewModel> m_regVM;
    double m_currentIso = 0;
};
