#pragma once
#include <QVTKOpenGLNativeWidget.h>
#include <vtkActor.h>
#include <vtkBillboardTextActor3D.h>
#include <vtkCellPicker.h>
#include <vtkGPUVolumeRayCastMapper.h>
#include <vtkProperty.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkSmartPointer.h>
#include <vtkSphereSource.h>
#include <vtkVolume.h>
#include <vtkVolumeProperty.h>

#include <QCheckBox>
#include <QComboBox>
#include <QElapsedTimer>
#include <QGroupBox>
#include <QLabel>
#include <QMainWindow>
#include <QProgressBar>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QString>
#include <array>
#include <memory>

#include "precisionslider.h"
#include "registerviewmodel.h"
#include "registration/RegistrationTypes.h"
#include "vtkFlyingEdges3D.h"
#include "vtkGenericOpenGLRenderWindow.h"
#include "vtkImageData.h"
#include "vtkPolyDataMapper.h"
#include "vtkRenderer.h"

struct PointMarker {
    vtkSmartPointer<vtkActor> actor;

    // Pair number, so a crossed pairing is visible: STL point 3 and CBCT
    // point 3 both read "3", and if they are nowhere near each other the
    // picks were made out of order.
    vtkSmartPointer<vtkBillboardTextActor3D> label;

    vtkRenderer* renderer = nullptr;
    bool isStl = false;

    // The sphere carries the registration matrix via SetUserMatrix, but the
    // billboard takes a plain world position, so the pick is also kept in the
    // STL's own frame and re-transformed whenever the registration changes.
    std::array<double, 3> localPosition{{0.0, 0.0, 0.0}};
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
    void onRangeShiftChanged(int val);
    void onAutoRegisterClicked(bool checked);
    void onSelectPointsToggled(bool checked);
    void onLoadStlClicked();
    void onLoadDicomClicked();
    void onCancelClicked();
    void onRegistrationProgress(double fraction, const QString& stage);
    void onRegistrationFinished(const ImageRegistration::RegistrationResult& result);

   private:
    void resetSelectPointsMode();
    bool eventFilter(QObject* watched, QEvent* event) override;
    bool handlePointSelectionClick(QMouseEvent* mouseEvent);
    void addPointMarker(vtkRenderer* renderer, const double point[3], bool);
    void clearPointMarkers();
    vtkRenderer* labelRendererFor(vtkRenderer* baseRenderer) const;
    void setStlRegistrationState(vtkMatrix4x4* matrix, bool registered);

    void refreshScene(bool resetCameras);
    void applySuggestedRangeShift();
    void updateRmsDisplay(const ImageRegistration::RmsResult& result);
    void showRmsMessage(const QString& text);
    void updateAutoAccuracyDisplay(const ImageRegistration::RegistrationResult& result);
    // Also clears the Registration Time box: it belongs to the same run.
    void showAutoAccuracyMessage(const QString& text);
    // elapsedSec < 0 shows "--".
    void showRegisterTime(double elapsedSec, const QString& caption);
    void updateControlsEnabled();

    vtkNew<vtkCellPicker> m_cellPicker;
    std::vector<PointMarker> m_pointMarkers;

    bool m_selectPointsMode = false;

    QWidget* m_container = nullptr;
    QVTKOpenGLNativeWidget *m_vtkWidget = nullptr;
    QWidget *m_rightControlsWidget = nullptr;
    PrecisionSlider* m_rangeShiftSlider = nullptr;
    QSpinBox* m_rangeShiftSpin = nullptr;

    // The operator always says which jaw the STL is; nothing is guessed.
    QComboBox* m_jawCombo = nullptr;
    // The STL is already cut down to the crowns: register it as loaded.
    QCheckBox* m_asLoadedCheck = nullptr;
    QProgressBar* m_progressBar = nullptr;
    QLabel* m_progressLabel = nullptr;
    QPushButton* m_cancelBtn = nullptr;
    QPushButton *m_autoRegisterBtn = nullptr;
    // Started on the Auto Register click, read when the STL is drawn with
    // its transform: the time the operator waits, shown in the Registration
    // Time box.
    QElapsedTimer m_registerClock;
    QPushButton* m_selectPointsBtn = nullptr;
    QPushButton* m_clearSelectPointsBtn = nullptr;
    QPushButton* m_loadStlBtn = nullptr;
    QPushButton* m_loadDicomBtn = nullptr;

    QGroupBox* m_rmsBox = nullptr;
    QLabel* m_rmsValueLabel = nullptr;
    QLabel* m_rmsDetailLabel = nullptr;

    // The pipeline's own self-check, shown alongside the picked-point RMS.
    QGroupBox* m_autoBox = nullptr;
    QLabel* m_autoValueLabel = nullptr;
    QLabel* m_autoDetailLabel = nullptr;

    // Auto Register click -> STL drawn with its transform, in seconds.
    QGroupBox* m_timeBox = nullptr;
    QLabel* m_timeValueLabel = nullptr;
    QLabel* m_timeDetailLabel = nullptr;

    QString m_lastStlDir;
    QString m_lastDicomDir;

    vtkNew<vtkGenericOpenGLRenderWindow> m_renderWindow;
    vtkNew<vtkRenderer> m_leftRenderer;
    vtkNew<vtkRenderer> m_rightRenderer;

    // Overlay layer holding nothing but the pair-number labels. A non-zero
    // layer is cleared of depth before it draws, so the numbers are never
    // buried by the surface they annotate.
    vtkNew<vtkRenderer> m_leftLabelRenderer;
    vtkNew<vtkRenderer> m_rightLabelRenderer;

    vtkNew<vtkPolyDataMapper> m_stlMapper;
    vtkNew<vtkActor> m_stlActor;

    // Right-hand view: direct volume rendering of the raw, unfiltered DICOM.
    vtkNew<vtkGPUVolumeRayCastMapper> m_dicomMapper;
    vtkNew<vtkVolume> m_dicomVolume;

    std::shared_ptr<RegisterViewModel> m_regVM;
};
