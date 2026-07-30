#include "mainwindow.h"

#include <vtkSphereSource.h>

#include <QDebug>
#include <QElapsedTimer>
#include <QEvent>
#include <QFileDialog>
#include <QFileInfo>
#include <QFont>
#include <QHBoxLayout>
#include <QMouseEvent>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QStringList>
#include <QVBoxLayout>

MainWindow::MainWindow(std::shared_ptr<RegisterViewModel> rVM, QWidget *parent)
    : QMainWindow(parent)
    , m_regVM(rVM)
{
    this->resize(1920, 1080);
    setupUI();
    setupData();

    connect(m_rangeShiftSlider, &QSlider::valueChanged, this,
            &MainWindow::onRangeShiftChanged);

    // Slider and spin box mirror each other. The echo stops on its own: the
    // second setValue() finds the value already set and stays quiet.
    connect(m_rangeShiftSlider, &QSlider::valueChanged, m_rangeShiftSpin,
            &QSpinBox::setValue);
    connect(m_rangeShiftSpin, &QSpinBox::valueChanged, m_rangeShiftSlider,
            &QSlider::setValue);
    connect(m_autoRegisterBtn, &QPushButton::toggled, this, &MainWindow::onAutoRegisterClicked);
    connect(m_selectPointsBtn, &QPushButton::toggled, this,
            &MainWindow::onSelectPointsToggled);
    connect(m_clearSelectPointsBtn, &QPushButton::clicked, this,
            &MainWindow::clearPointMarkers);
    connect(m_loadStlBtn, &QPushButton::clicked, this,
            &MainWindow::onLoadStlClicked);
    connect(m_loadDicomBtn, &QPushButton::clicked, this,
            &MainWindow::onLoadDicomClicked);

    updateControlsEnabled();
    showRmsMessage("Load an STL and a DICOM folder to begin");
}

MainWindow::~MainWindow() {}

void MainWindow::setupUI()
{
    m_container = new QWidget(this);
    this->setCentralWidget(m_container);
    QHBoxLayout *hLayout = new QHBoxLayout(m_container);

    m_vtkWidget = new QVTKOpenGLNativeWidget(m_container);
    m_rightControlsWidget = new QWidget(m_container);
    m_rightControlsWidget->setObjectName("rightControls");

    hLayout->addWidget(m_vtkWidget, 6);
    hLayout->addWidget(m_rightControlsWidget, 1);

    m_loadStlBtn = new QPushButton("Load STL...", m_rightControlsWidget);
    m_loadDicomBtn =
        new QPushButton("Load DICOM Folder...", m_rightControlsWidget);

    m_autoRegisterBtn = new QPushButton("Auto Register", m_rightControlsWidget);
    m_selectPointsBtn = new QPushButton("Select Points", m_rightControlsWidget);
    m_clearSelectPointsBtn =
        new QPushButton("Clear Points", m_rightControlsWidget);
    m_autoRegisterBtn->setCheckable(true);
    m_selectPointsBtn->setCheckable(true);

    // The two contour values Auto Register extracts its target surfaces at.
    // Neither is on screen any more - the right view is a volume rendering -
    // so they are plain typed settings rather than slider-driven.
    m_enamelIsoSpin = new QSpinBox(m_rightControlsWidget);
    m_enamelIsoSpin->setRange(-1000, 6000);
    m_enamelIsoSpin->setSingleStep(50);
    m_enamelIsoSpin->setValue(400);
    m_enamelIsoSpin->setToolTip(
        "Fallback only. Used when no temp_seg_5class.nii.gz sits beside the\n"
        "DICOM folder, in which case the teeth are located by thresholding the\n"
        "image to 1800-6000 and contouring at this value. When tooth labels\n"
        "load, this control has no effect.");

    m_fullJawIsoSpin = new QSpinBox(m_rightControlsWidget);
    m_fullJawIsoSpin->setRange(-1000, 6000);
    m_fullJawIsoSpin->setSingleStep(50);
    m_fullJawIsoSpin->setValue(400);
    m_fullJawIsoSpin->setToolTip(
        "Contour value for the full jaw target surface, taken straight from\n"
        "the unthresholded image.");

    // The slider shifts the volume transfer functions along the scalar axis.
    // Its real starting value is chosen per series in
    // applySuggestedRangeShift(); 0 is the no-shift identity.
    m_rangeShiftSpin = new QSpinBox(m_rightControlsWidget);
    m_rangeShiftSpin->setRange(-2000, 2000);
    m_rangeShiftSpin->setSingleStep(10);
    m_rangeShiftSpin->setValue(0);

    m_rangeShiftSlider = new PrecisionSlider(Qt::Horizontal, m_rightControlsWidget);
    m_rangeShiftSlider->setMinimum(m_rangeShiftSpin->minimum());
    m_rangeShiftSlider->setMaximum(m_rangeShiftSpin->maximum());
    m_rangeShiftSlider->setValue(0);
    m_rangeShiftSlider->setMinimumWidth(200);

    // Roughly a seventh of a unit per pixel when easing the handle along, six
    // per pixel when thrown - the full 4000-unit span stays one gesture away
    // without giving up single-unit trimming.
    m_rangeShiftSlider->setDragGain(0.15, 6.0);
    m_rangeShiftSlider->setToolTip(
        "Slides the opacity/colour preset along the scalar axis.\n"
        "Drag right to fade out soft tissue and leave bone and teeth.\n"
        "Drag slowly for fine steps, quickly to cover ground; the wheel and\n"
        "arrow keys move one unit at a time.");

    // ---- RMSE readout box ----
    m_rmsBox = new QGroupBox("Registration Accuracy", m_rightControlsWidget);
    QVBoxLayout *rmsLayout = new QVBoxLayout(m_rmsBox);

    m_rmsValueLabel = new QLabel("--", m_rmsBox);
    m_rmsValueLabel->setAlignment(Qt::AlignCenter);
    QFont rmsFont = m_rmsValueLabel->font();
    rmsFont.setPointSize(rmsFont.pointSize() + 8);
    rmsFont.setBold(true);
    m_rmsValueLabel->setFont(rmsFont);

    m_rmsDetailLabel = new QLabel(QString(), m_rmsBox);
    m_rmsDetailLabel->setAlignment(Qt::AlignCenter);
    m_rmsDetailLabel->setWordWrap(true);

    rmsLayout->addWidget(m_rmsValueLabel);
    rmsLayout->addWidget(m_rmsDetailLabel);

    QVBoxLayout *vLayout = new QVBoxLayout(m_rightControlsWidget);

    // Caption on the left, the editable field on the right.
    auto addFieldRow = [this, vLayout](const QString &caption, QWidget *field) {
        QHBoxLayout *row = new QHBoxLayout();
        row->addWidget(new QLabel(caption, m_rightControlsWidget));
        row->addStretch(1);
        row->addWidget(field);
        vLayout->addLayout(row);
    };

    vLayout->addWidget(m_loadStlBtn);
    vLayout->addWidget(m_loadDicomBtn);
    vLayout->addSpacing(12);
    vLayout->addWidget(m_autoRegisterBtn);
    vLayout->addWidget(m_selectPointsBtn);
    vLayout->addWidget(m_clearSelectPointsBtn);
    vLayout->addSpacing(12);
    addFieldRow("Enamel isovalue (fallback)", m_enamelIsoSpin);
    addFieldRow("Full jaw isovalue", m_fullJawIsoSpin);
    vLayout->addSpacing(12);
    addFieldRow("Volume range shift", m_rangeShiftSpin);
    vLayout->addWidget(m_rangeShiftSlider);
    vLayout->addSpacing(12);
    vLayout->addWidget(m_rmsBox);
    vLayout->addStretch(1);

    m_vtkWidget->setRenderWindow(m_renderWindow);
    m_vtkWidget->installEventFilter(this);
    m_cellPicker->SetTolerance(0.005);

    m_renderWindow->AddRenderer(m_leftRenderer);
    m_renderWindow->AddRenderer(m_rightRenderer);

    m_leftRenderer->SetBackground(2 / 255.0, 8 / 255.0, 5 / 255.0);
    m_rightRenderer->SetBackground(7 / 255.0, 3 / 255.0, 6 / 255.0);

    // [xmin, ymin, xmax, ymax]
    double leftViewPort[4] = {0.0, 0.0, 0.5, 1.0};
    double rightViewPort[4] = {0.5, 0.0, 1.0, 1.0};

    m_leftRenderer->SetViewport(leftViewPort);
    m_rightRenderer->SetViewport(rightViewPort);
}

void MainWindow::onSelectPointsToggled(bool checked) {
    m_selectPointsMode = checked;
    qDebug() << "Select points mode: " << (checked ? "ON" : "OFF");
}

bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
    if (watched == m_vtkWidget && m_selectPointsMode &&
        event->type() == QEvent::MouseButtonPress) {
        auto* mouseEvent = static_cast<QMouseEvent*>(event);

        if (mouseEvent->button() == Qt::LeftButton) {
            return handlePointSelectionClick(mouseEvent);
        }
    }
    return QMainWindow::eventFilter(watched, event);
}

bool MainWindow::handlePointSelectionClick(QMouseEvent* mouseEvent) {
    const int x = mouseEvent->pos().x();
    const int y = m_vtkWidget->height() - mouseEvent->pos().y() - 1;

    vtkRenderWindowInteractor* interactor = m_renderWindow->GetInteractor();

    if (!interactor) {
        qDebug() << "No vtk interactor found";
        return true;
    }

    vtkRenderer* renderer = interactor->FindPokedRenderer(x, y);
    if (!renderer) {
        qDebug() << "No renderer found at click.";
        return true;
    }

    const int picked = m_cellPicker->Pick(x, y, 0.0, renderer);

    if (!picked) {
        qDebug() << "No surface picked.";
        return true;
    }

    // GetProp3D() covers both cases: the STL actor and the DICOM volume.
    // GetActor() alone would be null for a hit on the volume.
    bool isStl = true;
    vtkProp3D* pickedProp = m_cellPicker->GetProp3D();
    if (pickedProp != m_stlActor.GetPointer()) {
        isStl = false;

        if (pickedProp != m_dicomVolume.GetPointer()) {
            qDebug() << "Picked prop is not STL or CBCT.";
            return true;
        }
    }

    double point[3];
    m_cellPicker->GetPickPosition(point);

    addPointMarker(renderer, point, isStl);
    m_regVM->savePoint({point[0], point[1], point[2]}, isStl);
    updateRmsDisplay(m_regVM->calculateRMS());

    m_renderWindow->Render();
    return true;
}

void MainWindow::addPointMarker(vtkRenderer* renderer, const double point[3],
                                bool isStl) {
    vtkSmartPointer<vtkSphereSource> sphere =
        vtkSmartPointer<vtkSphereSource>::New();

    sphere->SetCenter(point[0], point[1], point[2]);
    sphere->SetRadius(1.0);
    sphere->SetThetaResolution(16);
    sphere->SetPhiResolution(16);
    sphere->Update();

    vtkSmartPointer<vtkPolyDataMapper> mapper =
        vtkSmartPointer<vtkPolyDataMapper>::New();
    mapper->SetInputConnection(sphere->GetOutputPort());

    vtkSmartPointer<vtkActor> marker = vtkSmartPointer<vtkActor>::New();

    marker->SetMapper(mapper);
    marker->GetProperty()->SetColor(0.0, 1.0, 0.0);
    marker->GetProperty()->SetAmbient(0.4);
    marker->GetProperty()->SetDiffuse(0.8);

    renderer->AddActor(marker);
    m_pointMarkers.push_back({marker, renderer, isStl});
}

void MainWindow::clearPointMarkers() {
    resetSelectPointsMode();
    for (const auto& marker : m_pointMarkers) {
        m_leftRenderer->RemoveActor(marker.actor);
        m_rightRenderer->RemoveActor(marker.actor);
    }

    m_pointMarkers.clear();
    m_regVM->clearPoints();
    showRmsMessage("No picked points");

    m_renderWindow->Render();
}

void MainWindow::setStlRegistrationState(vtkMatrix4x4* matrix,
                                         bool registered) {
    vtkRenderer* targetRenderer =
        registered ? m_rightRenderer.GetPointer() : m_leftRenderer.GetPointer();

    m_leftRenderer->RemoveActor(m_stlActor);
    m_rightRenderer->RemoveActor(m_stlActor);
    if (m_regVM->hasStl()) {
        targetRenderer->AddActor(m_stlActor);
    }
    m_stlActor->SetUserMatrix(matrix);

    for (auto& marker : m_pointMarkers) {
        if (!marker.isStl) {
            continue;
        }

        m_leftRenderer->RemoveActor(marker.actor);
        m_rightRenderer->RemoveActor(marker.actor);

        marker.actor->SetUserMatrix(matrix);
        targetRenderer->AddActor(marker.actor);
        marker.renderer = targetRenderer;
    }
}

void MainWindow::setupData() {
    // Wire the static parts of the pipeline once. The data itself is attached
    // in refreshScene(), which runs again after every user-triggered load.
    m_stlActor->SetMapper(m_stlMapper);

    // Right view is a direct volume rendering of the raw scalars, so the
    // transfer functions (not an isovalue) decide what is visible.
    m_dicomMapper->SetBlendModeToComposite();

    // SampleDistance defaults to 1.0 mm, which is 2.3x the 0.4286 mm voxel -
    // that undersampling along each ray is what produces the woven texture
    // across the bone. AutoAdjustSampleDistances then degrades it further
    // whenever the camera moves.
    m_dicomMapper->SetAutoAdjustSampleDistances(0);
    m_dicomMapper->SetSampleDistance(0.2f);      // ~half a voxel
    m_dicomMapper->SetImageSampleDistance(1.0f); // one ray per pixel

    // Randomises each ray's start offset, which breaks up the residual banding
    // that a fixed step size leaves behind.
    m_dicomMapper->SetUseJittering(1);

    m_dicomVolume->SetMapper(m_dicomMapper);
    m_dicomVolume->SetProperty(m_regVM->getVolProps());

    // vtkCellPicker ray-casts a volume until the accumulated opacity crosses
    // this value; without it a pick on the volume returns nothing.
    m_cellPicker->SetVolumeOpacityIsovalue(0.05);

    refreshScene(true);
}

// Rebuilds the scene from whatever data is currently loaded.
// Safe to call any number of times, with or without data present.
void MainWindow::refreshScene(bool resetCameras) {
    // 1. Detach actors first so no renderer holds a mapper mid-swap.
    m_leftRenderer->RemoveActor(m_stlActor);
    m_rightRenderer->RemoveActor(m_stlActor);
    m_rightRenderer->RemoveViewProp(m_dicomVolume);

    // 2. Drop any registration transform - it belonged to the old data.
    m_stlActor->SetUserMatrix(nullptr);

    // 3. Attach the new data.
    const bool haveStl = m_regVM->hasStl();
    if (haveStl) {
        m_stlMapper->SetInputData(m_regVM->getStlData());
        m_leftRenderer->AddActor(m_stlActor);
    } else {
        m_stlMapper->SetInputData(nullptr);
    }

    // The right view shows the volume exactly as read: no threshold, no
    // smoothing, no isosurface extraction.
    bool haveVolume = false;
    if (m_regVM->hasDicom()) {
        vtkSmartPointer<vtkImageData> raw = m_regVM->getRawDicomData();
        m_dicomMapper->SetInputData(raw);

        if (raw != nullptr && raw->GetNumberOfPoints() > 0) {
            m_rightRenderer->AddViewProp(m_dicomVolume);
            haveVolume = true;
        }
    } else {
        // Cast is required: SetInputData is overloaded on three dataset types.
        m_dicomMapper->SetInputData(static_cast<vtkImageData*>(nullptr));
    }

    // 4. Only reset a camera on a renderer that actually contains something -
    //    ResetCamera() on an empty renderer produces a NaN camera.
    if (resetCameras) {
        if (haveStl) {
            m_leftRenderer->ResetCamera();
        }
        if (haveVolume) {
            m_rightRenderer->ResetCamera();
        }
    }

    m_renderWindow->Render();
}

void MainWindow::updateControlsEnabled() {
    const bool ready = m_regVM->hasStl() && m_regVM->hasDicom();

    m_autoRegisterBtn->setEnabled(ready);
    m_selectPointsBtn->setEnabled(ready);
    m_clearSelectPointsBtn->setEnabled(ready);
    m_rangeShiftSlider->setEnabled(m_regVM->hasDicom());
    m_rangeShiftSpin->setEnabled(m_regVM->hasDicom());
}

void MainWindow::onLoadStlClicked() {
    const QString path = QFileDialog::getOpenFileName(
        this, "Select STL file", m_lastStlDir,
        "STL files (*.stl);;All files (*)");

    if (path.isEmpty()) {
        return;  // user cancelled
    }

    m_lastStlDir = QFileInfo(path).absolutePath();

    // Tear down everything that refers to the outgoing dataset BEFORE loading.
    resetSelectPointsMode();
    m_autoRegisterBtn->setChecked(false);
    clearPointMarkers();

    if (!m_regVM->loadStlFile(path)) {
        showRmsMessage("STL load failed - see application output");
        return;
    }

    refreshScene(true);
    updateControlsEnabled();
    showRmsMessage(m_regVM->hasDicom() ? "Ready - run Auto Register"
                                       : "Now load a DICOM folder");
}

void MainWindow::onLoadDicomClicked() {
    const QString dir = QFileDialog::getExistingDirectory(
        this, "Select DICOM series folder", m_lastDicomDir,
        QFileDialog::ShowDirsOnly | QFileDialog::DontResolveSymlinks);

    if (dir.isEmpty()) {
        return;  // user cancelled
    }

    m_lastDicomDir = dir;

    resetSelectPointsMode();
    m_autoRegisterBtn->setChecked(false);
    clearPointMarkers();

    if (!m_regVM->loadDicomFolder(dir)) {
        showRmsMessage("DICOM load failed - see application output");
        return;
    }

    // Must run before the scene is rendered: the transfer functions decide
    // whether the volume shows up at all.
    applySuggestedRangeShift();
    refreshScene(true);
    updateControlsEnabled();

    qDebug().noquote() << m_regVM->labelStatus();
    showRmsMessage(m_regVM->hasStl() ? "Ready - run Auto Register"
                                     : "Now load an STL file");
}

void MainWindow::showRmsMessage(const QString& text) {
    m_rmsValueLabel->setText("--");
    m_rmsValueLabel->setStyleSheet(QString());
    m_rmsDetailLabel->setText(text);
    m_rmsBox->setStyleSheet(QString());
}

void MainWindow::updateRmsDisplay(const ImageRegistration::RmsResult& result) {
    if (!result.valid) {
        showRmsMessage(QString::fromStdString(result.message));
        return;
    }

    m_rmsValueLabel->setText(QString::number(result.rms, 'f', 3) + " mm");

    QStringList perPair;
    for (int i = 0; i < static_cast<int>(result.pairErrors.size()); ++i) {
        perPair << QString("P%1: %2")
                       .arg(i + 1)
                       .arg(QString::number(result.pairErrors[i], 'f', 2));
    }
    m_rmsDetailLabel->setText(QString("%1 point pairs\n%2")
                                  .arg(result.pairCount)
                                  .arg(perPair.join("   ")));

    // Green under 1 mm, amber under 2 mm, red beyond.
    const QString colour = result.rms < 1.0   ? "#3fa34d"
                           : result.rms < 2.0 ? "#c9a227"
                                              : "#c0392b";

    m_rmsBox->setStyleSheet(
        QString("QGroupBox { border: 2px solid %1; border-radius: 6px; "
                "margin-top: 8px; padding: 8px; } "
                "QGroupBox::title { subcontrol-origin: margin; left: 8px; }")
            .arg(colour));
    m_rmsValueLabel->setStyleSheet(QString("color: %1;").arg(colour));
}

void MainWindow::onRangeShiftChanged(int val)
{
    if (!m_regVM->hasDicom()) {
        return;
    }

    m_regVM->setVolumeRangeShift(static_cast<double>(val));
    m_renderWindow->Render();
}

// Picks the shift that lines the HU preset up with this particular series and
// pushes it through the slider, so the first frame after a load is already
// readable instead of a solid fog block.
void MainWindow::applySuggestedRangeShift() {
    if (!m_regVM->hasDicom()) {
        return;
    }

    const int suggested =
        qBound(m_rangeShiftSlider->minimum(),
               qRound(m_regVM->suggestVolumeRangeShift()),
               m_rangeShiftSlider->maximum());

    if (m_rangeShiftSlider->value() != suggested) {
        m_rangeShiftSlider->setValue(suggested);  // valueChanged does the work
    } else {
        // setValue() stays silent when the value is unchanged, and a reload
        // still has to push the shift through to the transfer functions.
        onRangeShiftChanged(suggested);
    }
}
void MainWindow::resetSelectPointsMode() {
    m_selectPointsMode = false;

    if (m_selectPointsBtn && m_selectPointsBtn->isChecked()) {
        m_selectPointsBtn->setChecked(false);
    }
}

void MainWindow::onAutoRegisterClicked(bool checked) {
    resetSelectPointsMode();
    vtkNew<vtkMatrix4x4> identityMatrix;
    identityMatrix->Identity();

    if (checked) {
        setStlRegistrationState(identityMatrix.GetPointer(), false);

        QElapsedTimer timer;
        timer.start();

        ImageRegistration::RegistrationResult result =
            m_regVM->performRegistration(m_enamelIsoSpin->value(),
                                         m_fullJawIsoSpin->value());

        qDebug() << "Execution Time:" << timer.elapsed() / 1000.0 << "s.";

        if (!result.success) {
            qWarning() << "Registration failed:"
                       << QString::fromStdString(result.message);

            m_autoRegisterBtn->setChecked(false);
            setStlRegistrationState(identityMatrix.GetPointer(), false);
            showRmsMessage("Registration failed: " +
                           QString::fromStdString(result.message));
            m_renderWindow->Render();
            return;
        }

        setStlRegistrationState(result.transformMatrix.GetPointer(), true);
        updateRmsDisplay(m_regVM->calculateRMS());

    } else {
        // Un-toggled: STL is shown unregistered again, so the last RMS no
        // longer describes what is on screen.
        setStlRegistrationState(identityMatrix.GetPointer(), false);
        showRmsMessage("Registration cleared");
    }

    m_renderWindow->Render();
}
