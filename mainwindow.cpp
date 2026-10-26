#include "mainwindow.h"

#include <vtkSphereSource.h>
#include <vtkTextProperty.h>

#include <string>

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
    showAutoAccuracyMessage("Run Auto Register to measure");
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
    // Both spin boxes are seeded from the engine's own defaults. They used to
    // carry their own literals, and because performRegistration() passes the
    // spin box value straight into the settings, the UI silently overrode
    // RegistrationTypes.h - editing the default there had no effect at all.
    const ImageRegistration::RegistrationSettings defaultSettings;

    m_enamelIsoSpin = new QSpinBox(m_rightControlsWidget);
    m_enamelIsoSpin->setRange(-1000, 6000);
    m_enamelIsoSpin->setSingleStep(50);
    m_enamelIsoSpin->setValue(qRound(defaultSettings.enamelIsoValue));
    m_enamelIsoSpin->setToolTip(
        "Fallback only. Used when no temp_seg_5class.nii.gz sits beside the\n"
        "DICOM folder, in which case the teeth are located by thresholding the\n"
        "image to 1800-6000 and contouring at this value. When tooth labels\n"
        "load, this control has no effect.");

    m_fullJawIsoSpin = new QSpinBox(m_rightControlsWidget);
    m_fullJawIsoSpin->setRange(-1000, 6000);
    m_fullJawIsoSpin->setSingleStep(50);
    m_fullJawIsoSpin->setValue(qRound(defaultSettings.fullJawIsoValue));
    m_fullJawIsoSpin->setToolTip(
        "Where the CBCT tooth surface is drawn. NOT a tissue threshold: the\n"
        "loaded volume is already masked, so it steps from tooth straight to\n"
        "-1000 in one voxel and this only positions the contour inside that\n"
        "voxel.\n\n"
        "Calibrated against the measured registration error. At 400 the pulp\n"
        "chamber falls below the value and a false surface appears inside\n"
        "every tooth; far below -350 the surface pins to the flat mask face\n"
        "and the shading normals degrade. -350 is the measured optimum.");

    // Which crop cuts the STL down to its crowns before registration. Seeded
    // from the engine default like the spin boxes above.
    using CropMethod = ImageRegistration::RegistrationSettings::CrownCrop::Method;
    m_stlCropCombo = new QComboBox(m_rightControlsWidget);
    m_stlCropCombo->addItem("Classical", static_cast<int>(CropMethod::Classical));
    m_stlCropCombo->addItem("Legacy", static_cast<int>(CropMethod::Legacy));
    m_stlCropCombo->addItem("Off", static_cast<int>(CropMethod::Off));
    m_stlCropCombo->setCurrentIndex(m_stlCropCombo->findData(
        static_cast<int>(defaultSettings.crownCrop.method)));
    m_stlCropCombo->setToolTip(
        "How the STL is cut down to the tooth crowns before registration.\n\n"
        "Classical: 3-D tooth/gum segmentation of the mesh. Handles closed\n"
        "models with a base, flat plates and flaps in the export, and keeps\n"
        "whole crowns. Falls back to Legacy if it cannot level the scan.\n\n"
        "Legacy: the previous height-field crop, kept for comparison.\n\n"
        "Off: the STL is registered as loaded. Use it for scans that are\n"
        "already cut down to the crowns.");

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
    // Landmark deviation: the same registration measured against a handful of
    // hand-picked corresponding points instead of the whole surface. Its own
    // picking noise is larger than the registration error, so it is a sanity
    // check on the surface figure above, not a competing accuracy number.
    m_rmsBox = new QGroupBox("Landmark Deviation", m_rightControlsWidget);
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

    // ---- automatic accuracy readout ----
    // The pipeline's own measure: the distance from every CBCT crown point to
    // the nearest registered STL point. Tens of thousands of points rather than
    // a handful, so it is far less noisy than picking - but it only sees the
    // surfaces the pipeline chose to register, which is why both are shown.
    // Named for WHAT is measured, not who measured it. "Auto/Manual
    // Registration" would read as two registration modes - user-driven
    // alignment is a real feature in most registration software and this app
    // has no such thing. Both boxes describe the same single registration; they
    // differ only in what they measure it against.
    m_autoBox = new QGroupBox("Surface Deviation", m_rightControlsWidget);
    QVBoxLayout* autoLayout = new QVBoxLayout(m_autoBox);

    m_autoValueLabel = new QLabel("--", m_autoBox);
    m_autoValueLabel->setAlignment(Qt::AlignCenter);
    QFont autoFont = m_autoValueLabel->font();
    autoFont.setPointSize(autoFont.pointSize() + 8);
    autoFont.setBold(true);
    m_autoValueLabel->setFont(autoFont);

    m_autoDetailLabel = new QLabel(QString(), m_autoBox);
    m_autoDetailLabel->setAlignment(Qt::AlignCenter);
    m_autoDetailLabel->setWordWrap(true);

    autoLayout->addWidget(m_autoValueLabel);
    autoLayout->addWidget(m_autoDetailLabel);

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
    addFieldRow("STL crown crop", m_stlCropCombo);
    vLayout->addSpacing(12);
    addFieldRow("Volume range shift", m_rangeShiftSpin);
    vLayout->addWidget(m_rangeShiftSlider);
    vLayout->addSpacing(12);
    vLayout->addWidget(m_autoBox);
    vLayout->addSpacing(8);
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

    // ---- label overlay layer ----
    // The pair numbers are 3D props, so in a single layer they are depth-tested
    // against the very surface they annotate and vanish behind cusps and bone -
    // you had to orbit the model to read them. A second layer resets the depth
    // buffer before drawing (PreserveDepthBuffer is off by default), so
    // anything in it is always on top. SetLayer(1) also makes the background
    // transparent, so the geometry below still shows through.
    m_renderWindow->SetNumberOfLayers(2);
    m_leftRenderer->SetLayer(0);
    m_rightRenderer->SetLayer(0);

    m_leftLabelRenderer->SetLayer(1);
    m_rightLabelRenderer->SetLayer(1);
    m_leftLabelRenderer->SetViewport(leftViewPort);
    m_rightLabelRenderer->SetViewport(rightViewPort);

    // Share the cameras so the labels track the view exactly. Never call
    // ResetCamera() on these two - it would reframe the shared camera around
    // the labels instead of around the data.
    m_leftLabelRenderer->SetActiveCamera(m_leftRenderer->GetActiveCamera());
    m_rightLabelRenderer->SetActiveCamera(m_rightRenderer->GetActiveCamera());

    // Two renderers now share each half of the viewport, so the overlays have
    // to opt out of interaction or FindPokedRenderer() could hand picking to an
    // empty renderer and every click would miss.
    m_leftLabelRenderer->InteractiveOff();
    m_rightLabelRenderer->InteractiveOff();

    m_renderWindow->AddRenderer(m_leftLabelRenderer);
    m_renderWindow->AddRenderer(m_rightLabelRenderer);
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
    // Qt reports the cursor in LOGICAL pixels; VTK picks in DEVICE pixels. On
    // any display running at a scale factor other than 100% the two differ by
    // exactly that factor, which is why the marker lands away from the cursor
    // and drifts further the closer you click to the right or bottom edge.
    const double dpr = m_vtkWidget->devicePixelRatioF();
    const int* windowSize = m_renderWindow->GetSize();

    const int x = qRound(mouseEvent->position().x() * dpr);
    const int y = windowSize[1] - qRound(mouseEvent->position().y() * dpr) - 1;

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

    // The picker returns a WORLD position. Once Auto Register has run, the STL
    // actor carries the registration matrix, so a pick on it comes back already
    // in CBCT space - and the evaluator would then apply the transform a second
    // time. Undo the actor's matrix here so a stored STL point is always in the
    // STL's own frame, whether it was picked before or after registration.
    if (isStl && m_stlActor->GetUserMatrix() != nullptr) {
        vtkNew<vtkMatrix4x4> inverse;
        vtkMatrix4x4::Invert(m_stlActor->GetUserMatrix(), inverse);

        const double worldPoint[4] = {point[0], point[1], point[2], 1.0};
        double localPoint[4] = {0.0, 0.0, 0.0, 1.0};
        inverse->MultiplyPoint(worldPoint, localPoint);

        point[0] = localPoint[0];
        point[1] = localPoint[1];
        point[2] = localPoint[2];
    }

    addPointMarker(renderer, point, isStl);
    m_regVM->savePoint({point[0], point[1], point[2]}, isStl);
    updateRmsDisplay(m_regVM->calculateRMS());

    m_renderWindow->Render();
    return true;
}

vtkRenderer* MainWindow::labelRendererFor(vtkRenderer* baseRenderer) const {
    if (baseRenderer == m_rightRenderer.GetPointer()) {
        return m_rightLabelRenderer.GetPointer();
    }
    return m_leftLabelRenderer.GetPointer();
}

void MainWindow::addPointMarker(vtkRenderer* renderer, const double point[3],
                                bool isStl) {
    // Magenta for the scan, green for the CBCT. Both stay distinct from the
    // teal STL surface AND the warm bone, and from each other - so a glance is
    // enough to see which side a marker belongs to once the two sets overlap
    // in the right-hand view after registration.
    const double colour[3] = {isStl ? 0.95 : 0.15, isStl ? 0.15 : 0.95,
                              isStl ? 0.55 : 0.35};

    // Pair number. The evaluator pairs strictly by pick order, so STL point n
    // is compared against CBCT point n; showing both as "n" makes a crossed
    // pairing obvious instead of silently wrong.
    int pairNumber = 1;
    for (const auto& existing : m_pointMarkers) {
        if (existing.isStl == isStl) {
            ++pairNumber;
        }
    }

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
    marker->GetProperty()->SetColor(colour[0], colour[1], colour[2]);
    marker->GetProperty()->SetAmbient(0.45);
    marker->GetProperty()->SetDiffuse(0.8);

    // STL markers are positioned in the STL's own frame, so they need the same
    // matrix the STL actor is carrying in order to render where they were
    // clicked. setStlRegistrationState() keeps this in step afterwards.
    if (isStl) {
        marker->SetUserMatrix(m_stlActor->GetUserMatrix());
    }

    // The billboard anchors on a plain world position rather than a prop
    // matrix, so place it explicitly.
    double world[3] = {point[0], point[1], point[2]};
    if (isStl && m_stlActor->GetUserMatrix() != nullptr) {
        const double local[4] = {point[0], point[1], point[2], 1.0};
        double transformed[4] = {0.0, 0.0, 0.0, 1.0};
        m_stlActor->GetUserMatrix()->MultiplyPoint(local, transformed);
        world[0] = transformed[0];
        world[1] = transformed[1];
        world[2] = transformed[2];
    }

    vtkSmartPointer<vtkBillboardTextActor3D> label =
        vtkSmartPointer<vtkBillboardTextActor3D>::New();
    const std::string text = std::to_string(pairNumber);
    label->SetInput(text.c_str());
    label->SetPosition(world[0], world[1], world[2]);
    label->SetDisplayOffset(0, 14);   // sit just above the sphere
    label->GetTextProperty()->SetFontSize(18);
    label->GetTextProperty()->SetBold(true);
    label->GetTextProperty()->SetColor(colour[0], colour[1], colour[2]);
    label->GetTextProperty()->SetJustificationToCentered();
    label->GetTextProperty()->SetVerticalJustificationToBottom();

    // Text drawn in the translucent pass can be swallowed by the volume
    // rendering; forcing it opaque keeps the numbers readable.
    label->ForceOpaqueOn();

    renderer->AddActor(marker);
    labelRendererFor(renderer)->AddActor(label);

    PointMarker record;
    record.actor = marker;
    record.label = label;
    record.renderer = renderer;
    record.isStl = isStl;
    record.localPosition = {point[0], point[1], point[2]};
    m_pointMarkers.push_back(record);
}

void MainWindow::clearPointMarkers() {
    resetSelectPointsMode();
    for (const auto& marker : m_pointMarkers) {
        m_leftRenderer->RemoveActor(marker.actor);
        m_rightRenderer->RemoveActor(marker.actor);
        m_leftLabelRenderer->RemoveActor(marker.label);
        m_rightLabelRenderer->RemoveActor(marker.label);
    }

    m_pointMarkers.clear();
    m_regVM->clearPoints();
    showRmsMessage("No picked points");
    // The automatic measure is independent of picking, so it is deliberately
    // left alone here.

    m_renderWindow->Render();
}

void MainWindow::setStlRegistrationState(vtkMatrix4x4* matrix,
                                         bool registered) {
    // The evaluator's transform has to mirror what is actually on screen. It
    // used to outlive the displayed registration: after un-toggling Auto
    // Register the STL was drawn unregistered, but the matrix was still held,
    // so picking a pair reported an RMS for a registration nobody was looking
    // at. That is the "RMS appears before I click Auto Register" case.
    if (!registered) {
        m_regVM->clearRegistration();
    }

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
        m_leftLabelRenderer->RemoveActor(marker.label);
        m_rightLabelRenderer->RemoveActor(marker.label);

        marker.actor->SetUserMatrix(matrix);

        // The label has no prop matrix to ride on, so move it by hand.
        const double local[4] = {marker.localPosition[0],
                                 marker.localPosition[1],
                                 marker.localPosition[2], 1.0};
        double world[4] = {0.0, 0.0, 0.0, 1.0};
        if (matrix != nullptr) {
            matrix->MultiplyPoint(local, world);
        } else {
            world[0] = local[0];
            world[1] = local[1];
            world[2] = local[2];
        }
        marker.label->SetPosition(world[0], world[1], world[2]);

        targetRenderer->AddActor(marker.actor);
        labelRendererFor(targetRenderer)->AddActor(marker.label);
        marker.renderer = targetRenderer;
    }
}

void MainWindow::setupData() {
    // Wire the static parts of the pipeline once. The data itself is attached
    // in refreshScene(), which runs again after every user-triggered load.
    m_stlActor->SetMapper(m_stlMapper);

    // The scan renders in a cool teal against the CBCT's warm palette - tans,
    // creams and greys. It was previously the default white, which is almost
    // exactly cortical bone's colour, so the two surfaces blended and the
    // overlap could not be judged. Teal is the far side of the blue-yellow
    // axis from bone, so it stays separable under red-green colour blindness;
    // a green overlay would not, and green is already the picked-point colour.
    m_stlActor->GetProperty()->SetColor(0.16, 0.68, 0.75);
    m_stlActor->GetProperty()->SetAmbient(0.20);
    m_stlActor->GetProperty()->SetDiffuse(0.70);

    // The default property has no specular at all, which flattens the cusps
    // and fissures. A tight highlight makes the occlusal relief readable, so
    // you can see which surfaces are seated and which are floating.
    m_stlActor->GetProperty()->SetSpecular(0.35);
    m_stlActor->GetProperty()->SetSpecularPower(40.0);
    m_stlActor->GetProperty()->SetInterpolationToPhong();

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

    // vtkCellPicker ray-casts a volume until the opacity crosses this value;
    // without it a pick on the volume returns nothing.
    m_cellPicker->SetVolumeOpacityIsovalue(0.05);

    // By default the picker consults only the SCALAR opacity function, so it
    // ignores the gradient opacity that now shapes what is actually drawn -
    // meaning it can stop at a location that is invisible on screen, in front
    // of the surface you clicked. This makes it use the same product the
    // renderer does.
    m_cellPicker->UseVolumeGradientOpacityOn();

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
        showAutoAccuracyMessage("No data loaded");
        return;
    }

    refreshScene(true);
    updateControlsEnabled();
    showRmsMessage(m_regVM->hasDicom() ? "Ready - run Auto Register"
                                       : "Now load a DICOM folder");
    showAutoAccuracyMessage("Run Auto Register to measure");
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
        showAutoAccuracyMessage("No data loaded");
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
    showAutoAccuracyMessage("Run Auto Register to measure");
}

void MainWindow::showRmsMessage(const QString& text) {
    m_rmsValueLabel->setText("--");
    m_rmsValueLabel->setStyleSheet(QString());
    m_rmsDetailLabel->setText(text);
    m_rmsBox->setStyleSheet(QString());
}

void MainWindow::showAutoAccuracyMessage(const QString& text) {
    m_autoValueLabel->setText("--");
    m_autoValueLabel->setStyleSheet(QString());
    m_autoDetailLabel->setText(text);
    m_autoBox->setStyleSheet(QString());
}

void MainWindow::updateAutoAccuracyDisplay(
    const ImageRegistration::RegistrationResult& result) {
    if (!result.autoResidualValid) {
        showAutoAccuracyMessage("No automatic measure available");
        return;
    }

    m_autoValueLabel->setText(
        QString::number(result.autoResidualRms, 'f', 3) + " mm");

    m_autoDetailLabel->setText(
        QString("median %1 mm | %2% under 0.5 mm\n%3 CBCT surface points\nSTL crop: %4")
            .arg(QString::number(result.autoResidualP50, 'f', 3))
            .arg(QString::number(result.autoResidualWithin05, 'f', 1))
            .arg(result.autoResidualPoints)
            .arg(QString::fromStdString(result.stlCropMethod)));
    m_autoDetailLabel->setToolTip(QString::fromStdString(result.stlCropSummary));

    // Same thresholds as the picked-point box so the two read alike.
    const QString colour = result.autoResidualRms < 1.0   ? "#3fa34d"
                           : result.autoResidualRms < 2.0 ? "#c9a227"
                                                          : "#c0392b";

    m_autoBox->setStyleSheet(
        QString("QGroupBox { border: 2px solid %1; border-radius: 6px; "
                "margin-top: 8px; padding: 8px; } "
                "QGroupBox::title { subcontrol-origin: margin; left: 8px; }")
            .arg(colour));
    m_autoValueLabel->setStyleSheet(QString("color: %1;").arg(colour));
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
            m_regVM->performRegistration(
                m_enamelIsoSpin->value(), m_fullJawIsoSpin->value(),
                static_cast<ImageRegistration::RegistrationSettings::CrownCrop::Method>(
                    m_stlCropCombo->currentData().toInt()));

        qDebug() << "Execution Time:" << timer.elapsed() / 1000.0 << "s.";

        if (!result.success) {
            qWarning() << "Registration failed:"
                       << QString::fromStdString(result.message);

            m_autoRegisterBtn->setChecked(false);
            setStlRegistrationState(identityMatrix.GetPointer(), false);
            showRmsMessage("Registration failed: " +
                           QString::fromStdString(result.message));
            showAutoAccuracyMessage("Registration failed");
            m_renderWindow->Render();
            return;
        }

        qDebug().noquote() << "Registration:" << QString::fromStdString(result.message);
        setStlRegistrationState(result.transformMatrix.GetPointer(), true);
        updateAutoAccuracyDisplay(result);
        updateRmsDisplay(m_regVM->calculateRMS());

    } else {
        // Un-toggled: STL is shown unregistered again, so neither the last RMS
        // nor the automatic measure describes what is on screen.
        setStlRegistrationState(identityMatrix.GetPointer(), false);
        showRmsMessage("Registration cleared");
        showAutoAccuracyMessage("Registration cleared");
    }

    m_renderWindow->Render();
}
