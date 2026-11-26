#include "mainwindow.h"

#include <QApplication>
#include <QCoreApplication>
#include <QDebug>
#include <QFile>
#include <QSurfaceFormat>
#include <QVTKOpenGLNativeWidget.h>

#include <vtkAutoInit.h>

#include "benchrunner.h"

VTK_MODULE_INIT(vtkRenderingOpenGL2);
VTK_MODULE_INIT(vtkInteractionStyle);
VTK_MODULE_INIT(vtkRenderingFreeType);
VTK_MODULE_INIT(vtkRenderingVolumeOpenGL2);

int main(int argc, char *argv[])
{
    // Headless batch mode for the plan's bench (no window, no OpenGL).
    for (int i = 1; i < argc; ++i) {
        if (QString::fromLocal8Bit(argv[i]) == "--bench") {
            QCoreApplication app(argc, argv);
            return runBench(app.arguments());
        }
    }

    // vtkGPUVolumeRayCastMapper with QVTKOpenGLNativeWidget needs MSAA off and
    // shared OpenGL contexts.
    QSurfaceFormat format = QVTKOpenGLNativeWidget::defaultFormat();
    format.setSamples(0);
    QSurfaceFormat::setDefaultFormat(format);
    QCoreApplication::setAttribute(Qt::AA_ShareOpenGLContexts);

    QApplication a(argc, argv);
    QFile styleFile(":/styles/dark_blue.qss");
    if (styleFile.open(QFile::ReadOnly)) {
        QString styleSheet = QLatin1String(styleFile.readAll());
        a.setStyleSheet(styleSheet);
        styleFile.close();
    } else {
        qWarning() << "Failed to load stylesheet!";
    }

    std::shared_ptr<DataLoader> dl = std::make_shared<DataLoader>();
    std::shared_ptr<RegisterViewModel> regVM = std::make_shared<RegisterViewModel>(dl);

    MainWindow w(regVM);
    w.show();
    return a.exec();
}
