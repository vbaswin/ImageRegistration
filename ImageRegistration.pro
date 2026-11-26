QT       += core gui

greaterThan(QT_MAJOR_VERSION, 4): QT += widgets


include(./lib_config.pri)

# You can make your code fail to compile if it uses deprecated APIs.
# In order to do so, uncomment the following line.
#DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x060000    # disables all the APIs deprecated before Qt 6.0.0

SOURCES += \
    benchrunner.cpp \
    dataloader.cpp \
    main.cpp \
    mainwindow.cpp \
    precisionslider.cpp \
    registerviewmodel.cpp \
    registration/aicrowns.cpp \
    registration/cbctvolume.cpp \
    registration/dentalregistrationengine.cpp \
    registration/dentalsegmenter.cpp \
    registration/registrationmodel.cpp \
    registration/registrationpointevaluator.cpp \
    registration/stlcrownsegmenter.cpp \
    registration/volumeops.cpp \
    registration/vtkimagesurfaceextractor.cpp

HEADERS += \
    benchrunner.h \
    dataloader.h \
    mainwindow.h \
    precisionslider.h \
    registerviewmodel.h \
    registration/RegistrationTypes.h \
    registration/aicrowns.h \
    registration/cbctvolume.h \
    registration/dentalregistrationengine.h \
    registration/dentalsegmenter.h \
    registration/minijson.h \
    registration/registrationmodel.h \
    registration/registrationpointevaluator.h \
    registration/regmath.h \
    registration/stlcrownsegmenter.h \
    registration/volumeops.h \
    registration/vtkimagesurfaceextractor.h

# Default rules for deployment.
qnx: target.path = /tmp/$${TARGET}/bin
else: unix:!android: target.path = /opt/$${TARGET}/bin
!isEmpty(target.path): INSTALLS += target

RESOURCES += \
    resources/resources.qrc

DISTFILES += \
    lib_config.pri \
    registration/RegistrationUsage.txt \
    registration/THIRD_PARTY_NOTICES.txt



CONFIG += c++17
