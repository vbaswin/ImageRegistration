QT += core gui widgets opengl openglwidgets

CONFIG += c++17
CONFIG += release force_debug_info

QMAKE_CFLAGS_RELEASE_WITH_DEBUGINFO     -= -O2 /O2 -O1 /O1 -Zi /Zi
QMAKE_CXXFLAGS_RELEASE_WITH_DEBUGINFO   -= -O2 /O2 -O1 /O1 -Zi /Zi
QMAKE_CFLAGS_RELEASE_WITH_DEBUGINFO     += /Z7 /FS
QMAKE_CXXFLAGS_RELEASE_WITH_DEBUGINFO   += /Od /Z7 /FS
QMAKE_LFLAGS_RELEASE                    += /DEBUG
win32-msvc*: QMAKE_CXXFLAGS += /openmp /bigobj

DEFINES += QT_DEPRECATED_WARNINGS
# --- required to build FLANN 1.9.1 under Qt 6.10's mandatory /permissive- ---
DEFINES += _HAS_AUTO_PTR_ETC=1
DEFINES += pop_t=size_t

# ---------------- VTK 9.5.2 ----------------
VTK_INSTALL = D:/Aswin/TKA/lib/VTK-9.5.2/Release
VTK_VER = 9.5

INCLUDEPATH  += $$VTK_INSTALL/include/vtk-$$VTK_VER
DEPENDPATH   += $$VTK_INSTALL/include/vtk-$$VTK_VER
QMAKE_LIBDIR += $$VTK_INSTALL/lib

LIBS += \
    -lvtkCommonCore-$$VTK_VER \
    -lvtkCommonColor-$$VTK_VER \
    -lvtkCommonDataModel-$$VTK_VER \
    -lvtkCommonExecutionModel-$$VTK_VER \
    -lvtkCommonMath-$$VTK_VER \
    -lvtkCommonTransforms-$$VTK_VER \
    -lvtkCommonMisc-$$VTK_VER \
    -lvtkCommonSystem-$$VTK_VER \
    -lvtkRenderingCore-$$VTK_VER \
    -lvtkRenderingImage-$$VTK_VER \
    -lvtkRenderingAnnotation-$$VTK_VER \
    -lvtkRenderingOpenGL2-$$VTK_VER \
    -lvtkRenderingFreeType-$$VTK_VER \
    -lvtkRenderingUI-$$VTK_VER \
    -lvtkRenderingVolume-$$VTK_VER \
    -lvtkRenderingVolumeOpenGL2-$$VTK_VER \
    -lvtkInteractionStyle-$$VTK_VER \
    -lvtkInteractionImage-$$VTK_VER \
    -lvtkInteractionWidgets-$$VTK_VER \
    -lvtkGUISupportQt-$$VTK_VER \
    -lvtkFiltersCore-$$VTK_VER \
    -lvtkFiltersSources-$$VTK_VER \
    -lvtkFiltersGeneral-$$VTK_VER \
    -lvtkFiltersModeling-$$VTK_VER \
    -lvtkFiltersExtraction-$$VTK_VER \
    -lvtkFiltersGeometry-$$VTK_VER \
    -lvtkIOImage-$$VTK_VER \
    -lvtkIOCore-$$VTK_VER \
    -lvtkIOGeometry-$$VTK_VER \
    -lvtkIOLegacy-$$VTK_VER \
    -lvtkIOPLY-$$VTK_VER \
    -lvtkImagingCore-$$VTK_VER \
    -lvtkImagingGeneral-$$VTK_VER \
    -lvtkImagingColor-$$VTK_VER \
    -lvtkImagingHybrid-$$VTK_VER \
    -lvtksys-$$VTK_VER \
    -ladvapi32

# ---------------- vtkDICOM (already built against VTK 9.5) ----------------
VTKDICOM_INSTALL = D:/Aswin/TKA/lib/VTKDicom-9.5.2/Release

INCLUDEPATH  += $$VTKDICOM_INSTALL/include/vtk-$$VTK_VER
QMAKE_LIBDIR += $$VTKDICOM_INSTALL/lib

LIBS += -lvtkDICOM-$$VTK_VER

# ---------------- PCL 1.11.1 ----------------
PCL_INSTALL = D:/Aswin/ImageRegistration-main/PCL 1.11.1

INCLUDEPATH += "$$PCL_INSTALL/include/pcl-1.11"
INCLUDEPATH += "$$PCL_INSTALL/3rdParty/Boost/include/boost-1_74"
INCLUDEPATH += "$$PCL_INSTALL/3rdParty/Eigen/eigen3"
INCLUDEPATH += "$$PCL_INSTALL/3rdParty/FLANN/include"

QMAKE_LIBDIR += "$$PCL_INSTALL/lib"
QMAKE_LIBDIR += "$$PCL_INSTALL/3rdParty/Boost/lib"
QMAKE_LIBDIR += "$$PCL_INSTALL/3rdParty/FLANN/lib"

LIBS += \
    -lpcl_common \
    -lpcl_kdtree \
    -lpcl_search \
    -lpcl_features \
    -lpcl_filters \
    -lpcl_registration \
    -lpcl_io \
    -lpcl_surface \
    -lpcl_segmentation \
    -lflann_cpp_s

# ---------------- TEASER++ ----------------
TEASER_ROOT = D:/Aswin/ImageRegistration-main/TEASER-plusplus

INCLUDEPATH += $$TEASER_ROOT/install/include

QMAKE_LIBDIR += $$TEASER_ROOT/build/teaser/Release
QMAKE_LIBDIR += $$TEASER_ROOT/build/_deps/pmc-build/Release

LIBS += \
    -lteaser_registration \
    -lteaser_features \
    -lteaser_io \
    -lpmc
