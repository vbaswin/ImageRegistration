QT += core gui widgets opengl openglwidgets concurrent

CONFIG += c++17
CONFIG += release force_debug_info

# Optimised (/O2) like VTPS, so the timings here are the real ones (user
# decision 2026-11-27; it was /Od before). With /fp:precise the results are
# the same as /Od, only faster. Debug info stays (/Z7).
QMAKE_CFLAGS_RELEASE_WITH_DEBUGINFO     -= -O1 /O1 -Od /Od -Zi /Zi
QMAKE_CXXFLAGS_RELEASE_WITH_DEBUGINFO   -= -O1 /O1 -Od /Od -Zi /Zi
QMAKE_CFLAGS_RELEASE_WITH_DEBUGINFO     += /O2 /Z7 /FS
QMAKE_CXXFLAGS_RELEASE_WITH_DEBUGINFO   += /O2 /Z7 /FS
QMAKE_LFLAGS_RELEASE                    += /DEBUG
win32-msvc*: QMAKE_CXXFLAGS += /openmp /bigobj /fp:precise

DEFINES += QT_DEPRECATED_WARNINGS
# --- required to build FLANN 1.9.1 under Qt 6.10's mandatory /permissive- ---
DEFINES += _HAS_AUTO_PTR_ETC=1
DEFINES += pop_t=size_t

# ---------------- VTK 9.5.2 ----------------
VTK_INSTALL = C:/Aswin/TKA/lib/VTK-9.5.2/Release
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
VTKDICOM_INSTALL = C:/Aswin/TKA/lib/VTKDicom-9.5.2/Release

INCLUDEPATH  += $$VTKDICOM_INSTALL/include/vtk-$$VTK_VER
QMAKE_LIBDIR += $$VTKDICOM_INSTALL/lib

LIBS += -lvtkDICOM-$$VTK_VER

# ---------------- PCL 1.11.1 (FPFH, ICP; with its Boost, Eigen, FLANN) ----------------
# At run time the PCL, TEASER++ and VTK 8.2 (used by PCL) DLL folders must be
# on PATH; Qt Creator's run environment adds them.
PCL_INSTALL = C:/Aswin/ImageRegistration-main/PCL 1.11.1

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

# ---------------- TEASER++ (rough alignment) ----------------
TEASER_ROOT = C:/Aswin/ImageRegistration-main/TEASER-plusplus

INCLUDEPATH += $$TEASER_ROOT/install/include

QMAKE_LIBDIR += $$TEASER_ROOT/build/teaser/Release
QMAKE_LIBDIR += $$TEASER_ROOT/build/_deps/pmc-build/Release

LIBS += \
    -lteaser_registration \
    -lteaser_features \
    -lteaser_io \
    -lpmc

# ---------------- ONNX Runtime 1.24.4, DirectML build ----------------
# Unpacked by tools/dentalseg/setup_runtime.ps1 from the NuGet packages
# Microsoft.ML.OnnxRuntime.DirectML 1.24.4 and Microsoft.AI.DirectML 1.15.4.
ORT_ROOT = $$PWD/third_party/onnxruntime-dml
DML_ROOT = $$PWD/third_party/directml
ORT_BIN  = $$ORT_ROOT/runtimes/win-x64/native
DML_BIN  = $$DML_ROOT/bin/x64-win

INCLUDEPATH  += $$ORT_ROOT/build/native/include
QMAKE_LIBDIR += $$ORT_BIN
# onnxruntime.dll is loaded by full path at run time (registration/dentalsegmenter.cpp);
# delay-loading keeps the app starting even when it is missing.
LIBS += -lonnxruntime -ldelayimp -ldxgi -lbcrypt -lversion
QMAKE_LFLAGS += /DELAYLOAD:onnxruntime.dll

# Runtime files next to the exe after every link: the two ONNX Runtime DLLs,
# DirectML.dll and the model folder (models/dentalseg, made by
# tools/dentalseg/export_onnx.py).
win32 {
    exists($$ORT_BIN/onnxruntime.dll) {
        QMAKE_POST_LINK += $$quote(cmd /c copy /Y \"$$shell_path($$ORT_BIN/onnxruntime.dll)\" \"$(DESTDIR)\"$$escape_expand(\\n\\t))
    }
    exists($$ORT_BIN/onnxruntime_providers_shared.dll) {
        QMAKE_POST_LINK += $$quote(cmd /c copy /Y \"$$shell_path($$ORT_BIN/onnxruntime_providers_shared.dll)\" \"$(DESTDIR)\"$$escape_expand(\\n\\t))
    }
    exists($$DML_BIN/DirectML.dll) {
        QMAKE_POST_LINK += $$quote(cmd /c copy /Y \"$$shell_path($$DML_BIN/DirectML.dll)\" \"$(DESTDIR)\"$$escape_expand(\\n\\t))
    }
    exists($$PWD/models/dentalseg/model.json) {
        QMAKE_POST_LINK += $$quote(cmd /c xcopy /E /I /Y /Q \"$$shell_path($$PWD/models/dentalseg)\" \"$(DESTDIR)dentalseg\"$$escape_expand(\\n\\t))
    }
}
