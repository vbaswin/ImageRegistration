#pragma once
#include <pcl/features/fpfh_omp.h>
#include <pcl/io/vtk_lib_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <vtkCellData.h>
#include <vtkClipPolyData.h>
#include <vtkFloatArray.h>
#include <vtkMath.h>
#include <vtkMatrix4x4.h>
#include <vtkPlane.h>
#include <vtkPolyData.h>
#include <vtkPolyDataNormals.h>
#include <vtkSmartPointer.h>
#include <vtkTransform.h>
#include <vtkTransformPolyDataFilter.h>
#include <vtkTriangle.h>
#include <vtkTriangleFilter.h>

#include <Eigen/Dense>
#include <QDebug>
#include <QObject>
#include <QString>

#include "registration/RegistrationTypes.h"

class RegistrationModel : public QObject {
    Q_OBJECT
public:
    explicit RegistrationModel(QObject *parent = nullptr);

    ImageRegistration::RegistrationResult computeTransform(
        vtkSmartPointer<vtkPolyData> sourceStl,
        vtkSmartPointer<vtkPolyData> targetTeeth,
        vtkSmartPointer<vtkPolyData> targetEntireJaw,
        bool teethFromLabels,
        const ImageRegistration::RegistrationSettings& settings);

    void saveDiagnosticCrop(vtkSmartPointer<vtkPolyData> inputStl,
                            const QString& outputPath);
    void saveDiagnosticPointCloud(const std::string& filename,
                                  const pcl::PointCloud<pcl::PointXYZ>& cloud);
    void configureDiagnostics(bool enabled, const QString& outputDirectory);

    // Runs a short ICP from `guess` and returns its fitness, so competing
    // coarse poses can be compared on the same metric before Stage 5 trims
    // anything away.
    float scoreCoarseCandidate(pcl::PointCloud<pcl::PointXYZ>::Ptr source,
                               pcl::PointCloud<pcl::PointXYZ>::Ptr target,
                               const Eigen::Matrix4f& guess,
                               Eigen::Matrix4f& refined);
   private:
    bool m_enableDiagnostics = false;
    QString m_diagnosticsDirectory;

    QString buildDiagnosticPath(const QString& fileName) const;

    // What the Stage 3 crop found, so the caller can say why a registration is
    // suspect instead of quietly registering against gingiva.
    struct CrownCropReport {
        int basins = 0;              // candidate regions above the gum surface
        int crowns = 0;              // of those, accepted as teeth
        double footprintMm2 = 0.0;   // occlusal area of the accepted crowns
        int inputPoints = 0;
        int keptPoints = 0;
        bool plausible = false;      // passed the sanity gates
    };

    vtkSmartPointer<vtkPolyData> cropStlInVtk(
        vtkSmartPointer<vtkPolyData> inputMesh,
        const ImageRegistration::RegistrationSettings::CrownCrop& params,
        double occlusalUpWorldOut[3] = nullptr,
        CrownCropReport* report = nullptr);

    // Stage 3 (options C + D). Estimates the gum surface as a morphological
    // opening of the occlusal height field, takes the crowns to be what stands
    // above it, splits those into one basin per tooth so each can be judged on
    // its own relief and footprint, and then cuts every column AT the gum
    // rather than a fixed depth below a cusp.
    //
    // The monotone descent survives from the previous design and is still the
    // reason the crop cannot wander onto the palate: from an accepted crown a
    // cell is reachable only downhill, and the walk stops at the gum surface.
    // What changed is where it starts (validated crown basins, not every local
    // maximum of the height field) and where it stops (the local gum, not
    // `seedHeight - 10 mm`).
    vtkSmartPointer<vtkPolyData> selectCrownBand(
        vtkPolyData* leveledMesh,
        const ImageRegistration::RegistrationSettings::CrownCrop& params,
        CrownCropReport* report);

    // Stage 5. Once both clouds share a frame, keep only the points that have a
    // partner in the other cloud - the honest overlap, with no estimate.
    void mutualSupportFilter(pcl::PointCloud<pcl::PointXYZ>::Ptr sourceCloud,
                             pcl::PointCloud<pcl::PointXYZ>::Ptr targetCloud,
                             vtkMatrix4x4* coarseTransform, float radius,
                             pcl::PointCloud<pcl::PointXYZ>::Ptr& sourceOut,
                             pcl::PointCloud<pcl::PointXYZ>::Ptr& targetOut);

    pcl::PointCloud<pcl::PointXYZ>::Ptr applyMorphologicalClosing(
        pcl::PointCloud<pcl::PointXYZ>::Ptr inputCloud, float closingRadius,
        float voxelResolution);

    pcl::PointCloud<pcl::PointXYZ>::Ptr convertVtkToPcl(
        vtkSmartPointer<vtkPolyData> polyData);
    pcl::PointCloud<pcl::PointXYZ>::Ptr downsampleCloud(
        pcl::PointCloud<pcl::PointXYZ>::Ptr inputCloud, float leafSize);
    pcl::PointCloud<pcl::PointNormal>::Ptr estimateNormals(
        pcl::PointCloud<pcl::PointXYZ>::Ptr inputCloud, float searchRadius);

    pcl::PointCloud<pcl::FPFHSignature33>::Ptr computeFPFH(
        pcl::PointCloud<pcl::PointNormal>::Ptr cloudWithNormals, float featureRadius);

    // Precision KD-Tree Spatial Extraction
    pcl::PointCloud<pcl::PointXYZ>::Ptr extractByProximityMask(
        pcl::PointCloud<pcl::PointXYZ>::Ptr maskCloud,
        pcl::PointCloud<pcl::PointXYZ>::Ptr targetSolidCloud,
        float searchRadius);
    vtkSmartPointer<vtkMatrix4x4> performTEASER(
        pcl::PointCloud<pcl::PointXYZ>::Ptr sourceCloud,
        pcl::PointCloud<pcl::PointXYZ>::Ptr targetCloud,
        double normalSearchRadius, double fpfhSearchRadius, double noiseBound);

    vtkSmartPointer<vtkMatrix4x4> performRANSAC(
        pcl::PointCloud<pcl::PointNormal>::Ptr sourceNormals,
        pcl::PointCloud<pcl::PointNormal>::Ptr targetNormals,
        pcl::PointCloud<pcl::FPFHSignature33>::Ptr sourceFeatures,
        pcl::PointCloud<pcl::FPFHSignature33>::Ptr targetFeatures,
        float maxCorrespondenceDistance);

    vtkSmartPointer<vtkMatrix4x4> performICPWithNormals(
        pcl::PointCloud<pcl::PointNormal>::Ptr coarseSourceNormals,
        pcl::PointCloud<pcl::PointNormal>::Ptr coarseTargetNormals,
        pcl::PointCloud<pcl::PointNormal>::Ptr fineSourceNormals,
        pcl::PointCloud<pcl::PointNormal>::Ptr fineTargetNormals,
        vtkSmartPointer<vtkMatrix4x4> ransacTransform);

   signals:
};
