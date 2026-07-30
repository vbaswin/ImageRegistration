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

    vtkSmartPointer<vtkPolyData> cropStlInVtk(
        vtkSmartPointer<vtkPolyData> inputMesh, float extractionThickness,
        double occlusalUpWorldOut[3] = nullptr);

    // Stage 3. Keeps, for every ~2 mm occlusal cell, everything within
    // `descentBudget` of that cell's OWN top - so no arch sector is starved by
    // a single flat plane hung off one outlier vertex. Reachability is by
    // monotone descent from per-tooth local maxima, which cannot arrive at the
    // palate: getting there means descending past the gingival margin and then
    // ascending the palatal slope.
    vtkSmartPointer<vtkPolyData> selectByMonotoneDescent(
        vtkPolyData* leveledMesh, float descentBudget, float cellSize);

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
