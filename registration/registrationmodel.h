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

    // What the Stage 3 crop found, so the caller can say why a registration is
    // suspect instead of quietly registering against gingiva.
    struct CrownCropReport {
        std::string method;          // which crop actually ran
        std::string summary;         // one line: what it found
        int basins = 0;              // legacy: candidate regions above the gum
        int crowns = 0;              // legacy: of those, accepted as teeth
        double footprintMm2 = 0.0;   // legacy: occlusal area of those crowns
        double crownAreaMm2 = 0.0;   // classical: crown surface area
        int cuspTips = 0;            // classical/off: tips on the occlusal plane
        int inputPoints = 0;
        int keptPoints = 0;
        bool plausible = false;      // passed the sanity gates
        bool fellBack = false;       // classical failed; legacy ran instead
    };

    // Stage 3 on its own: the STL crown crop and its trim to the crown tops.
    // It reads only the STL and settings.crownCrop / settings.crowns, so the
    // engine runs it on its own thread while the AI runs on the scan.
    struct PreparedSource {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
        double occlusalUp[3] = {0.0, 0.0, 0.0};  // the STL's own, 0 if not levelled
        CrownCropReport report;
    };
    PreparedSource prepareSource(vtkSmartPointer<vtkPolyData> sourceStl,
                                 const ImageRegistration::RegistrationSettings& settings);

    // `prepared`: Stage 3 already done by prepareSource (same settings);
    // nullptr runs it here.
    ImageRegistration::RegistrationResult computeTransform(
        vtkSmartPointer<vtkPolyData> sourceStl,
        vtkSmartPointer<vtkPolyData> targetTeeth,
        vtkSmartPointer<vtkPolyData> targetEntireJaw,
        bool teethFromLabels,
        const ImageRegistration::RegistrationSettings& settings,
        const PreparedSource* prepared = nullptr);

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

    // Stage 3. Dispatches on params.method: Classical (StlCrownSegmenter, with
    // the legacy crop as its fallback), Legacy, or Off (the STL as loaded; only
    // its occlusal axis is estimated).
    vtkSmartPointer<vtkPolyData> cropStlInVtk(
        vtkSmartPointer<vtkPolyData> inputMesh,
        const ImageRegistration::RegistrationSettings::CrownCrop& params,
        double occlusalUpWorldOut[3] = nullptr,
        CrownCropReport* report = nullptr);

    // The previous Stage 3: PCA levelling, a boundary-edge polarity check and
    // the height-field crown band (selectCrownBand). Kept for A/B comparison
    // and as the fallback when the classical crop cannot level a scan.
    vtkSmartPointer<vtkPolyData> cropStlLegacy(
        vtkSmartPointer<vtkPolyData> inputMesh,
        const ImageRegistration::RegistrationSettings::CrownCrop& params,
        double occlusalUpWorldOut[3], CrownCropReport* report);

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

    // Normals for the TEASER feature stage.
    //
    // The orientation rule is the whole point of this function.
    // teaser::FPFHEstimation leaves pcl::NormalEstimation at its default
    // viewpoint, which is the ORIGIN OF WHATEVER FRAME THE CLOUD ARRIVED IN,
    // and every normal is flipped to face it. The STL arrives in the scanner
    // frame, whose origin sits 11.6 mm from the crown band's centroid and
    // inside its bounding box, so it gets an inward radial flip; the CBCT
    // arrives in the DICOM frame, whose origin is 74.4 mm away and outside the
    // box on every axis, so it gets a near-uniform flip toward one corner.
    // Two unrelated rules. FPFH is not invariant to the sign of a normal - the
    // Darboux angles alpha and theta both flip with it - so wherever the two
    // rules disagree, and that is roughly half the surface, the descriptors for
    // a matching pair of patches are systematically different rather than
    // merely noisy, and the nearest neighbour in feature space is arbitrary.
    //
    // Here both clouds are oriented by the same anatomical rule instead:
    // n . occlusalUp >= 0. That is not the true outward normal - it inverts the
    // sub-equatorial part of every crown - but FPFH does not need outward, it
    // needs the SAME field on both sides, and this rule is a function of the
    // geometry alone, so it lands in the same anatomical place on both.
    //
    // Deliberately NOT estimateNormals(): that one calls
    // removeNaNFromPointCloud, which DELETES points. The feature cloud handed
    // to teaser::Matcher has to be indexed identically to the point cloud
    // handed to it, and a silent de-alignment there matches the wrong points.
    pcl::PointCloud<pcl::PointNormal>::Ptr orientedNormalsForFPFH(
        pcl::PointCloud<pcl::PointXYZ>::Ptr inputCloud, float searchRadius,
        const Eigen::Vector3f& occlusalUp);

    // Precision KD-Tree Spatial Extraction
    pcl::PointCloud<pcl::PointXYZ>::Ptr extractByProximityMask(
        pcl::PointCloud<pcl::PointXYZ>::Ptr maskCloud,
        pcl::PointCloud<pcl::PointXYZ>::Ptr targetSolidCloud,
        float searchRadius);
    // The two occlusal-up vectors are an INPUT to the feature stage now, not
    // only the sanity check on the answer they used to be - see
    // orientedNormalsForFPFH. Pass them in the clouds' own world frames; a zero
    // vector on either side means "unknown", and the legacy frame-origin
    // orientation is used instead.
    vtkSmartPointer<vtkMatrix4x4> performTEASER(
        pcl::PointCloud<pcl::PointXYZ>::Ptr sourceCloud,
        pcl::PointCloud<pcl::PointXYZ>::Ptr targetCloud,
        double normalSearchRadius, double fpfhSearchRadius, double noiseBound,
        const Eigen::Vector3f& sourceOcclusalUp,
        const Eigen::Vector3f& targetOcclusalUp);

    vtkSmartPointer<vtkMatrix4x4> performRANSAC(
        pcl::PointCloud<pcl::PointNormal>::Ptr sourceNormals,
        pcl::PointCloud<pcl::PointNormal>::Ptr targetNormals,
        pcl::PointCloud<pcl::FPFHSignature33>::Ptr sourceFeatures,
        pcl::PointCloud<pcl::FPFHSignature33>::Ptr targetFeatures,
        float maxCorrespondenceDistance);

    // fast: the same ICP with the KD-trees built once and parallel searches
    // (RegistrationSettings::fastFinalIcp); false: PCL's loop.
    vtkSmartPointer<vtkMatrix4x4> performICPWithNormals(
        pcl::PointCloud<pcl::PointNormal>::Ptr coarseSourceNormals,
        pcl::PointCloud<pcl::PointNormal>::Ptr coarseTargetNormals,
        pcl::PointCloud<pcl::PointNormal>::Ptr fineSourceNormals,
        pcl::PointCloud<pcl::PointNormal>::Ptr fineTargetNormals,
        vtkSmartPointer<vtkMatrix4x4> ransacTransform, bool fast = false);

   signals:
};
