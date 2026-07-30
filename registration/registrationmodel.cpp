// #include <cmath>
// #include <unordered_map>
// #include <utility>
#include "registrationmodel.h"

#include <pcl/common/common.h>
#include <pcl/common/io.h>
#include <pcl/common/pca.h>
#include <pcl/common/transforms.h>
#include <pcl/features/don.h>
#include <pcl/features/fpfh_omp.h>
#include <pcl/features/normal_3d_omp.h>  // omp uses multi-threading
#include <pcl/features/normal_3d_omp.h>
#include <pcl/filters/conditional_removal.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/ply_io.h>
#include <pcl/registration/ia_ransac.h>
#include <pcl/registration/icp.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/surface/mls.h>
#include <pcl/registration/correspondence_rejection_trimmed.h>
#include <teaser/fpfh.h>
#include <teaser/matcher.h>
#include <teaser/registration.h>
#include <vtkFeatureEdges.h>
#include <vtkPolyDataConnectivityFilter.h>

#include <QCoreApplication>
#include <QDir>
#include <QElapsedTimer>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <pcl/filters/impl/extract_indices.hpp>
#include <queue>
#include <unordered_set>
#include <limits>
#include <vector>
#include <vtkIdList.h>
#include <vtkPoints.h>
#include <vtkCellArray.h>
#include <vtkIdList.h>
#include <vtkNew.h>
#include <vtkPoints.h>

RegistrationModel::RegistrationModel(QObject *parent)
    : QObject{parent}
{}

void RegistrationModel::configureDiagnostics(bool enabled,
                                             const QString& outputDirectory) {
    m_enableDiagnostics = enabled;
    m_diagnosticsDirectory = outputDirectory;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr RegistrationModel::convertVtkToPcl(
    vtkSmartPointer<vtkPolyData> polyData)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr pclCloud(new pcl::PointCloud<pcl::PointXYZ>());

    if (polyData == nullptr || polyData->GetNumberOfPoints() == 0) {
        qDebug() << "PolyData is null";
        return pclCloud;
    }

    pcl::io::vtkPolyDataToPointCloud(polyData, *pclCloud);
    return pclCloud;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr RegistrationModel::downsampleCloud(
    pcl::PointCloud<pcl::PointXYZ>::Ptr inputCloud, float leafSize) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled(
        new pcl::PointCloud<pcl::PointXYZ>());
    pcl::VoxelGrid<pcl::PointXYZ> voxGrid;

    voxGrid.setLeafSize(leafSize, leafSize, leafSize);
    voxGrid.setInputCloud(inputCloud);
    voxGrid.filter(*downsampled);

    return downsampled;
}

pcl::PointCloud<pcl::PointNormal>::Ptr RegistrationModel::estimateNormals(
    pcl::PointCloud<pcl::PointXYZ>::Ptr inputCloud, float searchRadius)
{
    pcl::PointCloud<pcl::PointNormal>::Ptr normalCloud(new pcl::PointCloud<pcl::PointNormal>());

    pcl::NormalEstimationOMP<pcl::PointXYZ, pcl::PointNormal> normalEst;
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());

    normalEst.setSearchMethod(tree);
    normalEst.setInputCloud(inputCloud);
    normalEst.setRadiusSearch(searchRadius);
    normalEst.compute(*normalCloud);

    //fpfh requires points and normals mapped together
    pcl::copyPointCloud(*inputCloud, *normalCloud);

    std::vector<int> dummyIndices;
    pcl::removeNaNFromPointCloud(*normalCloud, *normalCloud, dummyIndices);
    pcl::removeNaNNormalsFromPointCloud(*normalCloud, *normalCloud, dummyIndices);

    return normalCloud;
}
pcl::PointCloud<pcl::FPFHSignature33>::Ptr RegistrationModel::computeFPFH(
    pcl::PointCloud<pcl::PointNormal>::Ptr cloudWithNormals, float featureRadius)
{
    pcl::PointCloud<pcl::FPFHSignature33>::Ptr fpfhFeatures(
        new pcl::PointCloud<pcl::FPFHSignature33>());

    pcl::FPFHEstimationOMP<pcl::PointNormal, pcl::PointNormal, pcl::FPFHSignature33> fpfh;
    pcl::search::KdTree<pcl::PointNormal>::Ptr kdTree(new pcl::search::KdTree<pcl::PointNormal>());

    fpfh.setSearchMethod(kdTree);
    fpfh.setInputCloud(cloudWithNormals);
    fpfh.setInputNormals(cloudWithNormals);
    fpfh.setRadiusSearch(featureRadius);
    fpfh.compute(*fpfhFeatures);

    return fpfhFeatures;
}

vtkSmartPointer<vtkMatrix4x4> RegistrationModel::performRANSAC(
    pcl::PointCloud<pcl::PointNormal>::Ptr sourceNormals,
    pcl::PointCloud<pcl::PointNormal>::Ptr targetNormals,
    pcl::PointCloud<pcl::FPFHSignature33>::Ptr sourceFeatures,
    pcl::PointCloud<pcl::FPFHSignature33>::Ptr targetFeatures,
    float maxCorrespondenceDistance) {
    pcl::SampleConsensusInitialAlignment<pcl::PointNormal, pcl::PointNormal, pcl::FPFHSignature33>
        sac_ia;

    sac_ia.setInputSource(sourceNormals);
    sac_ia.setSourceFeatures(sourceFeatures);
    sac_ia.setInputTarget(targetNormals);
    sac_ia.setTargetFeatures(targetFeatures);
    sac_ia.setMaximumIterations(1000);
    sac_ia.setMaxCorrespondenceDistance(maxCorrespondenceDistance);

    pcl::PointCloud<pcl::PointNormal> alignedSource;
    sac_ia.align(alignedSource);

    // extract transformation matrix
    Eigen::Matrix4f initialTransform = sac_ia.getFinalTransformation();

    // convert eigen strictly back to vtk
    vtkSmartPointer<vtkMatrix4x4> vtkTrans = vtkSmartPointer<vtkMatrix4x4>::New();
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            vtkTrans->SetElement(i, j, initialTransform(i, j));
        }
    }

    return vtkTrans;
}

static teaser::PointCloud convertPclToTeaserCloud(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) {
    teaser::PointCloud teaserCloud;
    if (!cloud) return teaserCloud;

    teaserCloud.reserve(cloud->size());

    for (const auto& point : cloud->points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            !std::isfinite(point.z)) {
            continue;
        }

        teaserCloud.push_back({point.x, point.y, point.z});
    }

    return teaserCloud;
}

vtkSmartPointer<vtkMatrix4x4> RegistrationModel::performTEASER(
    pcl::PointCloud<pcl::PointXYZ>::Ptr sourceCloud,
    pcl::PointCloud<pcl::PointXYZ>::Ptr targetCloud, double normalSearchRadius,
    double fpfhSearchRadius, double noiseBound) {
    vtkSmartPointer<vtkMatrix4x4> vtkTrans =
        vtkSmartPointer<vtkMatrix4x4>::New();
    vtkTrans->Identity();

    if (!sourceCloud || !targetCloud || sourceCloud->empty() ||
        targetCloud->empty()) {
        qWarning() << "TEASER input cloud empty.";
        return vtkTrans;
    }

    teaser::PointCloud teaserSource = convertPclToTeaserCloud(sourceCloud);
    teaser::PointCloud teaserTarget = convertPclToTeaserCloud(targetCloud);

    if (teaserSource.empty() || teaserTarget.empty()) {
        qWarning() << "TEASER converted cloud empty.";
        return vtkTrans;
    }

    QElapsedTimer teaserTimer;
    teaserTimer.start();

    teaser::FPFHEstimation fpfh;
    auto sourceFeatures = fpfh.computeFPFHFeatures(
        teaserSource, normalSearchRadius, fpfhSearchRadius);
    auto targetFeatures = fpfh.computeFPFHFeatures(
        teaserTarget, normalSearchRadius, fpfhSearchRadius);

    qDebug() << "TEASER FPFH time:" << teaserTimer.restart() << "ms";

    teaser::Matcher matcher;
    std::vector<std::pair<int, int>> correspondences =
        matcher.calculateCorrespondences(
            teaserSource, teaserTarget, *sourceFeatures, *targetFeatures,
            true,   // use absolute millimeter scale
            true,   // cross-check matches
            true,  // tuple test off for first A/B test
            0.95f);

    qDebug() << "TEASER correspondences:"
             << static_cast<int>(correspondences.size());

    if (correspondences.size() < 6) {
        qWarning() << "Too few TEASER correspondences.";
        return vtkTrans;
    }

    teaser::RobustRegistrationSolver::Params params;
    params.noise_bound = noiseBound;
    params.cbar2 = 1.0;
    params.estimate_scaling = false;
    params.rotation_estimation_algorithm = teaser::RobustRegistrationSolver::
        ROTATION_ESTIMATION_ALGORITHM::GNC_TLS;
    params.rotation_gnc_factor = 1.4;
    params.rotation_max_iterations = 100;
    params.rotation_cost_threshold = 0.005;

    // Heuristic clique is much faster than exact clique for this first test.
    params.inlier_selection_mode =
        teaser::RobustRegistrationSolver::INLIER_SELECTION_MODE::PMC_HEU;
    params.max_clique_time_limit = 2.0;
    params.max_clique_num_threads = 4;

    teaser::RobustRegistrationSolver solver(params);
    teaser::RegistrationSolution solution =
        solver.solve(teaserSource, teaserTarget, correspondences);

    qDebug() << "TEASER solve time:" << teaserTimer.restart() << "ms";
    qDebug() << "TEASER translation inliers:"
             << static_cast<int>(solver.getTranslationInliers().size());

    if (!solution.valid) {
        qWarning() << "TEASER solution invalid.";
        return vtkTrans;
    }

    Eigen::Matrix4d eigenTransform = Eigen::Matrix4d::Identity();
    eigenTransform.block<3, 3>(0, 0) = solution.rotation;
    eigenTransform.block<3, 1>(0, 3) = solution.translation;

    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            vtkTrans->SetElement(i, j, eigenTransform(i, j));
        }
    }

    qDebug() << "TEASER translation:" << solution.translation.x()
             << solution.translation.y() << solution.translation.z();

    return vtkTrans;
}

// Custom Hash to allow 2D grid mapping natively in C++ standard library
struct GridHash
{
    template<class T1, class T2>
    std::size_t operator()(const std::pair<T1, T2> &p) const
    {
        auto h1 = std::hash<T1>{}(p.first);
        auto h2 = std::hash<T2>{}(p.second);
        return h1 ^ (h2 << 1);
    }
};

pcl::PointCloud<pcl::PointXYZ>::Ptr
RegistrationModel::applyMorphologicalClosing(
    pcl::PointCloud<pcl::PointXYZ>::Ptr inputCloud, float closingRadius,
    float voxelResolution) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr outputCloud(
        new pcl::PointCloud<pcl::PointXYZ>());
    if (!inputCloud || inputCloud->empty()) return outputCloud;

    Eigen::Vector4f minPt, maxPt;
    pcl::getMinMax3D(*inputCloud, minPt, maxPt);

    int pad = static_cast<int>(std::ceil(closingRadius / voxelResolution)) + 2;
    int w = static_cast<int>((maxPt.x() - minPt.x()) / voxelResolution) +
            (2 * pad) + 1;
    int h = static_cast<int>((maxPt.y() - minPt.y()) / voxelResolution) +
            (2 * pad) + 1;
    int d = static_cast<int>((maxPt.z() - minPt.z()) / voxelResolution) +
            (2 * pad) + 1;

    if (static_cast<size_t>(w) * h * d > 100000000) {
        qWarning() << "Voxel Grid resolution too tight! Aborting morphological "
                      "operations.";
        return inputCloud;
    }

    // [MSVC COMPILER FIX]: Using strictly prefixed constexpr memory instead of
    // unscoped enums
    const uint8_t VOX_EMPTY = 0;
    const uint8_t VOX_OCCUPIED = 1;
    const uint8_t VOX_DILATED = 2;
    const uint8_t VOX_EXTERIOR = 3;

    std::vector<uint8_t> grid(w * h * d, VOX_EMPTY);

    auto idx = [&](int x, int y, int z) -> size_t {
        return static_cast<size_t>(z * w * h + y * w + x);
    };

    auto posToGrid = [&](const pcl::PointXYZ& pt) -> Eigen::Vector3i {
        return Eigen::Vector3i(
            static_cast<int>((pt.x - minPt.x()) / voxelResolution) + pad,
            static_cast<int>((pt.y - minPt.y()) / voxelResolution) + pad,
            static_cast<int>((pt.z - minPt.z()) / voxelResolution) + pad);
    };

    std::vector<Eigen::Vector3i> occupiedList;
    occupiedList.reserve(inputCloud->points.size());
    for (const auto& pt : inputCloud->points) {
        auto v = posToGrid(pt);
        grid[idx(v.x(), v.y(), v.z())] = VOX_OCCUPIED;
        occupiedList.push_back(v);
    }

    // STEP 1: DILATION
    int radiusVoxel =
        static_cast<int>(std::ceil(closingRadius / voxelResolution));

    int numOccupied = occupiedList.size();

#pragma omp parallel for
    for (int i = 0; i < numOccupied; ++i) {
        const auto& v = occupiedList[i];
        for (int dx = -radiusVoxel; dx <= radiusVoxel; ++dx) {
            for (int dy = -radiusVoxel; dy <= radiusVoxel; ++dy) {
                for (int dz = -radiusVoxel; dz <= radiusVoxel; ++dz) {
                    if (dx * dx + dy * dy + dz * dz <=
                        radiusVoxel * radiusVoxel) {
                        int nx = v.x() + dx, ny = v.y() + dy, nz = v.z() + dz;
                        if (nx >= 0 && nx < w && ny >= 0 && ny < h && nz >= 0 &&
                            nz < d) {
                            if (grid[idx(nx, ny, nz)] == VOX_EMPTY) {
                                grid[idx(nx, ny, nz)] = VOX_DILATED;
                            }
                        }
                    }
                }
            }
        }
    }

    // STEP 2: FLOOD FILL
    std::queue<Eigen::Vector3i> q;
    q.push(Eigen::Vector3i(0, 0, 0));
    grid[idx(0, 0, 0)] = VOX_EXTERIOR;

    int dirs[6][3] = {{1, 0, 0},  {-1, 0, 0}, {0, 1, 0},
                      {0, -1, 0}, {0, 0, 1},  {0, 0, -1}};
    while (!q.empty()) {
        auto curr = q.front();
        q.pop();

        for (auto dir : dirs) {
            int nx = curr.x() + dir[0];
            int ny = curr.y() + dir[1];
            int nz = curr.z() + dir[2];

            if (nx >= 0 && nx < w && ny >= 0 && ny < h && nz >= 0 && nz < d) {
                if (grid[idx(nx, ny, nz)] == VOX_EMPTY) {
                    grid[idx(nx, ny, nz)] = VOX_EXTERIOR;
                    q.push(Eigen::Vector3i(nx, ny, nz));
                }
            }
        }
    }

    // STEP 3: STRICT SPHERICAL EXTRACTION
    int searchRadius = radiusVoxel + 1;
    for (size_t i = 0; i < inputCloud->points.size(); ++i) {
        auto v = occupiedList[i];
        bool touchesExterior = false;

        for (int dx = -searchRadius; dx <= searchRadius && !touchesExterior;
             ++dx) {
            for (int dy = -searchRadius; dy <= searchRadius && !touchesExterior;
                 ++dy) {
                for (int dz = -searchRadius;
                     dz <= searchRadius && !touchesExterior; ++dz) {
                    // Precision Sphere Math applied here
                    if (dx * dx + dy * dy + dz * dz <=
                        searchRadius * searchRadius) {
                        int nx = v.x() + dx, ny = v.y() + dy, nz = v.z() + dz;
                        if (nx >= 0 && nx < w && ny >= 0 && ny < h && nz >= 0 &&
                            nz < d) {
                            if (grid[idx(nx, ny, nz)] == VOX_EXTERIOR) {
                                touchesExterior = true;
                            }
                        }
                    }
                }
            }
        }

        if (touchesExterior) {
            outputCloud->points.push_back(inputCloud->points[i]);
        }
    }

    outputCloud->width = outputCloud->points.size();
    outputCloud->height = 1;
    return outputCloud;
}


// ==========================================================
// UTILITY: Annealed, trimmed ICP
// ==========================================================
namespace {

struct IcpStage {
    float gate;      // max correspondence distance, mm
    float overlap;   // trimmed-ICP overlap ratio
    bool useFine;    // full-resolution clouds rather than the decimated ones
};

// Wide enough at the top to absorb a coarse pose starting ~4 mm out, tight
// enough at the bottom to seat cusps. The overlap ratio tightens alongside it:
// about half the CBCT crown surface has no counterpart in an intraoral scan at
// all - subgingival below the gum margin, and interproximal where the scanner
// cannot reach into a tight contact - and those pairs have to be shed rather
// than fitted. Stage 5 cannot shed them, because the STL's gingival surface
// sits within its radius of the subgingival root surface.
const IcpStage kIcpSchedule[] = {
    {10.0f, 0.85f, false},
    {5.0f, 0.75f, false},
    {3.0f, 0.65f, false},
    {2.0f, 0.45f, true},    // was 0.60
    {1.2f, 0.40f, true},    // was 0.55
    {0.8f, 0.40f, true},    // was 0.55
};

}  // namespace

vtkSmartPointer<vtkMatrix4x4> RegistrationModel::performICPWithNormals(
    pcl::PointCloud<pcl::PointNormal>::Ptr coarseSourceNormals,
    pcl::PointCloud<pcl::PointNormal>::Ptr coarseTargetNormals,
    pcl::PointCloud<pcl::PointNormal>::Ptr fineSourceNormals,
    pcl::PointCloud<pcl::PointNormal>::Ptr fineTargetNormals,
    vtkSmartPointer<vtkMatrix4x4> ransacTransform) {
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            pose(i, j) = static_cast<float>(ransacTransform->GetElement(i, j));
        }
    }

    qDebug() << "=== Annealed trimmed ICP ===";
    for (const IcpStage& stage : kIcpSchedule) {
        pcl::PointCloud<pcl::PointNormal>::Ptr src =
            stage.useFine ? fineSourceNormals : coarseSourceNormals;
        pcl::PointCloud<pcl::PointNormal>::Ptr tgt =
            stage.useFine ? fineTargetNormals : coarseTargetNormals;
        if (!src || !tgt || src->empty() || tgt->empty()) {
            continue;
        }

        pcl::IterativeClosestPointWithNormals<pcl::PointNormal, pcl::PointNormal>
            icp;
        icp.setInputSource(src);
        icp.setInputTarget(tgt);
        icp.setMaxCorrespondenceDistance(stage.gate);
        icp.setMaximumIterations(30);
        icp.setUseReciprocalCorrespondences(true);
        icp.setTransformationEpsilon(1e-9);

        pcl::registration::CorrespondenceRejectorTrimmed::Ptr trim(
            new pcl::registration::CorrespondenceRejectorTrimmed);
        trim->setOverlapRatio(stage.overlap);
        trim->setMinCorrespondences(200);
        icp.addCorrespondenceRejector(trim);

        pcl::PointCloud<pcl::PointNormal> aligned;
        icp.align(aligned, pose);

        if (!icp.hasConverged()) {
            qWarning() << "  gate" << stage.gate
                       << "did not converge - keeping the previous pose";
            continue;
        }

        // align(out, guess) folds the guess in, so this is the total transform.
        pose = icp.getFinalTransformation();
        qDebug() << "  gate" << stage.gate << "overlap" << stage.overlap
                 << (stage.useFine ? "fine" : "coarse") << "-> fitness"
                 << icp.getFitnessScore();
    }

    vtkSmartPointer<vtkMatrix4x4> finalVtkTrans =
        vtkSmartPointer<vtkMatrix4x4>::New();
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            finalVtkTrans->SetElement(i, j, pose(i, j));
        }
    }
    return finalVtkTrans;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr RegistrationModel::extractByProximityMask(
    pcl::PointCloud<pcl::PointXYZ>::Ptr maskCloud,
    pcl::PointCloud<pcl::PointXYZ>::Ptr targetSolidCloud, float searchRadius) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr extractedCloud(
        new pcl::PointCloud<pcl::PointXYZ>());

    // Safety check
    if (!maskCloud || maskCloud->empty() || !targetSolidCloud ||
        targetSolidCloud->empty()) {
        qWarning() << "Invalid clouds provided to Proximity Extractor.";
        return extractedCloud;
    }

    // 1. Build KD-Tree Dict on the High-Resolution Solid Cloud
    pcl::search::KdTree<pcl::PointXYZ> kdtree;
    kdtree.setInputCloud(targetSolidCloud);

    // 2. Prevent duplicate points using an unordered_set (Massive Speed Gain)
    std::unordered_set<int> uniqueIndices;

    // 3. Cast the 3D 'Shrink-wrap' net from the Mask onto the Solid
    for (const auto& pt : maskCloud->points) {
        std::vector<int> pointIdxRadiusSearch;
        std::vector<float> pointRadiusDistance;

        // If the solid point is near the mask point, capture it
        if (kdtree.radiusSearch(pt, searchRadius, pointIdxRadiusSearch,
                                pointRadiusDistance) > 0) {
            for (int idx : pointIdxRadiusSearch) {
                uniqueIndices.insert(idx);
            }
        }
    }

    // 4. Convert gathered indices to strictly ordered PCL format
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices());
    inliers->indices.assign(uniqueIndices.begin(), uniqueIndices.end());
    std::sort(inliers->indices.begin(), inliers->indices.end());

    // 5. Mathematically extract the flawless geometry
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(targetSolidCloud);
    extract.setIndices(inliers);
    extract.setNegative(false);  // Retain intercepted points
    extract.filter(*extractedCloud);

    return extractedCloud;
}

QString RegistrationModel::buildDiagnosticPath(const QString& fileName) const {
    if (!m_enableDiagnostics || m_diagnosticsDirectory.isEmpty()) {
        return QString();
    }

    QDir dir(m_diagnosticsDirectory);
    return dir.filePath(fileName);
}
namespace {

// Orthonormal frame for a crown cloud. +Z is the occlusal direction, which is
// known exactly on both sides. +X is the principal axis of the occlusal-plane
// footprint - the arch's left-right axis, measured stable across the reference
// set (eigenvalue ratio 1.46-3.28, never within 10.5 degrees of degenerate).
// The SIGN of +X is deliberately not inferred: every anterior-detection
// heuristic tested was wrong 2 times in 8, with sub-millimetre margins.
struct ArchFrame {
    Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
    Eigen::Vector3f axisX = Eigen::Vector3f::UnitX();
    Eigen::Vector3f axisY = Eigen::Vector3f::UnitY();
    Eigen::Vector3f axisZ = Eigen::Vector3f::UnitZ();
};

ArchFrame computeArchFrame(const pcl::PointCloud<pcl::PointXYZ>& cloud,
                           const Eigen::Vector3f& occlusalUp) {
    ArchFrame f;
    f.axisZ = occlusalUp.normalized();

    Eigen::Vector3f c = Eigen::Vector3f::Zero();
    for (const auto& p : cloud.points) {
        c += Eigen::Vector3f(p.x, p.y, p.z);
    }
    c /= static_cast<float>(std::max<size_t>(1, cloud.points.size()));
    f.centroid = c;

    Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
    for (const auto& p : cloud.points) {
        Eigen::Vector3f d = Eigen::Vector3f(p.x, p.y, p.z) - c;
        d -= f.axisZ * d.dot(f.axisZ);   // project onto the occlusal plane
        cov += d * d.transpose();
    }

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
    f.axisX = es.eigenvectors().col(2);   // largest eigenvalue
    f.axisX -= f.axisZ * f.axisX.dot(f.axisZ);
    if (f.axisX.norm() < 1.0e-6f) {
        f.axisX = Eigen::Vector3f::UnitX();
    }
    f.axisX.normalize();
    f.axisY = f.axisZ.cross(f.axisX).normalized();
    return f;
}

Eigen::Matrix4f frameToFrame(const ArchFrame& src, const ArchFrame& dst,
                             bool flipX) {
    Eigen::Matrix3f S;
    S.col(0) = src.axisX;
    S.col(1) = src.axisY;
    S.col(2) = src.axisZ;

    const Eigen::Vector3f dx = flipX ? Eigen::Vector3f(-dst.axisX) : dst.axisX;
    const Eigen::Vector3f dy = dst.axisZ.cross(dx).normalized();
    Eigen::Matrix3f D;
    D.col(0) = dx;
    D.col(1) = dy;
    D.col(2) = dst.axisZ;

    // Both frames are right-handed, so this is a rotation, never a reflection.
    const Eigen::Matrix3f R = D * S.transpose();
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3, 3>(0, 0) = R;
    T.block<3, 1>(0, 3) = dst.centroid - R * src.centroid;
    return T;
}

}  // namespace

float RegistrationModel::scoreCoarseCandidate(
    pcl::PointCloud<pcl::PointXYZ>::Ptr source,
    pcl::PointCloud<pcl::PointXYZ>::Ptr target, const Eigen::Matrix4f& guess,
    Eigen::Matrix4f& refined) {
    refined = guess;
    if (!source || !target || source->empty() || target->empty()) {
        return std::numeric_limits<float>::max();
    }

    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    icp.setInputSource(source);
    icp.setInputTarget(target);
    icp.setMaxCorrespondenceDistance(4.0);
    icp.setMaximumIterations(30);
    icp.setUseReciprocalCorrespondences(true);
    icp.setTransformationEpsilon(1e-6);

    pcl::PointCloud<pcl::PointXYZ> aligned;
    icp.align(aligned, guess);
    if (!icp.hasConverged()) {
        return std::numeric_limits<float>::max();
    }
    refined = icp.getFinalTransformation();

    // Scored on the FULL decimated clouds, before Stage 5 trims to points that
    // already have a partner - otherwise the metric selects its own evidence
    // and a flipped pose scores as well as the right one.
    return static_cast<float>(icp.getFitnessScore());
}

ImageRegistration::RegistrationResult RegistrationModel::computeTransform(
    vtkSmartPointer<vtkPolyData> sourceStl,
    vtkSmartPointer<vtkPolyData> targetTeeth,
    vtkSmartPointer<vtkPolyData> targetEntireJaw, bool teethFromLabels,
    const ImageRegistration::RegistrationSettings& settings) {
    ImageRegistration::RegistrationResult result;
    result.transformMatrix->Identity();

    auto diagnosticPath = [this](const QString& fileName) {
        return buildDiagnosticPath(fileName).toStdString();
    };

    pcl::PointCloud<pcl::PointXYZ>::Ptr pclSource = convertVtkToPcl(sourceStl);
    pcl::PointCloud<pcl::PointXYZ>::Ptr pclTeeth = convertVtkToPcl(targetTeeth);
    pcl::PointCloud<pcl::PointXYZ>::Ptr pclEntireJaw =
        convertVtkToPcl(targetEntireJaw);

    saveDiagnosticPointCloud(diagnosticPath("initial_teeth.ply"), *pclTeeth);
    saveDiagnosticPointCloud(diagnosticPath("initial_entire_jaw.ply"),
                             *pclEntireJaw);
    saveDiagnosticPointCloud(diagnosticPath("initial_source.ply"), *pclSource);

    if (pclSource->points.empty()) {
        result.message = "Source STL point cloud is empty.";
        return result;
    }
    if (pclTeeth->points.empty()) {
        result.message = "Target teeth point cloud is empty.";
        return result;
    }
    if (pclEntireJaw->points.empty()) {
        result.message = "Target full jaw point cloud is empty.";
        return result;
    }

    QElapsedTimer stepTimer;
    stepTimer.start();

    // ---------- Stage 1: the coarse target ----------
    pcl::PointCloud<pcl::PointXYZ>::Ptr coarseTarget;
    if (teethFromLabels) {
        // Already full-jaw contour points restricted to the crown surface by a
        // voxel lookup. Dense, real geometry - nothing to fill and nothing to
        // transfer.
        coarseTarget = pclTeeth;
        qDebug() << "Stage 1 (labels): crown surface points ="
                 << static_cast<int>(coarseTarget->points.size());
    } else {
        // Fallback: the thresholded surface is sparse and full of holes, so it
        // still needs closing, and it is only a LOCATOR - the proximity mask
        // transfers its position onto the dense full-jaw geometry.
        qDebug() << "Stage 1 (fallback): morphological closing"
                 << stepTimer.restart();
        auto morphed = applyMorphologicalClosing(pclTeeth, 3.0f, 0.5f);
        saveDiagnosticPointCloud(diagnosticPath("morph_enamel.ply"), *morphed);
        coarseTarget = extractByProximityMask(morphed, pclEntireJaw, 2.0f);
    }
    saveDiagnosticPointCloud(diagnosticPath("coarse_target.ply"), *coarseTarget);

    // ---------- Stage 3: source crop ----------
    qDebug() << "Stage 3: STL crop" << stepTimer.restart();
    double stlOcclusalUp[3] = {0.0, 0.0, 0.0};
    vtkSmartPointer<vtkPolyData> croppedSourceMesh = cropStlInVtk(
        sourceStl, static_cast<float>(settings.stlCropDescentMm), stlOcclusalUp);

    pcl::PointCloud<pcl::PointXYZ>::Ptr croppedSource =
        convertVtkToPcl(croppedSourceMesh);
    saveDiagnosticPointCloud(diagnosticPath("new_cropped_source.ply"),
                             *croppedSource);

    if (croppedSource->points.empty()) {
        result.message = "STL crop produced no points.";
        return result;
    }

    // ---------- Stage 4: coarse alignment ----------
    const float voxelLeafSize = 0.8f;
    const float normalRadius = 2.0f;
    const float featureRadius = 4.5f;

    qDebug() << "Stage 4: downsampling" << stepTimer.restart();
    auto sourceDown = downsampleCloud(croppedSource, voxelLeafSize);
    auto targetDown = downsampleCloud(coarseTarget, voxelLeafSize);
    saveDiagnosticPointCloud(diagnosticPath("down_source.ply"), *sourceDown);
    saveDiagnosticPointCloud(diagnosticPath("down_target.ply"), *targetDown);

    qDebug() << "Stage 4: TEASER++" << stepTimer.restart();
    vtkSmartPointer<vtkMatrix4x4> teaserMatrix =
        performTEASER(sourceDown, targetDown, normalRadius, featureRadius, 2.5);

    Eigen::Matrix4f teaserPose = Eigen::Matrix4f::Identity();
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            teaserPose(i, j) = static_cast<float>(teaserMatrix->GetElement(i, j));
        }
    }

    const Eigen::Vector3f cbctUp(static_cast<float>(settings.occlusalUpWorld[0]),
                                 static_cast<float>(settings.occlusalUpWorld[1]),
                                 static_cast<float>(settings.occlusalUpWorld[2]));
    const Eigen::Vector3f stlUp(static_cast<float>(stlOcclusalUp[0]),
                                static_cast<float>(stlOcclusalUp[1]),
                                static_cast<float>(stlOcclusalUp[2]));
    const bool haveOcclusalUp = cbctUp.norm() > 0.5f && stlUp.norm() > 0.5f;

    std::vector<Eigen::Matrix4f> candidates;
    std::vector<QString> candidateNames;

    if (haveOcclusalUp) {
        // Both of these have the occlusal direction right by construction, so
        // the flipped-arch pose is not in the search space at all. Only the
        // anterior/posterior sign is in question, and that is settled by score
        // rather than guessed.
        const ArchFrame srcFrame = computeArchFrame(*sourceDown, stlUp);
        const ArchFrame dstFrame = computeArchFrame(*targetDown, cbctUp);
        candidates.push_back(frameToFrame(srcFrame, dstFrame, false));
        candidateNames.push_back("arch-frame");
        candidates.push_back(frameToFrame(srcFrame, dstFrame, true));
        candidateNames.push_back("arch-frame-180");

        const float alignment = (teaserPose.block<3, 3>(0, 0) * stlUp).dot(cbctUp);
        qDebug() << "Occlusal alignment of the TEASER pose (want +1):" << alignment;
        if (alignment > 0.0f) {
            candidates.push_back(teaserPose);
            candidateNames.push_back("teaser");
        } else {
            qWarning() << "TEASER pose inverts the occlusal direction - an arch "
                          "flipped into occlusion interdigitates within the noise "
                          "bound, so it fits well. Discarding it.";
        }
    } else {
        candidates.push_back(teaserPose);
        candidateNames.push_back("teaser (no labels, unconstrained)");
    }

    Eigen::Matrix4f bestPose = teaserPose;
    float bestScore = std::numeric_limits<float>::max();
    for (size_t c = 0; c < candidates.size(); ++c) {
        Eigen::Matrix4f refined = Eigen::Matrix4f::Identity();
        const float score =
            scoreCoarseCandidate(sourceDown, targetDown, candidates[c], refined);
        qDebug() << "  candidate" << candidateNames[c] << "fitness" << score;
        if (score < bestScore) {
            bestScore = score;
            bestPose = refined;
        }
    }
    qDebug() << "Stage 4: chose coarse pose with fitness" << bestScore;

    vtkSmartPointer<vtkMatrix4x4> ransacTransform =
        vtkSmartPointer<vtkMatrix4x4>::New();
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            ransacTransform->SetElement(i, j, bestPose(i, j));
        }
    }

    // ---------- Stage 5: mutual-support re-crop ----------
    qDebug() << "Stage 5: mutual support" << stepTimer.restart();
    pcl::PointCloud<pcl::PointXYZ>::Ptr mutualSource;
    pcl::PointCloud<pcl::PointXYZ>::Ptr mutualTarget;
    mutualSupportFilter(croppedSource, coarseTarget, ransacTransform,
                        static_cast<float>(settings.mutualSupportRadiusMm),
                        mutualSource, mutualTarget);
    saveDiagnosticPointCloud(diagnosticPath("mutual_source.ply"), *mutualSource);
    saveDiagnosticPointCloud(diagnosticPath("mutual_target.ply"), *mutualTarget);

    // ---------- Stage 6: cascaded ICP ----------
    // Both stages now read the SAME mutually-supported region: the magnet gets
    // it decimated, the lock gets it at full resolution. The old code fed the
    // narrow 3 mm crop to the coarse magnet and the wide 8 mm crop to the fine
    // lock, which was backwards.
    qDebug() << "Stage 6: normals" << stepTimer.restart();
    const float highFidelityNormalRadius = 1.5f;
    auto fineSourceNormals =
        estimateNormals(mutualSource, highFidelityNormalRadius);
    auto fineTargetNormals =
        estimateNormals(mutualTarget, highFidelityNormalRadius);

    const float coarseLeafSize = 1.0f;
    auto coarseSourceNormals =
        estimateNormals(downsampleCloud(mutualSource, coarseLeafSize), 2.0f);
    auto coarseTargetNormals =
        estimateNormals(downsampleCloud(mutualTarget, coarseLeafSize), 2.0f);

    qDebug() << "Stage 6: cascaded ICP" << stepTimer.restart();
    vtkSmartPointer<vtkMatrix4x4> absoluteLockedTransform =
        performICPWithNormals(coarseSourceNormals, coarseTargetNormals,
                              fineSourceNormals, fineTargetNormals,
                              ransacTransform);

    result.transformMatrix->DeepCopy(absoluteLockedTransform);
    result.success = true;
    result.message = "Registration completed.";

    // ---- residual report ----
    // TARGET -> SOURCE. The other direction is meaningless here: the STL crop
    // keeps ~10 mm of descent and so includes gingiva, which the crest cut
    // deliberately excluded on the CBCT side, so about half the source points
    // have no counterpart by construction and simply inflate the tail.
    {
        Eigen::Matrix4f finalPose = Eigen::Matrix4f::Identity();
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                finalPose(i, j) =
                    static_cast<float>(absoluteLockedTransform->GetElement(i, j));
            }
        }

        pcl::PointCloud<pcl::PointXYZ>::Ptr placed(
            new pcl::PointCloud<pcl::PointXYZ>());
        pcl::transformPointCloud(*croppedSource, *placed, finalPose);

        pcl::search::KdTree<pcl::PointXYZ> tree;
        tree.setInputCloud(placed);

        std::vector<float> res;
        res.reserve(coarseTarget->points.size());
        std::vector<int> idx(1);
        std::vector<float> sq(1);
        for (const auto& p : coarseTarget->points) {
            if (tree.nearestKSearch(p, 1, idx, sq) > 0) {
                res.push_back(std::sqrt(sq[0]));
            }
        }

        if (!res.empty()) {
            std::sort(res.begin(), res.end());
            auto q = [&res](double f) {
                return res[static_cast<size_t>(f * (res.size() - 1))];
            };
            double sum2 = 0.0;
            int u03 = 0, u05 = 0, u10 = 0;
            for (const float r : res) {
                sum2 += static_cast<double>(r) * r;
                if (r < 0.3f) ++u03;
                if (r < 0.5f) ++u05;
                if (r < 1.0f) ++u10;
            }
            qDebug() << "Residual CBCT->STL mm: RMS" << std::sqrt(sum2 / res.size())
                     << "P50" << q(0.50) << "P90" << q(0.90) << "P99" << q(0.99)
                     << "| <0.3mm" << (100.0 * u03 / res.size())
                     << "% <0.5mm" << (100.0 * u05 / res.size())
                     << "% <1.0mm" << (100.0 * u10 / res.size()) << "%";

            // Trimmed to the best half. Roughly half the CBCT crown surface has
            // no counterpart in an intraoral scan at all - subgingival below the
            // gum margin, and interproximal where the scanner cannot reach into
            // a tight contact - so an untrimmed RMS mostly measures that rather
            // than registration error.
            const size_t half = std::max<size_t>(1, res.size() / 2);
            double sumHalf = 0.0;
            for (size_t t = 0; t < half; ++t) {
                sumHalf += static_cast<double>(res[t]) * res[t];
            }

            result.autoResidualValid = true;
            result.autoResidualRms = std::sqrt(sumHalf / half);
            result.autoResidualP50 = q(0.50);
            result.autoResidualWithin05 = 100.0 * u05 / res.size();
            result.autoResidualPoints = static_cast<int>(res.size());

            qDebug() << "  trimmed RMS (best 50%)" << result.autoResidualRms;
        }
    }

    return result;
}

void RegistrationModel::mutualSupportFilter(
    pcl::PointCloud<pcl::PointXYZ>::Ptr sourceCloud,
    pcl::PointCloud<pcl::PointXYZ>::Ptr targetCloud,
    vtkMatrix4x4* coarseTransform, float radius,
    pcl::PointCloud<pcl::PointXYZ>::Ptr& sourceOut,
    pcl::PointCloud<pcl::PointXYZ>::Ptr& targetOut) {
    sourceOut.reset(new pcl::PointCloud<pcl::PointXYZ>());
    targetOut.reset(new pcl::PointCloud<pcl::PointXYZ>());

    if (!sourceCloud || !targetCloud || sourceCloud->empty() ||
        targetCloud->empty() || coarseTransform == nullptr) {
        sourceOut = sourceCloud;
        targetOut = targetCloud;
        return;
    }

    Eigen::Matrix4f coarse = Eigen::Matrix4f::Identity();
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            coarse(i, j) = static_cast<float>(coarseTransform->GetElement(i, j));
        }
    }

    // Search in the shared frame, but keep the SOURCE points untransformed:
    // performICPWithNormals applies the coarse pose itself.
    pcl::PointCloud<pcl::PointXYZ>::Ptr aligned(
        new pcl::PointCloud<pcl::PointXYZ>());
    pcl::transformPointCloud(*sourceCloud, *aligned, coarse);

    pcl::search::KdTree<pcl::PointXYZ> tree;
    tree.setInputCloud(targetCloud);

    std::vector<int> keepSource;
    std::unordered_set<int> targetHits;
    std::vector<int> idx;
    std::vector<float> sqDist;

    keepSource.reserve(aligned->points.size());
    for (size_t i = 0; i < aligned->points.size(); ++i) {
        idx.clear();
        sqDist.clear();
        if (tree.radiusSearch(aligned->points[i], radius, idx, sqDist) > 0) {
            keepSource.push_back(static_cast<int>(i));
            for (const int t : idx) {
                targetHits.insert(t);
            }
        }
    }

    // A bad coarse pose would leave a handful of points and starve ICP. Better
    // to run ICP on the untrimmed clouds than on noise.
    const size_t minSource =
        std::max<size_t>(500, sourceCloud->points.size() / 5);
    if (keepSource.size() < minSource || targetHits.size() < 500) {
        qWarning() << "Stage 5 kept too little (" << static_cast<int>(keepSource.size())
        << "source," << static_cast<int>(targetHits.size())
        << "target ) - skipping the mutual-support re-crop.";
        sourceOut = sourceCloud;
        targetOut = targetCloud;
        return;
    }

    sourceOut->points.reserve(keepSource.size());
    for (const int i : keepSource) {
        sourceOut->points.push_back(sourceCloud->points[i]);
    }
    sourceOut->width = static_cast<uint32_t>(sourceOut->points.size());
    sourceOut->height = 1;

    std::vector<int> targetIdx(targetHits.begin(), targetHits.end());
    std::sort(targetIdx.begin(), targetIdx.end());
    targetOut->points.reserve(targetIdx.size());
    for (const int i : targetIdx) {
        targetOut->points.push_back(targetCloud->points[i]);
    }
    targetOut->width = static_cast<uint32_t>(targetOut->points.size());
    targetOut->height = 1;

    qDebug() << "Stage 5: source" << static_cast<int>(sourceCloud->points.size())
             << "->" << static_cast<int>(sourceOut->points.size()) << ", target"
             << static_cast<int>(targetCloud->points.size()) << "->"
             << static_cast<int>(targetOut->points.size());
}

vtkSmartPointer<vtkPolyData> RegistrationModel::cropStlInVtk(
    vtkSmartPointer<vtkPolyData> inputMesh, float extractionThickness,
    double occlusalUpWorldOut[3]) {
    if (!inputMesh || inputMesh->GetNumberOfPoints() == 0) return inputMesh;

    // 1. Enforce True Triangles and Outward Biological Normals
    vtkSmartPointer<vtkTriangleFilter> triangles =
        vtkSmartPointer<vtkTriangleFilter>::New();
    triangles->SetInputData(inputMesh);
    triangles->Update();

    vtkSmartPointer<vtkPolyDataNormals> normalGenerator =
        vtkSmartPointer<vtkPolyDataNormals>::New();
    normalGenerator->SetInputData(triangles->GetOutput());
    normalGenerator->ComputeCellNormalsOn();
    normalGenerator->ComputePointNormalsOff();
    normalGenerator->ConsistencyOn();  // Enforces the physical "Inside vs
                                       // Outside" boundary
    normalGenerator->SplittingOff();
    normalGenerator->Update();

    vtkPolyData* meshWithNormals = normalGenerator->GetOutput();
    // ==========================================================
    // 2. Global PCA Pre-Leveling (Bypassing U-Shape Imbalance)
    // ==========================================================
    // Instead of Gauss point-normals, we evaluate the spatial mass.
    vtkIdType numGlobalPts = meshWithNormals->GetNumberOfPoints();
    Eigen::Vector3f globalCentroid(0.0f, 0.0f, 0.0f);

    for (vtkIdType i = 0; i < numGlobalPts; ++i) {
        double p[3];
        meshWithNormals->GetPoint(i, p);
        globalCentroid +=
            Eigen::Vector3f(static_cast<float>(p[0]), static_cast<float>(p[1]),
                            static_cast<float>(p[2]));
    }
    globalCentroid /= static_cast<float>(numGlobalPts);

    // Evaluate geometric covariance to mathematically isolate the true Depth
    // axis
    Eigen::Matrix3f globalCovariance = Eigen::Matrix3f::Zero();
    for (vtkIdType i = 0; i < numGlobalPts; ++i) {
        double p[3];
        meshWithNormals->GetPoint(i, p);
        Eigen::Vector3f pt(static_cast<float>(p[0]), static_cast<float>(p[1]),
                           static_cast<float>(p[2]));
        Eigen::Vector3f const centered = pt - globalCentroid;
        globalCovariance += centered * centered.transpose();
    }

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> globalPca(globalCovariance);

    // The fundamental property of dental arches: The axis with minimal
    // geometric variance is the Z-axis.
    Eigen::Vector3f globalV = globalPca.eigenvectors().col(0);
    Eigen::Vector3f worldZ(0.0f, 0.0f, 1.0f);

    float angle = std::acos(globalV.dot(worldZ));
    Eigen::Vector3f rotationAxis = globalV.cross(worldZ);

    if (rotationAxis.norm() < 1e-5f) {
        rotationAxis = Eigen::Vector3f(1.0f, 0.0f, 0.0f);
    } else {
        rotationAxis.normalize();
    }

    vtkSmartPointer<vtkTransform> transform =
        vtkSmartPointer<vtkTransform>::New();
    transform->PostMultiply();
    if (std::abs(globalV.dot(worldZ)) < 0.999f) {
        transform->RotateWXYZ(angle * 180.0 / vtkMath::Pi(), rotationAxis[0],
                              rotationAxis[1], rotationAxis[2]);
    }

    // Apply the perfectly leveled horizon rotation to the mesh
    vtkSmartPointer<vtkTransformPolyDataFilter> alignFilter =
        vtkSmartPointer<vtkTransformPolyDataFilter>::New();
    alignFilter->SetInputData(meshWithNormals);
    alignFilter->SetTransform(transform);
    alignFilter->Update();

    vtkSmartPointer<vtkPolyData> alignedMesh = alignFilter->GetOutput();

    // ==========================================================
    // 3.5 Topological Border Polarity Lock (Asymmetry-Immunized)
    // ==========================================================
    // PCA guarantees leveling, but it does not know UP from DOWN.
    // We isolate the native structural gum-line boundary to guarantee polarity.

    vtkSmartPointer<vtkFeatureEdges> edgeExtractor =
        vtkSmartPointer<vtkFeatureEdges>::New();
    edgeExtractor->SetInputData(alignedMesh);
    edgeExtractor->BoundaryEdgesOn();
    edgeExtractor->FeatureEdgesOff();
    edgeExtractor->NonManifoldEdgesOff();
    edgeExtractor->ManifoldEdgesOff();
    edgeExtractor->Update();

    vtkPolyData* boundaries = edgeExtractor->GetOutput();
    vtkIdType numBoundaryPts = boundaries->GetNumberOfPoints();
    vtkIdType numMeshPts = alignedMesh->GetNumberOfPoints();

    // Mathematically trigger ONLY if we extract a valid open-shell boundary
    if (numBoundaryPts > 100 && numMeshPts > 0) {
        // Find the absolute geographic density center of the leveled mesh
        double meshMeanZ = 0.0;
        for (vtkIdType i = 0; i < numMeshPts; ++i) {
            double p[3];
            alignedMesh->GetPoint(i, p);
            meshMeanZ += p[2];
        }
        meshMeanZ /= static_cast<double>(numMeshPts);

        // Find the precise geometric altitude of the extracted boundary skirt
        double boundaryMeanZ = 0.0;
        for (vtkIdType i = 0; i < numBoundaryPts; ++i) {
            double p[3];
            boundaries->GetPoint(i, p);
            boundaryMeanZ += p[2];
        }
        boundaryMeanZ /= static_cast<double>(numBoundaryPts);

        // Anatomical Theorem: If the average altitude of the gum boundary is
        // stationed physically ABOVE the center mass of the mesh, the jaw is
        // completely upside-down.
        if (boundaryMeanZ > meshMeanZ) {
            vtkSmartPointer<vtkTransform> flipTransform =
                vtkSmartPointer<vtkTransform>::New();
            flipTransform->PostMultiply();
            flipTransform->RotateX(180.0);

            vtkSmartPointer<vtkTransformPolyDataFilter> flipFilter =
                vtkSmartPointer<vtkTransformPolyDataFilter>::New();
            flipFilter->SetInputData(alignedMesh);
            flipFilter->SetTransform(flipTransform);
            flipFilter->Update();

            alignedMesh = flipFilter->GetOutput();
            transform->RotateX(
                180.0);  // Append for continuous Phase 6 integration
        }
    }
    // ==========================================================
    // 4. "Dropping the Plane" to Isolate Teeth for PCA
    // ==========================================================
    double bounds[6];  // [xmin, xmax, ymin, ymax, zmin, zmax]
    alignedMesh->GetBounds(bounds);
    double const initialMaxZ = bounds[5];
    double const zSpan = bounds[5] - bounds[4];

    vtkSmartPointer<vtkPlane> probePlane = vtkSmartPointer<vtkPlane>::New();

    // DYNAMIC EXPANSION: Drop 20mm from top (but max 60% of total height)
    // This feeds the FULL 60x50mm U-shaped dental arch to PCA, preventing it
    // from mathematically collapsing if only the front incisors were caught.
    double safeClipZ = std::max(initialMaxZ - 20.0, bounds[5] - (zSpan * 0.6));

    probePlane->SetOrigin(0.0, 0.0, safeClipZ);
    probePlane->SetNormal(0.0, 0.0, 1.0);

    vtkSmartPointer<vtkClipPolyData> topsClipper =
        vtkSmartPointer<vtkClipPolyData>::New();
    topsClipper->SetInputData(alignedMesh);
    topsClipper->SetClipFunction(probePlane);
    topsClipper->Update();

    vtkPolyData* topsMesh = topsClipper->GetOutput();
    vtkIdType const numTops = topsMesh->GetNumberOfPoints();

    // Isolate the True Occlusal Tilt via minimal variance vector (PCA)
    if (numTops > 50) {
        Eigen::Vector3f centroid(0.0f, 0.0f, 0.0f);
        for (vtkIdType i = 0; i < numTops; ++i) {
            double p[3];
            topsMesh->GetPoint(i, p);
            centroid += Eigen::Vector3f(static_cast<float>(p[0]),
                                        static_cast<float>(p[1]),
                                        static_cast<float>(p[2]));
        }
        centroid /= static_cast<float>(numTops);

        Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
        for (vtkIdType i = 0; i < numTops; ++i) {
            double p[3];
            topsMesh->GetPoint(i, p);
            Eigen::Vector3f pt(static_cast<float>(p[0]),
                               static_cast<float>(p[1]),
                               static_cast<float>(p[2]));
            Eigen::Vector3f const centered = pt - centroid;
            covariance += centered * centered.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> pca(covariance);

        // The minimal variance axis locates the orthogonal normal to the
        // U-shaped arch
        Eigen::Vector3f trueOcclusalNormal = pca.eigenvectors().col(0);

        if (trueOcclusalNormal.z() < 0) {
            trueOcclusalNormal =
                -trueOcclusalNormal;  // Enforce Biological UP (+Z)
        }

        Eigen::Vector3f const targetWorldZ(0.0f, 0.0f, 1.0f);
        float const correctiveAngle =
            std::acos(trueOcclusalNormal.dot(targetWorldZ));
        Eigen::Vector3f tiltAxis = trueOcclusalNormal.cross(targetWorldZ);

        // Sub-millimeter tilt alignment execution
        if (tiltAxis.norm() > 1e-5f) {
            tiltAxis.normalize();

            transform->Translate(-centroid.x(), -centroid.y(), -centroid.z());
            transform->RotateWXYZ(correctiveAngle * 180.0 / vtkMath::Pi(),
                                  tiltAxis.x(), tiltAxis.y(), tiltAxis.z());
            transform->Translate(centroid.x(), centroid.y(), centroid.z());

            alignFilter->Update();
            alignedMesh = alignFilter->GetOutput();
        }
    }

    // ==========================================================
    // 5. Per-column occlusal cut (Stage 3)
    // ==========================================================
    // A single plane at finalMaxZ - thickness cannot follow the occlusal curve:
    // the curve spreads ~9 mm across arch sectors, so one plane starves the low
    // sectors while over-cutting the high ones. And its datum, bounds[5], is a
    // single vertex - measured 2.26 mm above the 95th percentile of per-cell
    // maxima on the reference STL.
    vtkSmartPointer<vtkPolyData> crowns =
        selectByMonotoneDescent(alignedMesh, extractionThickness, 2.0f);

    if (crowns == nullptr || crowns->GetNumberOfPoints() == 0) {
        qWarning() << "Per-column crop produced nothing; returning the levelled "
                      "mesh uncropped.";
        crowns = alignedMesh;
    }

    // ==========================================================
    // 6. Restore absolute world coordinates
    // ==========================================================
    vtkSmartPointer<vtkTransform> invTransform =
        vtkSmartPointer<vtkTransform>::New();
    invTransform->SetMatrix(transform->GetMatrix());
    invTransform->Inverse();
    vtkSmartPointer<vtkTransformPolyDataFilter> restoreFilter =
        vtkSmartPointer<vtkTransformPolyDataFilter>::New();
    restoreFilter->SetInputData(crowns);
    restoreFilter->SetTransform(invTransform);
    restoreFilter->Update();
    // The levelled frame's +Z is the occlusal direction by construction, so map
    // it back to world and hand it out for the sanity check.
    if (occlusalUpWorldOut != nullptr) {
        vtkSmartPointer<vtkTransform> upXform =
            vtkSmartPointer<vtkTransform>::New();
        upXform->SetMatrix(transform->GetMatrix());
        upXform->Inverse();
        double up[3] = {0.0, 0.0, 1.0};
        upXform->TransformVector(up, occlusalUpWorldOut);
    }
    return restoreFilter->GetOutput();
}

vtkSmartPointer<vtkPolyData> RegistrationModel::selectByMonotoneDescent(
    vtkPolyData* leveledMesh, float descentBudget, float cellSize) {
    vtkSmartPointer<vtkPolyData> out = vtkSmartPointer<vtkPolyData>::New();
    if (leveledMesh == nullptr || leveledMesh->GetNumberOfPoints() == 0) {
        return out;
    }

    const vtkIdType numPts = leveledMesh->GetNumberOfPoints();
    double bounds[6];
    leveledMesh->GetBounds(bounds);

    const int nu = static_cast<int>((bounds[1] - bounds[0]) / cellSize) + 1;
    const int nv = static_cast<int>((bounds[3] - bounds[2]) / cellSize) + 1;
    if (nu < 3 || nv < 3) {
        return out;
    }
    const size_t numCells = static_cast<size_t>(nu) * static_cast<size_t>(nv);
    const float kNoFloor = std::numeric_limits<float>::max();

    std::vector<float> top(numCells, -std::numeric_limits<float>::max());
    std::vector<int> count(numCells, 0);
    std::vector<int> cellOf(static_cast<size_t>(numPts), -1);

    for (vtkIdType id = 0; id < numPts; ++id) {
        double p[3];
        leveledMesh->GetPoint(id, p);
        int u = static_cast<int>((p[0] - bounds[0]) / cellSize);
        int v = static_cast<int>((p[1] - bounds[2]) / cellSize);
        u = std::min(std::max(u, 0), nu - 1);
        v = std::min(std::max(v, 0), nv - 1);
        const size_t c = static_cast<size_t>(v) * nu + static_cast<size_t>(u);
        cellOf[static_cast<size_t>(id)] = static_cast<int>(c);
        ++count[c];
        if (static_cast<float>(p[2]) > top[c]) {
            top[c] = static_cast<float>(p[2]);
        }
    }

    // 3x3 median: drops the single-vertex spikes that made a raw max useless as
    // a datum, without smoothing away real cusps.
    std::vector<float> height = top;
    std::vector<float> window;
    for (int v = 0; v < nv; ++v) {
        for (int u = 0; u < nu; ++u) {
            const size_t c = static_cast<size_t>(v) * nu + static_cast<size_t>(u);
            if (count[c] == 0) {
                continue;
            }
            window.clear();
            for (int dv = -1; dv <= 1; ++dv) {
                for (int du = -1; du <= 1; ++du) {
                    const int uu = u + du;
                    const int vv = v + dv;
                    if (uu < 0 || uu >= nu || vv < 0 || vv >= nv) {
                        continue;
                    }
                    const size_t c2 =
                        static_cast<size_t>(vv) * nu + static_cast<size_t>(uu);
                    if (count[c2] == 0) {
                        continue;
                    }
                    window.push_back(top[c2]);
                }
            }
            const size_t mid = window.size() / 2;
            std::nth_element(window.begin(), window.begin() + mid, window.end());
            height[c] = window[mid];
        }
    }

    // One seed per tooth: the strict max of a ~8 mm neighbourhood, which is
    // narrower than a crown, so every cusp seeds its own descent and no sector
    // depends on another sector's height.
    const int seedWin = std::max(1, static_cast<int>(std::lround(4.0 / cellSize)));
    std::vector<size_t> seeds;
    for (int v = 0; v < nv; ++v) {
        for (int u = 0; u < nu; ++u) {
            const size_t c = static_cast<size_t>(v) * nu + static_cast<size_t>(u);
            if (count[c] == 0) {
                continue;
            }
            bool isMax = true;
            for (int dv = -seedWin; dv <= seedWin && isMax; ++dv) {
                for (int du = -seedWin; du <= seedWin && isMax; ++du) {
                    if (du == 0 && dv == 0) {
                        continue;
                    }
                    const int uu = u + du;
                    const int vv = v + dv;
                    if (uu < 0 || uu >= nu || vv < 0 || vv >= nv) {
                        continue;
                    }
                    const size_t c2 =
                        static_cast<size_t>(vv) * nu + static_cast<size_t>(uu);
                    if (count[c2] == 0) {
                        continue;
                    }
                    if (height[c2] > height[c]) {
                        isMax = false;
                    }
                }
            }
            if (isMax) {
                seeds.push_back(c);
            }
        }
    }

    std::sort(seeds.begin(), seeds.end(),
              [&height](size_t a, size_t b) { return height[a] > height[b]; });

    // Monotone descent. A cell is reachable only by going DOWNHILL from a seed,
    // and only until the budget is spent. That is what keeps the palate out: to
    // arrive there you must descend past the gingival margin and then climb the
    // palatal slope, and climbing is not allowed.
    std::vector<float> floorZ(numCells, kNoFloor);
    std::vector<int> visitMark(numCells, -1);
    int seedId = 0;

    for (const size_t seed : seeds) {
        const float budgetFloor = height[seed] - descentBudget;
        std::priority_queue<std::pair<float, size_t>> frontier;
        frontier.push({height[seed], seed});
        visitMark[seed] = seedId;

        while (!frontier.empty()) {
            const size_t c = frontier.top().second;
            frontier.pop();
            if (floorZ[c] > budgetFloor) {
                floorZ[c] = budgetFloor;
            }

            const int u = static_cast<int>(c % static_cast<size_t>(nu));
            const int v = static_cast<int>(c / static_cast<size_t>(nu));
            const int du[4] = {1, -1, 0, 0};
            const int dv[4] = {0, 0, 1, -1};
            for (int d = 0; d < 4; ++d) {
                const int uu = u + du[d];
                const int vv = v + dv[d];
                if (uu < 0 || uu >= nu || vv < 0 || vv >= nv) {
                    continue;
                }
                const size_t c2 =
                    static_cast<size_t>(vv) * nu + static_cast<size_t>(uu);
                if (count[c2] == 0 || visitMark[c2] == seedId) {
                    continue;
                }
                if (height[c2] > height[c]) {
                    continue;   // uphill: not reachable
                }
                if (height[c2] < budgetFloor) {
                    continue;   // budget spent
                }
                visitMark[c2] = seedId;
                frontier.push({height[c2], c2});
            }
        }
        ++seedId;
    }

    std::vector<vtkIdType> remap(static_cast<size_t>(numPts), -1);
    vtkNew<vtkPoints> pts;
    for (vtkIdType id = 0; id < numPts; ++id) {
        const int c = cellOf[static_cast<size_t>(id)];
        if (c < 0 || floorZ[static_cast<size_t>(c)] == kNoFloor) {
            continue;
        }
        double p[3];
        leveledMesh->GetPoint(id, p);
        if (static_cast<float>(p[2]) < floorZ[static_cast<size_t>(c)]) {
            continue;
        }
        remap[static_cast<size_t>(id)] = pts->InsertNextPoint(p);
    }
    out->SetPoints(pts);

    // Carry over whole triangles so the diagnostic STL writer still works.
    leveledMesh->BuildCells();
    vtkNew<vtkCellArray> tris;
    vtkNew<vtkIdList> ids;
    const vtkIdType numCellsIn = leveledMesh->GetNumberOfCells();
    for (vtkIdType c = 0; c < numCellsIn; ++c) {
        leveledMesh->GetCellPoints(c, ids);
        if (ids->GetNumberOfIds() != 3) {
            continue;
        }
        const vtkIdType a = remap[static_cast<size_t>(ids->GetId(0))];
        const vtkIdType b = remap[static_cast<size_t>(ids->GetId(1))];
        const vtkIdType d = remap[static_cast<size_t>(ids->GetId(2))];
        if (a < 0 || b < 0 || d < 0) {
            continue;
        }
        tris->InsertNextCell(3);
        tris->InsertCellPoint(a);
        tris->InsertCellPoint(b);
        tris->InsertCellPoint(d);
    }
    out->SetPolys(tris);

    qDebug() << "Stage 3: seeds =" << static_cast<int>(seeds.size()) << ", kept"
             << static_cast<int>(pts->GetNumberOfPoints()) << "/"
             << static_cast<int>(numPts) << "points";
    return out;
}

void RegistrationModel::saveDiagnosticCrop(
    vtkSmartPointer<vtkPolyData> inputStl, const QString& outputPath) {
    if (!m_enableDiagnostics || outputPath.isEmpty()) {
        return;
    }

    // Confined entirely inside the Math model
    vtkSmartPointer<vtkPolyData> croppedMesh = cropStlInVtk(inputStl, 8.0f);

    if (QCoreApplication::arguments().contains("--debug-files")) {
        vtkSmartPointer<vtkSTLWriter> writer =
            vtkSmartPointer<vtkSTLWriter>::New();
        writer->SetFileName(outputPath.toUtf8().constData());
        writer->SetInputData(croppedMesh);
        writer->Write();
        qDebug() << "Diagnostic VTK Crop cleanly saved to:" << outputPath;
    }
}

void RegistrationModel::saveDiagnosticPointCloud(
    const std::string& filename, const pcl::PointCloud<pcl::PointXYZ>& cloud) {
    if (!m_enableDiagnostics || filename.empty()) {
        return;
    }

    if (QCoreApplication::arguments().contains("--debug-files")) {
        pcl::io::savePLYFileASCII(filename, cloud);
        // qDebug() << "Exported Diagnostic PointCloud:"
        // << QString::fromStdString(filename);
    }
}
