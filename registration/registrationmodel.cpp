// #include <cmath>
// #include <unordered_map>
// #include <utility>
#include "registrationmodel.h"
#include "stlcrownsegmenter.h"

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
#include <pcl/kdtree/kdtree_flann.h>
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
#include <numeric>
#include <random>
#include <cmath>
#include <cstdint>
#include <pcl/filters/impl/extract_indices.hpp>
#include <queue>
#include <unordered_set>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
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

pcl::PointCloud<pcl::PointNormal>::Ptr
RegistrationModel::orientedNormalsForFPFH(
    pcl::PointCloud<pcl::PointXYZ>::Ptr inputCloud, float searchRadius,
    const Eigen::Vector3f& occlusalUp) {
    pcl::PointCloud<pcl::PointNormal>::Ptr out(
        new pcl::PointCloud<pcl::PointNormal>());
    if (!inputCloud || inputCloud->empty()) {
        return out;
    }

    pcl::PointCloud<pcl::Normal>::Ptr raw(new pcl::PointCloud<pcl::Normal>());
    pcl::NormalEstimationOMP<pcl::PointXYZ, pcl::Normal> normalEst;
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
        new pcl::search::KdTree<pcl::PointXYZ>());

    normalEst.setSearchMethod(tree);
    normalEst.setInputCloud(inputCloud);
    normalEst.setRadiusSearch(searchRadius);
    normalEst.compute(*raw);

    // One output point per input point, in the same order, no exceptions. The
    // matcher indexes the feature cloud with point indices, so this loop must
    // never skip.
    out->resize(inputCloud->points.size());
    out->width = static_cast<std::uint32_t>(inputCloud->points.size());
    out->height = 1;
    out->is_dense = true;

    int degenerate = 0;
    for (size_t i = 0; i < inputCloud->points.size(); ++i) {
        const pcl::PointXYZ& p = inputCloud->points[i];
        pcl::PointNormal& q = out->points[i];
        q.x = p.x;
        q.y = p.y;
        q.z = p.z;

        Eigen::Vector3f n(raw->points[i].normal_x, raw->points[i].normal_y,
                          raw->points[i].normal_z);

        if (!n.allFinite() || n.norm() < 1.0e-6f) {
            // Too few neighbours inside searchRadius to fit a plane. Substitute
            // the occlusal axis rather than skip: the descriptor is meaningless
            // either way, but skipping would shift every index after this one,
            // and a wrong correspondence is just one more outlier for the max
            // clique to throw away.
            n = occlusalUp;
            ++degenerate;
        } else {
            n.normalize();
            if (n.dot(occlusalUp) < 0.0f) {
                n = -n;
            }
        }

        q.normal_x = n.x();
        q.normal_y = n.y();
        q.normal_z = n.z();
        q.curvature = std::isfinite(raw->points[i].curvature)
                          ? raw->points[i].curvature
                          : 0.0f;
    }

    if (degenerate > 0) {
        qDebug() << "  oriented normals:" << degenerate << "of"
                 << static_cast<int>(inputCloud->points.size())
                 << "points had too few neighbours within" << searchRadius
                 << "mm";
    }

    return out;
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

// convertPclToTeaserCloud silently DROPS non-finite points, which shifts every
// index after the first one dropped. teaser::Matcher returns correspondences as
// index pairs into the clouds it was given, and those indices are also used to
// look up features, so the point cloud, the normal cloud and the feature cloud
// have to share one index space. Filtering once up front and deriving all three
// from the result is what guarantees that.
static pcl::PointCloud<pcl::PointXYZ>::Ptr keepFinitePoints(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr out(new pcl::PointCloud<pcl::PointXYZ>());
    if (!cloud) return out;

    out->points.reserve(cloud->points.size());
    for (const auto& point : cloud->points) {
        if (std::isfinite(point.x) && std::isfinite(point.y) &&
            std::isfinite(point.z)) {
            out->points.push_back(point);
        }
    }

    out->width = static_cast<std::uint32_t>(out->points.size());
    out->height = 1;
    out->is_dense = true;
    return out;
}

// TEASER++'s tuple test (Matcher::calculateCorrespondences, from Fast Global
// Registration) seeds rand() with the clock, so its correspondences - and in
// weak-fit cases the final pose, by up to 0.9 mm - changed from run to run
// (bench 2026-11-27). This is the same test with a fixed seed: triplets of
// correspondences whose three edge lengths agree within `scale` in both
// clouds are kept; duplicates are removed, as TEASER does.
static std::vector<std::pair<int, int>> tupleTestFixedSeed(
    const std::vector<std::pair<int, int>>& corres, const teaser::PointCloud& src,
    const teaser::PointCloud& dst, float scale) {
    const int n = static_cast<int>(corres.size());
    if (n < 3) {
        return corres;
    }
    std::mt19937 rng(20261127u);
    auto len = [](const teaser::PointXYZ& a, const teaser::PointXYZ& b) {
        const float dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    };
    auto agree = [scale](float li, float lj) { return li * scale < lj && lj < li / scale; };
    std::vector<std::pair<int, int>> out;
    const int trials = n * 100;
    for (int t = 0; t < trials; ++t) {
        const std::pair<int, int>& c0 = corres[rng() % static_cast<unsigned>(n)];
        const std::pair<int, int>& c1 = corres[rng() % static_cast<unsigned>(n)];
        const std::pair<int, int>& c2 = corres[rng() % static_cast<unsigned>(n)];
        if (agree(len(src[c0.first], src[c1.first]), len(dst[c0.second], dst[c1.second])) &&
            agree(len(src[c1.first], src[c2.first]), len(dst[c1.second], dst[c2.second])) &&
            agree(len(src[c2.first], src[c0.first]), len(dst[c2.second], dst[c0.second]))) {
            out.push_back(c0);
            out.push_back(c1);
            out.push_back(c2);
        }
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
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
    double fpfhSearchRadius, double noiseBound,
    const Eigen::Vector3f& sourceOcclusalUp,
    const Eigen::Vector3f& targetOcclusalUp) {
    vtkSmartPointer<vtkMatrix4x4> vtkTrans =
        vtkSmartPointer<vtkMatrix4x4>::New();
    vtkTrans->Identity();

    if (!sourceCloud || !targetCloud || sourceCloud->empty() ||
        targetCloud->empty()) {
        qWarning() << "TEASER input cloud empty.";
        return vtkTrans;
    }

    // Everything below - the teaser clouds, the normals, the features and the
    // correspondence indices - is derived from these two, so point i, normal i
    // and feature i are the same point in all of them.
    pcl::PointCloud<pcl::PointXYZ>::Ptr finiteSource =
        keepFinitePoints(sourceCloud);
    pcl::PointCloud<pcl::PointXYZ>::Ptr finiteTarget =
        keepFinitePoints(targetCloud);

    teaser::PointCloud teaserSource = convertPclToTeaserCloud(finiteSource);
    teaser::PointCloud teaserTarget = convertPclToTeaserCloud(finiteTarget);

    if (teaserSource.empty() || teaserTarget.empty()) {
        qWarning() << "TEASER converted cloud empty.";
        return vtkTrans;
    }
    if (teaserSource.size() != finiteSource->points.size() ||
        teaserTarget.size() != finiteTarget->points.size()) {
        qWarning() << "TEASER cloud index alignment broken - aborting.";
        return vtkTrans;
    }

    QElapsedTimer teaserTimer;
    teaserTimer.start();

    // The occlusal direction is known on both sides whenever the tooth labels
    // loaded, and that is what lets the two clouds be oriented by one shared
    // rule instead of by their own frame origins. Without it there is no shared
    // anatomical reference to orient against, and guessing a global sign wrong
    // on either cloud is worse than the status quo, so the legacy path keeps
    // TEASER's own frame-origin orientation exactly as it was.
    const bool orientAgainstOcclusal = sourceOcclusalUp.norm() > 0.5f &&
                                       targetOcclusalUp.norm() > 0.5f;

    teaser::FPFHCloudPtr sourceFeatures;
    teaser::FPFHCloudPtr targetFeatures;

    if (orientAgainstOcclusal) {
        auto sourceNormals = orientedNormalsForFPFH(
            finiteSource, static_cast<float>(normalSearchRadius),
            sourceOcclusalUp.normalized());
        auto targetNormals = orientedNormalsForFPFH(
            finiteTarget, static_cast<float>(normalSearchRadius),
            targetOcclusalUp.normalized());

        sourceFeatures =
            computeFPFH(sourceNormals, static_cast<float>(fpfhSearchRadius));
        targetFeatures =
            computeFPFH(targetNormals, static_cast<float>(fpfhSearchRadius));

        qDebug() << "TEASER FPFH: normals oriented against the occlusal axis on "
                    "both clouds.";
    } else {
        qWarning() << "TEASER FPFH: occlusal direction unknown on at least one "
                      "cloud - falling back to frame-origin normal orientation, "
                      "which makes the two clouds' descriptors only partly "
                      "comparable.";

        teaser::FPFHEstimation fpfh;
        sourceFeatures = fpfh.computeFPFHFeatures(
            teaserSource, normalSearchRadius, fpfhSearchRadius);
        targetFeatures = fpfh.computeFPFHFeatures(
            teaserTarget, normalSearchRadius, fpfhSearchRadius);
    }

    if (!sourceFeatures || !targetFeatures ||
        sourceFeatures->points.size() != teaserSource.size() ||
        targetFeatures->points.size() != teaserTarget.size()) {
        qWarning() << "TEASER feature count does not match the cloud - aborting "
                      "rather than matching on misaligned indices.";
        return vtkTrans;
    }

    qDebug() << "TEASER FPFH time:" << teaserTimer.restart() << "ms";

    teaser::Matcher matcher;
    // TEASER's matcher does the feature matching and the cross check (its
    // KD-trees are deterministic); its tuple test is replaced by the
    // fixed-seed one, because TEASER seeds that test with the clock.
    std::vector<std::pair<int, int>> correspondences = tupleTestFixedSeed(
        matcher.calculateCorrespondences(teaserSource, teaserTarget, *sourceFeatures,
                                         *targetFeatures,
                                         true,    // use absolute millimeter scale
                                         true,    // cross-check matches
                                         false,   // tuple test: done below, fixed seed
                                         0.95f),
        teaserSource, teaserTarget, 0.95f);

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

    // The default is CHAIN, which builds exactly max_clique.size() TIMs by
    // walking the clique cyclically in index order; COMPLETE builds all pairs,
    // so a clique of 100 gives the rotation solver 4,950 measurements instead
    // of 100. The chain is the worse 100 of those, too: the clique is sorted by
    // correspondence index, correspondence index follows pcl::VoxelGrid output
    // order, and that order is spatially sorted - index-adjacent points on
    // these clouds are 0.85 mm apart at the median against 26 mm for random
    // pairs. A sub-millimetre TIM cannot constrain a rotation at all, since its
    // residual is bounded by twice its own length and the inlier threshold is
    // 2 * noise_bound. O(k^2) on a clique of a few hundred is nothing next to
    // the FPFH and max-clique stages.
    params.rotation_tim_graph = teaser::RobustRegistrationSolver::
        INLIER_GRAPH_FORMULATION::COMPLETE;

    // Heuristic clique is much faster than exact clique for this first test.
    params.inlier_selection_mode =
        teaser::RobustRegistrationSolver::INLIER_SELECTION_MODE::PMC_HEU;
    params.max_clique_time_limit = 2.0;
    // One thread: with several threads the heuristic clique search can return
    // a different (equally large) clique from run to run, so identical inputs
    // gave different poses (AJAY lower: 0.59 mm vs 1.09 mm median residual,
    // same 19,007 CBCT crown points). The graphs here are small (tens to a
    // few hundred correspondences), so one thread costs nothing noticeable.
    params.max_clique_num_threads = 1;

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

// Each stage as PCL's IterativeClosestPointWithNormals runs it below.
const int kIcpIterations = 30;
const double kIcpTransformationEpsilon = 1e-9;
const unsigned int kIcpTrimMinCorrespondences = 200;

// PCL's float point transform (common/impl/transforms.hpp, Transformer::se3).
inline Eigen::Vector3f movePoint(const Eigen::Matrix4f& tf, const Eigen::Vector3f& p) {
    return Eigen::Vector3f(tf(0, 0) * p[0] + tf(0, 1) * p[1] + tf(0, 2) * p[2] + tf(0, 3),
                           tf(1, 0) * p[0] + tf(1, 1) * p[1] + tf(1, 2) * p[2] + tf(1, 3),
                           tf(2, 0) * p[0] + tf(2, 1) * p[1] + tf(2, 2) * p[2] + tf(2, 3));
}

// PCL 1.11 TransformationEstimationPointToPlaneLLS on (moved source point,
// target point with normal) pairs, in the given order.
Eigen::Matrix4f pointToPlaneStep(const std::vector<Eigen::Vector3f>& cur,
                                 const pcl::PointCloud<pcl::PointNormal>& tgt,
                                 const std::vector<std::pair<int, int>>& pairs) {
    using Matrix6d = Eigen::Matrix<double, 6, 6>;
    using Vector6d = Eigen::Matrix<double, 6, 1>;
    Matrix6d ATA = Matrix6d::Zero();
    Vector6d ATb = Vector6d::Zero();
    for (const auto& pr : pairs) {
        const Eigen::Vector3f& s = cur[static_cast<size_t>(pr.first)];
        const pcl::PointNormal& t = tgt[static_cast<size_t>(pr.second)];
        if (!std::isfinite(s[0]) || !std::isfinite(s[1]) || !std::isfinite(s[2]) || !std::isfinite(t.x) ||
            !std::isfinite(t.y) || !std::isfinite(t.z) || !std::isfinite(t.normal_x) ||
            !std::isfinite(t.normal_y) || !std::isfinite(t.normal_z)) {
            continue;
        }
        const float sx = s[0], sy = s[1], sz = s[2];
        const float dx = t.x, dy = t.y, dz = t.z;
        const float nx = t.normal_x, ny = t.normal_y, nz = t.normal_z;
        const double a = nz * sy - ny * sz;
        const double b = nx * sz - nz * sx;
        const double c = ny * sx - nx * sy;
        const double n3[3] = {nx, ny, nz};
        const double row[6] = {a, b, c, n3[0], n3[1], n3[2]};
        for (int i = 0; i < 6; ++i) {
            for (int j = i; j < 6; ++j) {
                ATA(i, j) += row[i] * row[j];
            }
        }
        const double d = nx * dx + ny * dy + nz * dz - nx * sx - ny * sy - nz * sz;
        for (int i = 0; i < 6; ++i) {
            ATb(i) += row[i] * d;
        }
    }
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < i; ++j) {
            ATA(i, j) = ATA(j, i);
        }
    }
    const Vector6d x = static_cast<Vector6d>(ATA.inverse() * ATb);
    const double alpha = x(0), beta = x(1), gamma = x(2);
    Eigen::Matrix4f T = Eigen::Matrix4f::Zero();
    T(0, 0) = static_cast<float>(std::cos(gamma) * std::cos(beta));
    T(0, 1) = static_cast<float>(-std::sin(gamma) * std::cos(alpha) + std::cos(gamma) * std::sin(beta) * std::sin(alpha));
    T(0, 2) = static_cast<float>(std::sin(gamma) * std::sin(alpha) + std::cos(gamma) * std::sin(beta) * std::cos(alpha));
    T(1, 0) = static_cast<float>(std::sin(gamma) * std::cos(beta));
    T(1, 1) = static_cast<float>(std::cos(gamma) * std::cos(alpha) + std::sin(gamma) * std::sin(beta) * std::sin(alpha));
    T(1, 2) = static_cast<float>(-std::cos(gamma) * std::sin(alpha) + std::sin(gamma) * std::sin(beta) * std::cos(alpha));
    T(2, 0) = static_cast<float>(-std::sin(beta));
    T(2, 1) = static_cast<float>(std::cos(beta) * std::sin(alpha));
    T(2, 2) = static_cast<float>(std::cos(beta) * std::cos(alpha));
    T(0, 3) = static_cast<float>(x(3));
    T(1, 3) = static_cast<float>(x(4));
    T(2, 3) = static_cast<float>(x(5));
    T(3, 3) = 1.0f;
    return T;
}

// One stage of the annealed trimmed ICP with the same math as PCL 1.11's
// IterativeClosestPointWithNormals as configured in performICPWithNormals:
// reciprocal nearest points within `gate`, CorrespondenceRejectorTrimmed (the
// closest floor(overlap * n), at least 200), point-to-plane LLS on the target
// normals, the source moved step by step in float, DefaultConvergenceCriteria
// (30 iterations, transformation epsilon 1e-9, absolute MSE 1e-12, relative
// MSE off). Two differences, both speed only: the KD-trees are built once per
// cloud - the reciprocal search asks the source tree, in the source's own
// frame, for the target point moved back by the current pose, which a rigid
// motion makes the same question - and the searches run in parallel. Equal
// distances at the trimming cut are ordered by source index. Returns false
// (pose unchanged) where PCL's ICP does not converge (< 3 correspondences).
bool fastIcpStage(const pcl::PointCloud<pcl::PointNormal>& src, const pcl::PointCloud<pcl::PointNormal>& tgt,
                  const pcl::KdTreeFLANN<pcl::PointNormal>& srcTree,
                  const pcl::KdTreeFLANN<pcl::PointNormal>& tgtTree, float gate, float overlap,
                  Eigen::Matrix4f& pose, double& fitness) {
    const int n = static_cast<int>(src.size());
    const double maxDistSqr = static_cast<double>(gate) * static_cast<double>(gate);
    Eigen::Matrix4f T = pose;  // PCL's final_transformation_
    std::vector<Eigen::Vector3f> cur(static_cast<size_t>(n));
    const bool identity = pose == Eigen::Matrix4f::Identity();
    for (int i = 0; i < n; ++i) {
        const Eigen::Vector3f p = src[static_cast<size_t>(i)].getVector3fMap();
        cur[static_cast<size_t>(i)] = identity ? p : movePoint(T, p);
    }
    std::vector<int> match(static_cast<size_t>(n), -1);
    std::vector<float> dist(static_cast<size_t>(n), 0.0f);
    std::vector<std::pair<int, int>> pairs;
    std::vector<std::pair<float, int>> order;
    double prevMse = std::numeric_limits<double>::max();
    int iterations = 0;
    while (true) {
        // Source -> target nearest point, then the reciprocal check.
        const Eigen::Matrix3f Rt = T.block<3, 3>(0, 0).transpose();
        const Eigen::Vector3f tt = T.block<3, 1>(0, 3);
#pragma omp parallel
        {
            std::vector<int> idx(1), idxBack(1);
            std::vector<float> sq(1), sqBack(1);
            pcl::PointNormal q, back;
#pragma omp for schedule(static)
            for (int i = 0; i < n; ++i) {
                const size_t si = static_cast<size_t>(i);
                match[si] = -1;
                q.x = cur[si][0];
                q.y = cur[si][1];
                q.z = cur[si][2];
                if (tgtTree.nearestKSearch(q, 1, idx, sq) <= 0 || sq[0] > maxDistSqr) {
                    continue;
                }
                const Eigen::Vector3f b = Rt * (tgt[static_cast<size_t>(idx[0])].getVector3fMap() - tt);
                back.x = b[0];
                back.y = b[1];
                back.z = b[2];
                if (srcTree.nearestKSearch(back, 1, idxBack, sqBack) <= 0 || sqBack[0] > maxDistSqr ||
                    idxBack[0] != i) {
                    continue;
                }
                match[si] = idx[0];
                dist[si] = sq[0];
            }
        }
        order.clear();
        for (int i = 0; i < n; ++i) {
            if (match[static_cast<size_t>(i)] >= 0) {
                order.emplace_back(dist[static_cast<size_t>(i)], i);
            }
        }
        // CorrespondenceRejectorTrimmed.
        const unsigned int keep = std::max(
            static_cast<unsigned int>(static_cast<int>(std::floor(overlap * static_cast<float>(order.size())))),
            kIcpTrimMinCorrespondences);
        if (keep < order.size()) {
            std::sort(order.begin(), order.end());
            order.resize(keep);
        }
        if (order.size() < 3) {
            return false;
        }
        pairs.clear();
        double mse = 0.0;
        for (const auto& o : order) {
            pairs.emplace_back(o.second, match[static_cast<size_t>(o.second)]);
            mse += o.first;
        }
        mse /= static_cast<double>(order.size());
        const Eigen::Matrix4f step = pointToPlaneStep(cur, tgt, pairs);
        for (auto& p : cur) {
            p = movePoint(step, p);
        }
        T = step * T;
        ++iterations;
        // DefaultConvergenceCriteria, in its order and arithmetic.
        if (iterations >= kIcpIterations) {
            break;
        }
        const double cosAngle = 0.5 * (step.coeff(0, 0) + step.coeff(1, 1) + step.coeff(2, 2) - 1);
        const double translationSqr = step.coeff(0, 3) * step.coeff(0, 3) + step.coeff(1, 3) * step.coeff(1, 3) +
                                      step.coeff(2, 3) * step.coeff(2, 3);
        if (cosAngle >= 1.0 - kIcpTransformationEpsilon && translationSqr <= kIcpTransformationEpsilon) {
            break;
        }
        if (std::abs(mse - prevMse) < 1e-12) {
            break;
        }
        prevMse = mse;
    }
    pose = T;
    // PCL's getFitnessScore(): mean squared distance from every moved source
    // point to its nearest target point (for the log only).
    std::vector<float> nearest(static_cast<size_t>(n), 0.0f);
#pragma omp parallel
    {
        std::vector<int> idx(1);
        std::vector<float> sq(1);
        pcl::PointNormal q;
#pragma omp for schedule(static)
        for (int i = 0; i < n; ++i) {
            const Eigen::Vector3f p = movePoint(T, src[static_cast<size_t>(i)].getVector3fMap());
            q.x = p[0];
            q.y = p[1];
            q.z = p[2];
            nearest[static_cast<size_t>(i)] = tgtTree.nearestKSearch(q, 1, idx, sq) > 0 ? sq[0] : 0.0f;
        }
    }
    double sum = 0.0;
    for (const float v : nearest) {
        sum += v;
    }
    fitness = n > 0 ? sum / n : std::numeric_limits<double>::max();
    return true;
}

}  // namespace

vtkSmartPointer<vtkMatrix4x4> RegistrationModel::performICPWithNormals(
    pcl::PointCloud<pcl::PointNormal>::Ptr coarseSourceNormals,
    pcl::PointCloud<pcl::PointNormal>::Ptr coarseTargetNormals,
    pcl::PointCloud<pcl::PointNormal>::Ptr fineSourceNormals,
    pcl::PointCloud<pcl::PointNormal>::Ptr fineTargetNormals,
    vtkSmartPointer<vtkMatrix4x4> ransacTransform, bool fast) {
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            pose(i, j) = static_cast<float>(ransacTransform->GetElement(i, j));
        }
    }

    // Fast path: one KD-tree per cloud, built when first needed.
    std::unique_ptr<pcl::KdTreeFLANN<pcl::PointNormal>> trees[4];
    auto treeOf = [&](int k, const pcl::PointCloud<pcl::PointNormal>::Ptr& cloud)
        -> const pcl::KdTreeFLANN<pcl::PointNormal>& {
        if (!trees[k]) {
            trees[k].reset(new pcl::KdTreeFLANN<pcl::PointNormal>());
            trees[k]->setInputCloud(cloud);
        }
        return *trees[k];
    };

    qDebug() << "=== Annealed trimmed ICP ===" << (fast ? "(one tree per cloud, parallel searches)" : "(PCL)");
    for (const IcpStage& stage : kIcpSchedule) {
        pcl::PointCloud<pcl::PointNormal>::Ptr src =
            stage.useFine ? fineSourceNormals : coarseSourceNormals;
        pcl::PointCloud<pcl::PointNormal>::Ptr tgt =
            stage.useFine ? fineTargetNormals : coarseTargetNormals;
        if (!src || !tgt || src->empty() || tgt->empty()) {
            continue;
        }

        if (fast) {
            const int k = stage.useFine ? 2 : 0;
            double fitness = 0.0;
            if (!fastIcpStage(*src, *tgt, treeOf(k, src), treeOf(k + 1, tgt), stage.gate, stage.overlap, pose,
                              fitness)) {
                qWarning() << "  gate" << stage.gate << "did not converge - keeping the previous pose";
                continue;
            }
            qDebug() << "  gate" << stage.gate << "overlap" << stage.overlap
                     << (stage.useFine ? "fine" : "coarse") << "-> fitness" << fitness;
            continue;
        }

        pcl::IterativeClosestPointWithNormals<pcl::PointNormal, pcl::PointNormal>
            icp;
        icp.setInputSource(src);
        icp.setInputTarget(tgt);
        icp.setMaxCorrespondenceDistance(stage.gate);
        icp.setMaximumIterations(kIcpIterations);
        icp.setUseReciprocalCorrespondences(true);
        icp.setTransformationEpsilon(kIcpTransformationEpsilon);

        pcl::registration::CorrespondenceRejectorTrimmed::Ptr trim(
            new pcl::registration::CorrespondenceRejectorTrimmed);
        trim->setOverlapRatio(stage.overlap);
        trim->setMinCorrespondences(kIcpTrimMinCorrespondences);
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

// T followed by a turn of `deg` about `axis` through `pivot` (target frame).
Eigen::Matrix4f turnAbout(const Eigen::Matrix4f& T, const Eigen::Vector3f& axis,
                          const Eigen::Vector3f& pivot, float deg) {
    const Eigen::Matrix3f R =
        Eigen::AngleAxisf(deg * 3.14159265f / 180.0f, axis.normalized()).toRotationMatrix();
    Eigen::Matrix4f D = Eigen::Matrix4f::Identity();
    D.block<3, 3>(0, 0) = R;
    D.block<3, 1>(0, 3) = pivot - R * pivot;
    return D * T;
}

// T followed by a shift `d` (target frame).
Eigen::Matrix4f shiftBy(const Eigen::Matrix4f& T, const Eigen::Vector3f& d) {
    Eigen::Matrix4f D = Eigen::Matrix4f::Identity();
    D.block<3, 1>(0, 3) = d;
    return D * T;
}

// ICP from `guess`, then the median distance from each target point (CBCT
// crown tops) to the placed source (STL crowns), and the share within 0.5 mm.
// The median ignores the parts either side lacks, unlike a mean fitness.
float refineAndScore(const pcl::PointCloud<pcl::PointXYZ>::Ptr& source,
                     const pcl::PointCloud<pcl::PointXYZ>::Ptr& target,
                     const Eigen::Matrix4f& guess, Eigen::Matrix4f& refined,
                     float& within05, int iterations = 30) {
    refined = guess;
    within05 = 0.0f;
    if (!source || !target || source->empty() || target->empty()) {
        return std::numeric_limits<float>::max();
    }
    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    icp.setInputSource(source);
    icp.setInputTarget(target);
    icp.setMaxCorrespondenceDistance(4.0);
    icp.setMaximumIterations(iterations);
    icp.setUseReciprocalCorrespondences(true);
    icp.setTransformationEpsilon(1e-6);
    pcl::PointCloud<pcl::PointXYZ> aligned;
    icp.align(aligned, guess);
    if (icp.hasConverged()) {
        refined = icp.getFinalTransformation();
    }
    pcl::PointCloud<pcl::PointXYZ>::Ptr placed(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::transformPointCloud(*source, *placed, refined);
    pcl::search::KdTree<pcl::PointXYZ> tree;
    tree.setInputCloud(placed);
    std::vector<float> d;
    d.reserve(target->size());
    std::vector<int> idx(1);
    std::vector<float> sq(1);
    for (const auto& p : target->points) {
        if (tree.nearestKSearch(p, 1, idx, sq) > 0) {
            d.push_back(std::sqrt(sq[0]));
        }
    }
    if (d.empty()) {
        return std::numeric_limits<float>::max();
    }
    // ("near" is a Windows macro, hence the longer name.)
    size_t closeCount = 0;
    for (const float v : d) {
        closeCount += v < 0.5f ? 1 : 0;
    }
    within05 = static_cast<float>(closeCount) / static_cast<float>(d.size());
    std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
    return d[d.size() / 2];
}

// The largest distance between where poses A and B put seven points around
// `centre` (the centre and +-30 mm along each axis), which spans an arch.
float apartMm(const Eigen::Matrix4f& A, const Eigen::Matrix4f& B, const Eigen::Vector3f& centre) {
    float worst = 0.0f;
    for (int k = 0; k < 7; ++k) {
        Eigen::Vector3f p = centre;
        if (k > 0) {
            p[(k - 1) / 2] += (k % 2 != 0) ? 30.0f : -30.0f;
        }
        const Eigen::Vector3f d = (A.block<3, 3>(0, 0) * p + A.block<3, 1>(0, 3)) -
                                  (B.block<3, 3>(0, 0) * p + B.block<3, 1>(0, 3));
        worst = std::max(worst, d.norm());
    }
    return worst;
}

// Euclidean distance (mm) from every node of a grid to the nearest node that
// holds an STL crown point (Felzenszwalb-Huttenlocher, exact on the grid),
// sampled trilinearly together with its gradient. Stage 4b fits on it: no
// nearest-point search per point and step.
struct DistanceMap {
    Eigen::Vector3f lo = Eigen::Vector3f::Zero();
    float h = 0.5f;
    int nx = 0, ny = 0, nz = 0;
    std::vector<float> d;

    size_t at(int x, int y, int z) const {
        return (static_cast<size_t>(z) * static_cast<size_t>(ny) + static_cast<size_t>(y)) *
                   static_cast<size_t>(nx) + static_cast<size_t>(x);
    }

    // One line of squared distances (in voxels), in place.
    static void line(float* base, size_t stride, int n, std::vector<double>& f, std::vector<double>& out,
                     std::vector<int>& v, std::vector<double>& z) {
        for (int i = 0; i < n; ++i) {
            f[static_cast<size_t>(i)] = base[static_cast<size_t>(i) * stride];
        }
        int k = 0;
        v[0] = 0;
        z[0] = -std::numeric_limits<double>::infinity();
        z[1] = std::numeric_limits<double>::infinity();
        for (int q = 1; q < n; ++q) {
            auto cut = [&](int r) {
                return ((f[static_cast<size_t>(q)] + static_cast<double>(q) * q) -
                        (f[static_cast<size_t>(r)] + static_cast<double>(r) * r)) /
                       (2.0 * q - 2.0 * r);
            };
            double s = cut(v[static_cast<size_t>(k)]);
            while (s <= z[static_cast<size_t>(k)]) {
                --k;
                s = cut(v[static_cast<size_t>(k)]);
            }
            ++k;
            v[static_cast<size_t>(k)] = q;
            z[static_cast<size_t>(k)] = s;
            z[static_cast<size_t>(k) + 1] = std::numeric_limits<double>::infinity();
        }
        k = 0;
        for (int q = 0; q < n; ++q) {
            while (z[static_cast<size_t>(k) + 1] < q) {
                ++k;
            }
            const double dq = static_cast<double>(q - v[static_cast<size_t>(k)]);
            out[static_cast<size_t>(q)] = dq * dq + f[static_cast<size_t>(v[static_cast<size_t>(k)])];
        }
        for (int i = 0; i < n; ++i) {
            base[static_cast<size_t>(i) * stride] = static_cast<float>(out[static_cast<size_t>(i)]);
        }
    }

    bool build(const pcl::PointCloud<pcl::PointXYZ>& pts, float voxel, float margin) {
        Eigen::Vector3f mn = Eigen::Vector3f::Constant(std::numeric_limits<float>::max());
        Eigen::Vector3f mx = -mn;
        for (const auto& p : pts.points) {
            const Eigen::Vector3f v = p.getVector3fMap();
            if (v.allFinite()) {
                mn = mn.cwiseMin(v);
                mx = mx.cwiseMax(v);
            }
        }
        if (voxel <= 0.0f || !(mn.array() <= mx.array()).all()) {
            return false;
        }
        h = voxel;
        lo = mn - Eigen::Vector3f::Constant(margin);
        const Eigen::Vector3f ext = mx - mn + Eigen::Vector3f::Constant(2.0f * margin);
        nx = static_cast<int>(std::ceil(ext.x() / h)) + 1;
        ny = static_cast<int>(std::ceil(ext.y() / h)) + 1;
        nz = static_cast<int>(std::ceil(ext.z() / h)) + 1;
        const size_t total = static_cast<size_t>(nx) * static_cast<size_t>(ny) * static_cast<size_t>(nz);
        if (total > static_cast<size_t>(64) * 1024 * 1024) {
            return false;  // > 256 MB: not a crown crop
        }
        d.assign(total, 1.0e10f);
        for (const auto& p : pts.points) {
            const Eigen::Vector3f v = (p.getVector3fMap() - lo) / h;
            if (!v.allFinite()) {
                continue;
            }
            const int x = static_cast<int>(std::lround(v.x()));
            const int y = static_cast<int>(std::lround(v.y()));
            const int z = static_cast<int>(std::lround(v.z()));
            if (x >= 0 && y >= 0 && z >= 0 && x < nx && y < ny && z < nz) {
                d[at(x, y, z)] = 0.0f;
            }
        }
        const int dims[3] = {nx, ny, nz};
        const size_t strides[3] = {1, static_cast<size_t>(nx), static_cast<size_t>(nx) * static_cast<size_t>(ny)};
        for (int axis = 0; axis < 3; ++axis) {
            const int n = dims[axis];
            const int u = dims[(axis + 1) % 3], w = dims[(axis + 2) % 3];
            const size_t su = strides[(axis + 1) % 3], sw = strides[(axis + 2) % 3];
            const int lines = u * w;
#pragma omp parallel
            {
                std::vector<double> f(static_cast<size_t>(n)), out(static_cast<size_t>(n));
                std::vector<double> z(static_cast<size_t>(n) + 1);
                std::vector<int> v(static_cast<size_t>(n));
#pragma omp for schedule(static)
                for (int L = 0; L < lines; ++L) {
                    const size_t start = static_cast<size_t>(L % u) * su + static_cast<size_t>(L / u) * sw;
                    line(d.data() + start, strides[axis], n, f, out, v, z);
                }
            }
        }
        const int count = static_cast<int>(total);
#pragma omp parallel for schedule(static)
        for (int i = 0; i < count; ++i) {
            d[static_cast<size_t>(i)] = std::sqrt(d[static_cast<size_t>(i)]) * h;
        }
        return true;
    }

    // Trilinear distance and its gradient at p; false outside the grid.
    bool sample(const Eigen::Vector3f& p, float& dist, Eigen::Vector3f& grad) const {
        const float fx = (p.x() - lo.x()) / h, fy = (p.y() - lo.y()) / h, fz = (p.z() - lo.z()) / h;
        if (!(fx >= 0.0f && fy >= 0.0f && fz >= 0.0f && fx < nx - 1 && fy < ny - 1 && fz < nz - 1)) {
            return false;
        }
        const int x = static_cast<int>(fx), y = static_cast<int>(fy), z = static_cast<int>(fz);
        const float tx = fx - x, ty = fy - y, tz = fz - z;
        const size_t sy = static_cast<size_t>(nx), sz = static_cast<size_t>(nx) * static_cast<size_t>(ny);
        const size_t i0 = at(x, y, z);
        const float c000 = d[i0], c100 = d[i0 + 1], c010 = d[i0 + sy], c110 = d[i0 + sy + 1];
        const float c001 = d[i0 + sz], c101 = d[i0 + sz + 1], c011 = d[i0 + sz + sy], c111 = d[i0 + sz + sy + 1];
        const float c00 = c000 + (c100 - c000) * tx, c10 = c010 + (c110 - c010) * tx;
        const float c01 = c001 + (c101 - c001) * tx, c11 = c011 + (c111 - c011) * tx;
        const float c0 = c00 + (c10 - c00) * ty, c1 = c01 + (c11 - c01) * ty;
        dist = c0 + (c1 - c0) * tz;
        grad.x() = ((c100 - c000) * (1 - ty) * (1 - tz) + (c110 - c010) * ty * (1 - tz) +
                    (c101 - c001) * (1 - ty) * tz + (c111 - c011) * ty * tz) / h;
        grad.y() = ((c010 - c000) * (1 - tx) * (1 - tz) + (c110 - c100) * tx * (1 - tz) +
                    (c011 - c001) * (1 - tx) * tz + (c111 - c101) * tx * tz) / h;
        grad.z() = (c1 - c0) / h;
        return true;
    }
};

// The CBCT points Q (CBCT frame) pulled onto the distance map of the STL
// crowns from `start` (STL -> CBCT): Gauss-Newton on the map distance of the
// closest keepShare of the points that lie on the map, the points moved into
// the STL frame and turned about their centroid, steps capped at 10 deg and
// 5 mm. Returns the pose STL -> CBCT.
Eigen::Matrix4f fitToMap(const DistanceMap& map, const std::vector<Eigen::Vector3f>& Q, const Eigen::Matrix4f& start,
                         int iterations, float keepShare) {
    Eigen::Matrix3f Ri = start.block<3, 3>(0, 0).transpose();
    Eigen::Vector3f ti = -Ri * start.block<3, 1>(0, 3);
    const size_t n = Q.size();
    std::vector<Eigen::Vector3f> P(n), G(n);
    std::vector<float> D(n), onMap;
    std::vector<char> ok(n, 0);
    const double maxTurn = 10.0 * 3.14159265358979 / 180.0, maxMove = 5.0;
    for (int it = 0; it < iterations; ++it) {
        onMap.clear();
        Eigen::Vector3f c = Eigen::Vector3f::Zero();
        for (size_t i = 0; i < n; ++i) {
            P[i] = Ri * Q[i] + ti;
            ok[i] = map.sample(P[i], D[i], G[i]) ? 1 : 0;
            if (ok[i] != 0) {
                onMap.push_back(D[i]);
                c += P[i];
            }
        }
        if (onMap.size() < std::max<size_t>(30, n / 4)) {
            break;
        }
        c /= static_cast<float>(onMap.size());
        const size_t k = static_cast<size_t>(std::floor(keepShare * static_cast<float>(onMap.size() - 1)));
        std::nth_element(onMap.begin(), onMap.begin() + static_cast<std::ptrdiff_t>(k), onMap.end());
        const float cut = onMap[k];
        Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
        for (size_t i = 0; i < n; ++i) {
            if (ok[i] == 0 || D[i] > cut) {
                continue;
            }
            const Eigen::Vector3d g = G[i].cast<double>();
            const Eigen::Vector3d p = (P[i] - c).cast<double>();
            Eigen::Matrix<double, 6, 1> J;
            J << p.cross(g), g;
            A.noalias() += J * J.transpose();
            b.noalias() += J * static_cast<double>(D[i]);
        }
        A.diagonal().array() += 1e-9 + 1e-6 * A.diagonal().array();
        const Eigen::Matrix<double, 6, 1> x = A.ldlt().solve(-b);
        Eigen::Vector3d w = x.head<3>(), v = x.tail<3>();
        if (!w.allFinite() || !v.allFinite()) {
            break;
        }
        if (w.norm() > maxTurn) {
            w *= maxTurn / w.norm();
        }
        if (v.norm() > maxMove) {
            v *= maxMove / v.norm();
        }
        const double ang = w.norm();
        Eigen::Matrix3d turn = Eigen::Matrix3d::Identity();
        if (ang > 1e-12) {
            turn = Eigen::AngleAxisd(ang, w / ang).toRotationMatrix();
        }
        const Eigen::Matrix3f dR = turn.cast<float>();
        Ri = dR * Ri;
        ti = dR * (ti - c) + c + v.cast<float>();
        if (ang < 1e-6 && v.norm() < 1e-4) {
            break;
        }
    }
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3, 3>(0, 0) = Ri.transpose();
    T.block<3, 1>(0, 3) = -(Ri.transpose() * ti);
    return T;
}

// Median distance from the CBCT points Q (CBCT frame) to the nearest STL crown
// point (`tree`, STL frame) at pose T (STL -> CBCT), as the residual report
// measures it, and the share within 0.5 mm.
float exactScore(const pcl::KdTreeFLANN<pcl::PointXYZ>& tree, const std::vector<Eigen::Vector3f>& Q,
                 const Eigen::Matrix4f& T, float& within05) {
    const Eigen::Matrix3f Rt = T.block<3, 3>(0, 0).transpose();
    const Eigen::Vector3f t = T.block<3, 1>(0, 3);
    std::vector<float> d;
    d.reserve(Q.size());
    std::vector<int> idx(1);
    std::vector<float> sq(1);
    pcl::PointXYZ p;
    size_t closeCount = 0;
    for (const auto& q : Q) {
        const Eigen::Vector3f b = Rt * (q - t);
        p.x = b.x();
        p.y = b.y();
        p.z = b.z();
        if (tree.nearestKSearch(p, 1, idx, sq) > 0) {
            const float v = std::sqrt(sq[0]);
            d.push_back(v);
            closeCount += v < 0.5f ? 1 : 0;
        }
    }
    within05 = 0.0f;
    if (d.empty()) {
        return std::numeric_limits<float>::max();
    }
    within05 = static_cast<float>(closeCount) / static_cast<float>(d.size());
    std::nth_element(d.begin(), d.begin() + static_cast<std::ptrdiff_t>(d.size() / 2), d.end());
    return d[d.size() / 2];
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

// The points within depthMm below the local top of the crowns: the highest
// point within radiusMm in the occlusal plane, along `up` (gums -> cusps). The
// same rule picks the CBCT crown tops (aicrowns.cpp). An unknown axis (all
// zeros) returns the input unchanged.
static pcl::PointCloud<pcl::PointXYZ>::Ptr keepCrownTops(
    const pcl::PointCloud<pcl::PointXYZ>& in, const double up[3], double depthMm,
    double radiusMm) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr out(new pcl::PointCloud<pcl::PointXYZ>());
    Eigen::Vector3d u(up[0], up[1], up[2]);
    if (u.norm() < 0.5 || in.empty()) {
        *out = in;
        return out;
    }
    u.normalize();
    const Eigen::Vector3d helper =
        std::fabs(u.x()) < 0.9 ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
    const Eigen::Vector3d e1 = u.cross(helper).normalized();
    const Eigen::Vector3d e2 = u.cross(e1);
    const size_t n = in.size();
    std::vector<double> pu(n), pv(n), ph(n);
    double umin = 1e300, vmin = 1e300, umax = -1e300, vmax = -1e300;
    for (size_t i = 0; i < n; ++i) {
        const Eigen::Vector3d p(in[i].x, in[i].y, in[i].z);
        pu[i] = p.dot(e1);
        pv[i] = p.dot(e2);
        ph[i] = p.dot(u);
        umin = std::min(umin, pu[i]);
        umax = std::max(umax, pu[i]);
        vmin = std::min(vmin, pv[i]);
        vmax = std::max(vmax, pv[i]);
    }
    const double cell = 0.5;
    const int nu = static_cast<int>(std::floor((umax - umin) / cell)) + 1;
    const int nv = static_cast<int>(std::floor((vmax - vmin) / cell)) + 1;
    std::vector<double> top(static_cast<size_t>(nu) * nv, -1e300);
    std::vector<size_t> cellOf(n);
    for (size_t i = 0; i < n; ++i) {
        const int a = std::clamp(static_cast<int>(std::floor((pu[i] - umin) / cell)), 0, nu - 1);
        const int b = std::clamp(static_cast<int>(std::floor((pv[i] - vmin) / cell)), 0, nv - 1);
        cellOf[i] = static_cast<size_t>(b) * nu + a;
        top[cellOf[i]] = std::max(top[cellOf[i]], ph[i]);
    }
    const int R = static_cast<int>(std::ceil(radiusMm / cell));
    std::vector<double> env(top.size(), -1e300);
    for (int b = 0; b < nv; ++b) {
        for (int a = 0; a < nu; ++a) {
            double m = -1e300;
            for (int db = -R; db <= R; ++db) {
                for (int da = -R; da <= R; ++da) {
                    const int aa = a + da, bb = b + db;
                    if (aa >= 0 && aa < nu && bb >= 0 && bb < nv &&
                        (da * da + db * db) * cell * cell <= radiusMm * radiusMm) {
                        m = std::max(m, top[static_cast<size_t>(bb) * nu + aa]);
                    }
                }
            }
            env[static_cast<size_t>(b) * nu + a] = m;
        }
    }
    for (size_t i = 0; i < n; ++i) {
        if (ph[i] >= env[cellOf[i]] - depthMm) {
            out->push_back(in[i]);
        }
    }
    return out;
}

RegistrationModel::PreparedSource RegistrationModel::prepareSource(
    vtkSmartPointer<vtkPolyData> sourceStl,
    const ImageRegistration::RegistrationSettings& settings) {
    PreparedSource out;
    vtkSmartPointer<vtkPolyData> croppedSourceMesh =
        cropStlInVtk(sourceStl, settings.crownCrop, out.occlusalUp, &out.report);
    qDebug().noquote() << "Stage 3 STL crop [" +
                              QString::fromStdString(out.report.method) + "]:"
                       << QString::fromStdString(out.report.summary);

    out.cloud = convertVtkToPcl(croppedSourceMesh);
    saveDiagnosticPointCloud(buildDiagnosticPath("new_cropped_source.ply").toStdString(),
                             *out.cloud);

    // The same part of each crown as the CBCT crown tops: the top
    // crownDepthMm under the local cusp envelope, along the STL's own
    // occlusal-up. Skipped when the levelling found no axis.
    if (settings.crowns.trimStlToCrownTops && !out.cloud->points.empty()) {
        const size_t before = out.cloud->size();
        pcl::PointCloud<pcl::PointXYZ>::Ptr trimmed = keepCrownTops(
            *out.cloud, out.occlusalUp, settings.crowns.crownDepthMm,
            settings.crowns.topRadiusMm);
        if (trimmed->size() >= 100 && trimmed->size() < before) {
            out.cloud = trimmed;
            out.report.summary += "; trimmed to the top " +
                                  std::to_string(static_cast<int>(settings.crowns.crownDepthMm)) +
                                  " mm: " + std::to_string(out.cloud->size()) + " of " +
                                  std::to_string(before) + " points";
            saveDiagnosticPointCloud(buildDiagnosticPath("trimmed_source.ply").toStdString(),
                                     *out.cloud);
        }
        qDebug() << "Stage 3: STL crowns trimmed to the crown tops:" << static_cast<int>(before)
                 << "->" << static_cast<int>(out.cloud->size());
    }
    return out;
}

ImageRegistration::RegistrationResult RegistrationModel::computeTransform(
    vtkSmartPointer<vtkPolyData> sourceStl,
    vtkSmartPointer<vtkPolyData> targetTeeth,
    vtkSmartPointer<vtkPolyData> targetEntireJaw, bool teethFromLabels,
    const ImageRegistration::RegistrationSettings& settings,
    const PreparedSource* prepared) {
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
    const PreparedSource own = prepared != nullptr ? PreparedSource() : prepareSource(sourceStl, settings);
    const PreparedSource& ps = prepared != nullptr ? *prepared : own;
    pcl::PointCloud<pcl::PointXYZ>::Ptr croppedSource = ps.cloud;
    const double* stlOcclusalUp = ps.occlusalUp;
    const CrownCropReport& crownReport = ps.report;

    if (!croppedSource || croppedSource->points.empty()) {
        result.message = "STL crop produced no points.";
        return result;
    }

    // ---------- Stage 4: coarse alignment ----------
    const float voxelLeafSize = static_cast<float>(settings.teaserVoxelMm);
    const float normalRadius = 2.0f;
    const float featureRadius = 4.5f;

    qDebug() << "Stage 4: downsampling" << stepTimer.restart();
    auto sourceDown = downsampleCloud(croppedSource, voxelLeafSize);
    auto targetDown = downsampleCloud(coarseTarget, voxelLeafSize);
    saveDiagnosticPointCloud(diagnosticPath("down_source.ply"), *sourceDown);
    saveDiagnosticPointCloud(diagnosticPath("down_target.ply"), *targetDown);

    // Resolved before the solve rather than after it: the occlusal axis is an
    // INPUT to TEASER's feature stage now - it is what orients both clouds'
    // normals by one shared rule - as well as the sanity check on its answer
    // that it already was.
    const Eigen::Vector3f cbctUp(static_cast<float>(settings.occlusalUpWorld[0]),
                                 static_cast<float>(settings.occlusalUpWorld[1]),
                                 static_cast<float>(settings.occlusalUpWorld[2]));
    const Eigen::Vector3f stlUp(static_cast<float>(stlOcclusalUp[0]),
                                static_cast<float>(stlOcclusalUp[1]),
                                static_cast<float>(stlOcclusalUp[2]));
    const bool haveOcclusalUp = cbctUp.norm() > 0.5f && stlUp.norm() > 0.5f;

    qDebug() << "Stage 4: TEASER++" << stepTimer.restart();
    vtkSmartPointer<vtkMatrix4x4> teaserMatrix =
        performTEASER(sourceDown, targetDown, normalRadius, featureRadius, 2.5,
                      stlUp, cbctUp);

    Eigen::Matrix4f teaserPose = Eigen::Matrix4f::Identity();
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            teaserPose(i, j) = static_cast<float>(teaserMatrix->GetElement(i, j));
        }
    }

    std::vector<Eigen::Matrix4f> candidates;
    std::vector<QString> candidateNames;
    ArchFrame dstFrame;
    bool haveFrames = false;

    if (haveOcclusalUp) {
        // Both of these have the occlusal direction right by construction, so
        // the flipped-arch pose is not in the search space at all. Only the
        // anterior/posterior sign is in question, and that is settled by score
        // rather than guessed.
        const ArchFrame srcFrame = computeArchFrame(*sourceDown, stlUp);
        dstFrame = computeArchFrame(*targetDown, cbctUp);
        haveFrames = true;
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

    // Multi-start: around every candidate, turns about the occlusal axis and
    // shifts in the occlusal plane. A rough pose a few mm or degrees off (too
    // few TEASER correspondences, an arch frame skewed by a partial crop)
    // otherwise leaves ICP in a nearby wrong minimum: one AJAY lower input
    // gave 0.59, 1.09 and 1.22 mm median residuals. Each start is refined by
    // ICP on 1 mm clouds and scored on the CBCT crown tops. The grid is
    // settings.multiStart (dense, every combination, by default).
    const ImageRegistration::RegistrationSettings::MultiStart& ms = settings.multiStart;
    auto gridSteps = [](double maxV, double step) {
        std::vector<float> v;
        const int k = step > 0.0 ? static_cast<int>(std::floor(maxV / step + 1e-9)) : 0;
        for (int i = -k; i <= k; ++i) {
            v.push_back(static_cast<float>(i * step));
        }
        return v;
    };
    std::vector<Eigen::Matrix4f> starts;
    std::vector<QString> startNames;
    for (size_t c = 0; c < candidates.size(); ++c) {
        if (haveFrames && ms.dense) {
            // Every combination; the candidate itself is the all-zero one.
            for (const float deg : gridSteps(ms.turnMaxDeg, ms.turnStepDeg)) {
                const Eigen::Matrix4f turned =
                    deg == 0.0f ? candidates[c]
                                : turnAbout(candidates[c], dstFrame.axisZ, dstFrame.centroid, deg);
                for (const float along : gridSteps(ms.alongMaxMm, ms.alongStepMm)) {
                    for (const float across : gridSteps(ms.acrossMaxMm, ms.acrossStepMm)) {
                        starts.push_back(along == 0.0f && across == 0.0f
                                             ? turned
                                             : shiftBy(turned, dstFrame.axisX * along + dstFrame.axisY * across));
                        startNames.push_back(candidateNames[c] +
                                             QString(" turned %1 deg, shifted %2 mm along, %3 mm across")
                                                 .arg(deg)
                                                 .arg(along)
                                                 .arg(across));
                    }
                }
            }
            continue;
        }
        // The grid before 2026-11-27: each direction alone.
        starts.push_back(candidates[c]);
        startNames.push_back(candidateNames[c]);
        if (!haveFrames) {
            continue;
        }
        for (const float deg : {-8.0f, -4.0f, 4.0f, 8.0f}) {
            starts.push_back(turnAbout(candidates[c], dstFrame.axisZ, dstFrame.centroid, deg));
            startNames.push_back(candidateNames[c] + QString(" turned %1 deg").arg(deg));
        }
        for (const float mm : {-3.0f, 3.0f}) {
            starts.push_back(shiftBy(candidates[c], dstFrame.axisX * mm));
            startNames.push_back(candidateNames[c] + QString(" shifted %1 mm along").arg(mm));
            starts.push_back(shiftBy(candidates[c], dstFrame.axisY * mm));
            startNames.push_back(candidateNames[c] + QString(" shifted %1 mm across").arg(mm));
        }
    }
    pcl::PointCloud<pcl::PointXYZ>::Ptr sourceStart = downsampleCloud(croppedSource, 1.0f);
    pcl::PointCloud<pcl::PointXYZ>::Ptr targetStart = downsampleCloud(coarseTarget, 1.0f);
    Eigen::Matrix4f bestPose = teaserPose;
    float bestScore = std::numeric_limits<float>::max();
    float bestWithin = 0.0f;
    QString bestName = "teaser";
    // The starts are independent (each has its own ICP and KD-trees and only
    // reads the shared clouds), so they run in parallel; every choice is then
    // made in start order, so the result does not depend on the threads.
    const int nStarts = static_cast<int>(starts.size());
    std::vector<int> finalists(starts.size());
    std::iota(finalists.begin(), finalists.end(), 0);
    if (ms.dense && ms.screenIterations > 0 && ms.screenKeep > 0 && nStarts > ms.screenKeep) {
        // Screening: a short ICP from every start; the best screenKeep (by
        // median, then the share within 0.5 mm, then start order) go on.
        std::vector<float> sScore(starts.size()), sWithin(starts.size(), 0.0f);
#pragma omp parallel for schedule(dynamic, 1)
        for (int s = 0; s < nStarts; ++s) {
            Eigen::Matrix4f r;
            sScore[static_cast<size_t>(s)] =
                refineAndScore(sourceStart, targetStart, starts[static_cast<size_t>(s)], r,
                               sWithin[static_cast<size_t>(s)], ms.screenIterations);
        }
        std::stable_sort(finalists.begin(), finalists.end(), [&](int a, int b) {
            const size_t ia = static_cast<size_t>(a), ib = static_cast<size_t>(b);
            if (sScore[ia] != sScore[ib]) {
                return sScore[ia] < sScore[ib];
            }
            if (sWithin[ia] != sWithin[ib]) {
                return sWithin[ia] > sWithin[ib];
            }
            return a < b;
        });
        finalists.resize(static_cast<size_t>(ms.screenKeep));
        std::sort(finalists.begin(), finalists.end());  // back to start order
        qDebug() << "Stage 4 screening:" << nStarts << "starts," << ms.screenIterations
                 << "ICP iterations each; the best" << ms.screenKeep << "refined fully";
    }
    // The full refinement and score of the finalists; the winner in start
    // order with the same rule as always.
    const int nFinal = static_cast<int>(finalists.size());
    std::vector<Eigen::Matrix4f> refinedAll(finalists.size());
    std::vector<float> scoreAll(finalists.size()), withinAll(finalists.size(), 0.0f);
#pragma omp parallel for schedule(dynamic, 1)
    for (int f = 0; f < nFinal; ++f) {
        const size_t s = static_cast<size_t>(finalists[static_cast<size_t>(f)]);
        refinedAll[static_cast<size_t>(f)] = starts[s];
        scoreAll[static_cast<size_t>(f)] =
            refineAndScore(sourceStart, targetStart, starts[s], refinedAll[static_cast<size_t>(f)],
                           withinAll[static_cast<size_t>(f)]);
    }
    int bestF = -1;
    for (int f = 0; f < nFinal; ++f) {
        const size_t i = static_cast<size_t>(f);
        const float score = scoreAll[i], within = withinAll[i];
        if (score < bestScore - 1e-4f || (std::fabs(score - bestScore) <= 1e-4f && within > bestWithin)) {
            bestScore = score;
            bestWithin = within;
            bestPose = refinedAll[i];
            bestName = startNames[static_cast<size_t>(finalists[i])];
            bestF = f;
        }
    }
    qDebug().noquote() << "Stage 4:" << nStarts << "starts; chose" << bestName
                       << "- median" << bestScore << "mm," << 100.0f * bestWithin << "% within 0.5 mm";

    // Poses are compared by where they put seven points around the STL crowns
    // (the centre and +-30 mm along each axis).
    Eigen::Vector3f centre = Eigen::Vector3f::Zero();
    for (const auto& p : sourceStart->points) {
        centre += p.getVector3fMap();
    }
    centre /= static_cast<float>(std::max<size_t>(1, sourceStart->size()));
    auto apart = [&centre](const Eigen::Matrix4f& A, const Eigen::Matrix4f& B) { return apartMm(A, B, centre); };

    // How clear the choice was: the best finalist that ends more than 1 mm
    // from the chosen pose.
    if (bestF >= 0 && !sourceStart->empty()) {
        int runner = -1;
        for (int f = 0; f < nFinal; ++f) {
            const size_t i = static_cast<size_t>(f);
            if (f == bestF || apart(refinedAll[i], bestPose) <= 1.0f) {
                continue;
            }
            if (runner < 0 || scoreAll[i] < scoreAll[static_cast<size_t>(runner)] - 1e-4f) {
                runner = f;
            }
        }
        if (runner >= 0) {
            const size_t i = static_cast<size_t>(runner);
            qDebug().noquote() << "Stage 4 runner-up" << apart(refinedAll[i], bestPose) << "mm away:"
                               << startNames[static_cast<size_t>(finalists[i])] << "- median" << scoreAll[i]
                               << "mm," << 100.0f * withinAll[i] << "% within 0.5 mm";
        } else {
            qDebug() << "Stage 4: every finalist ends within 1 mm of the chosen pose.";
        }
    }

    // ---------- Stage 4b: wide search ----------
    // The Stage 4 fit and the best distinct fits of a search all round the
    // occlusal axis, on a distance map of the STL crowns, each go through
    // Stage 5 + 6; the lowest final median residual wins
    // (RegistrationSettings::WideSearch).
    qDebug() << "Stage 4b: wide search" << stepTimer.restart();
    struct Entrant {
        Eigen::Matrix4f start;
        std::string name;
        float median = 0.0f, within = 0.0f;  // at the start: CBCT points (1 mm) -> STL crowns
    };
    std::vector<Entrant> entrants;
    const ImageRegistration::RegistrationSettings::WideSearch& ws = settings.wideSearch;
    int nWide = 0;
    {
        pcl::KdTreeFLANN<pcl::PointXYZ> crownTree;
        crownTree.setInputCloud(croppedSource);
        std::vector<Eigen::Vector3f> Q;
        Q.reserve(targetStart->size());
        for (const auto& p : targetStart->points) {
            if (p.getVector3fMap().allFinite()) {
                Q.push_back(p.getVector3fMap());
            }
        }
        Entrant stage4{bestPose, "the Stage 4 fit"};
        stage4.median = exactScore(crownTree, Q, bestPose, stage4.within);
        entrants.push_back(stage4);

        DistanceMap map;
        if (ws.enabled && haveFrames && Q.size() >= 30 &&
            map.build(*croppedSource, static_cast<float>(ws.mapVoxelMm), static_cast<float>(ws.mapMarginMm))) {
            Eigen::Vector3f cQ = Eigen::Vector3f::Zero(), cS = Eigen::Vector3f::Zero();
            for (const auto& q : Q) {
                cQ += q;
            }
            cQ /= static_cast<float>(Q.size());
            size_t nS = 0;
            for (const auto& p : croppedSource->points) {
                if (p.getVector3fMap().allFinite()) {
                    cS += p.getVector3fMap();
                    ++nS;
                }
            }
            cS /= static_cast<float>(std::max<size_t>(1, nS));
            // Turns about the CBCT occlusal axis from the Stage 4 rotation (a
            // full circle, so its own heading does not matter), the CBCT crown
            // centre on the STL crown centre, shifted along and across the arch.
            const Eigen::Vector3f up = dstFrame.axisZ;
            const Eigen::Matrix3f base = bestPose.block<3, 3>(0, 0);
            const int turns = std::max(1, static_cast<int>(std::lround(360.0 / std::max(1.0, ws.turnStepDeg))));
            std::vector<float> shifts;
            for (int s = -ws.shiftSteps; s <= ws.shiftSteps; ++s) {
                shifts.push_back(static_cast<float>(s * ws.shiftMm));
            }
            std::vector<Eigen::Matrix4f> starts4b;
            std::vector<std::string> names4b;
            for (int k = 0; k < turns; ++k) {
                const float deg = 360.0f * static_cast<float>(k) / static_cast<float>(turns);
                const Eigen::Matrix3f R =
                    Eigen::AngleAxisf(deg * 3.14159265f / 180.0f, up).toRotationMatrix() * base;
                for (const float along : shifts) {
                    for (const float across : shifts) {
                        Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
                        T.block<3, 3>(0, 0) = R;
                        T.block<3, 1>(0, 3) = cQ + dstFrame.axisX * along + dstFrame.axisY * across - R * cS;
                        starts4b.push_back(T);
                        std::ostringstream nm;
                        nm << "a wide fit (turned " << deg << " deg, shifted " << along << " mm along, " << across
                           << " mm across)";
                        names4b.push_back(nm.str());
                    }
                }
            }
            nWide = static_cast<int>(starts4b.size());
            std::vector<Eigen::Matrix4f> fit4b(starts4b.size());
            std::vector<float> median4b(starts4b.size(), std::numeric_limits<float>::max());
            std::vector<float> within4b(starts4b.size(), 0.0f);
            const float minUp = static_cast<float>(std::cos(ws.maxTiltDeg * 3.14159265358979 / 180.0));
            const Eigen::Vector3f stlUpUnit = stlUp.normalized();
            // Independent starts (each only reads the map, the tree and Q), so
            // in parallel; every choice below is made in start order.
#pragma omp parallel for schedule(dynamic, 1)
            for (int s = 0; s < nWide; ++s) {
                const size_t i = static_cast<size_t>(s);
                fit4b[i] = fitToMap(map, Q, starts4b[i], ws.iterations, static_cast<float>(ws.keepShare));
                if ((fit4b[i].block<3, 3>(0, 0) * stlUpUnit).dot(up) >= minUp) {
                    median4b[i] = exactScore(crownTree, Q, fit4b[i], within4b[i]);
                }
            }
            std::vector<int> order(starts4b.size());
            std::iota(order.begin(), order.end(), 0);
            std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
                const size_t ia = static_cast<size_t>(a), ib = static_cast<size_t>(b);
                if (median4b[ia] != median4b[ib]) {
                    return median4b[ia] < median4b[ib];
                }
                return within4b[ia] > within4b[ib];
            });
            const float bestWide = median4b[static_cast<size_t>(order.front())];
            const float bestMedian = std::min(stage4.median, bestWide);
            int added = 0;
            for (const int s : order) {
                const size_t i = static_cast<size_t>(s);
                if (added >= ws.maxFinalists || median4b[i] == std::numeric_limits<float>::max() ||
                    median4b[i] > (1.0 + ws.finalistMargin) * bestMedian) {
                    break;
                }
                bool distinct = true;
                for (const Entrant& e : entrants) {
                    if (apart(fit4b[i], e.start) <= ws.distinctMm) {
                        distinct = false;
                        break;
                    }
                }
                if (!distinct) {
                    continue;
                }
                Entrant e{fit4b[i], names4b[i]};
                e.median = median4b[i];
                e.within = within4b[i];
                entrants.push_back(e);
                ++added;
            }
            qDebug().noquote() << "Stage 4b:" << nWide << "wide starts, best median" << bestWide
                               << "mm (the Stage 4 fit" << stage4.median << "mm);" << added
                               << "distinct wide fit(s) go on";
        }
    }

    // ---------- Stage 5 + 6 for every entrant ----------
    struct FinalFit {
        Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
        bool valid = false;
        double rms = 0.0, p50 = 0.0, within05 = 0.0;
        int points = 0;
        pcl::PointCloud<pcl::PointXYZ>::Ptr mutualSource, mutualTarget;
    };
    auto finish = [&](const Eigen::Matrix4f& start) {
        FinalFit out;
        vtkSmartPointer<vtkMatrix4x4> startTransform = vtkSmartPointer<vtkMatrix4x4>::New();
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                startTransform->SetElement(i, j, start(i, j));
            }
        }

        // Stage 5: mutual-support re-crop.
        qDebug() << "Stage 5: mutual support" << stepTimer.restart();
        mutualSupportFilter(croppedSource, coarseTarget, startTransform,
                            static_cast<float>(settings.mutualSupportRadiusMm), out.mutualSource,
                            out.mutualTarget);

        // Stage 6: cascaded ICP. Both stages read the SAME mutually-supported
        // region: the magnet gets it decimated, the lock gets it at full
        // resolution. The old code fed the narrow 3 mm crop to the coarse
        // magnet and the wide 8 mm crop to the fine lock, which was backwards.
        qDebug() << "Stage 6: normals" << stepTimer.restart();
        const float highFidelityNormalRadius = 1.5f;
        auto fineSourceNormals = estimateNormals(out.mutualSource, highFidelityNormalRadius);
        auto fineTargetNormals = estimateNormals(out.mutualTarget, highFidelityNormalRadius);
        const float coarseLeafSize = 1.0f;
        auto coarseSourceNormals = estimateNormals(downsampleCloud(out.mutualSource, coarseLeafSize), 2.0f);
        auto coarseTargetNormals = estimateNormals(downsampleCloud(out.mutualTarget, coarseLeafSize), 2.0f);

        qDebug() << "Stage 6: cascaded ICP" << stepTimer.restart();
        vtkSmartPointer<vtkMatrix4x4> locked =
            performICPWithNormals(coarseSourceNormals, coarseTargetNormals, fineSourceNormals,
                                  fineTargetNormals, startTransform, settings.fastFinalIcp);
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                out.pose(i, j) = static_cast<float>(locked->GetElement(i, j));
            }
        }

        // ---- residual report ----
        // TARGET -> SOURCE. The other direction is still the less useful one:
        // the STL crop now cuts at the gingival margin while the CBCT crop cuts
        // at the alveolar crest, a millimetre or two deeper, so some source
        // points have no counterpart by construction and would only inflate
        // the tail.
        pcl::PointCloud<pcl::PointXYZ>::Ptr placed(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::transformPointCloud(*croppedSource, *placed, out.pose);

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
            // no counterpart in an intraoral scan at all - subgingival below
            // the gum margin, and interproximal where the scanner cannot reach
            // into a tight contact - so an untrimmed RMS mostly measures that
            // rather than registration error.
            const size_t half = std::max<size_t>(1, res.size() / 2);
            double sumHalf = 0.0;
            for (size_t t = 0; t < half; ++t) {
                sumHalf += static_cast<double>(res[t]) * res[t];
            }

            out.valid = true;
            out.rms = std::sqrt(sumHalf / half);
            out.p50 = q(0.50);
            out.within05 = 100.0 * u05 / res.size();
            out.points = static_cast<int>(res.size());

            qDebug() << "  trimmed RMS (best 50%)" << out.rms;
        }
        return out;
    };

    std::vector<FinalFit> fits;
    fits.reserve(entrants.size());
    for (size_t e = 0; e < entrants.size(); ++e) {
        qDebug().noquote() << "Final" << static_cast<int>(e + 1) << "of" << static_cast<int>(entrants.size()) << "-"
                           << QString::fromStdString(entrants[e].name) << "- median" << entrants[e].median
                           << "mm at the start";
        fits.push_back(finish(entrants[e].start));
    }
    // A later entrant replaces the current choice (the Stage 4 fit first)
    // only when its final median is clearly lower (wideSearch.minFinalGain):
    // smaller differences are the residual's own rounding noise.
    size_t win = 0;
    for (size_t e = 1; e < fits.size(); ++e) {
        if (!fits[e].valid) {
            continue;
        }
        if (!fits[win].valid || fits[e].p50 <= fits[win].p50 * (1.0 - ws.minFinalGain)) {
            win = e;
        }
    }
    const FinalFit& chosen = fits[win];
    saveDiagnosticPointCloud(diagnosticPath("mutual_source.ply"), *chosen.mutualSource);
    saveDiagnosticPointCloud(diagnosticPath("mutual_target.ply"), *chosen.mutualTarget);
    {
        std::ostringstream s;
        s << std::fixed << std::setprecision(3) << "Fit search: " << nStarts << " Stage 4 starts";
        if (nWide > 0) {
            s << " + " << nWide << " wide starts";
        } else {
            s << (ws.enabled ? " (no wide search: no occlusal axes)" : " (wide search off)");
        }
        s << "; final median";
        for (size_t e = 0; e < fits.size(); ++e) {
            s << (e == 0 ? " " : ", ") << entrants[e].name;
            if (e > 0) {
                s << " " << std::setprecision(1) << apart(fits[e].pose, fits[0].pose) << " mm away"
                  << std::setprecision(3);
            }
            if (fits[e].valid) {
                s << " " << fits[e].p50 << " mm";
            } else {
                s << " not measured";
            }
        }
        s << "; chose " << (win == 0 ? std::string("the Stage 4 fit") : entrants[win].name) << ".";
        result.searchSummary = s.str();
        qDebug().noquote() << QString::fromStdString(result.searchSummary);
    }

    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            result.transformMatrix->SetElement(i, j, chosen.pose(i, j));
        }
    }
    result.success = true;
    result.message = "Registration completed.";
    if (!crownReport.plausible) {
        // The pose is still returned - it may well be fine - but the operator
        // should know the source cloud was not a clean set of crowns.
        result.message += " Warning: STL crown extraction looks wrong [" +
                          crownReport.method + ": " + crownReport.summary +
                          "]. Check the scan and the diagnostic crop.";
    } else if (crownReport.fellBack) {
        result.message += " Note: the classical STL crown crop could not process "
                          "this scan, so the legacy crop was used [" +
                          crownReport.summary + "].";
    }
    result.stlCropMethod = crownReport.method;
    result.stlCropSummary = crownReport.summary;

    result.autoResidualValid = chosen.valid;
    result.autoResidualRms = chosen.rms;
    result.autoResidualP50 = chosen.p50;
    result.autoResidualWithin05 = chosen.within05;
    result.autoResidualPoints = chosen.points;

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
    vtkSmartPointer<vtkPolyData> inputMesh,
    const ImageRegistration::RegistrationSettings::CrownCrop& params,
    double occlusalUpWorldOut[3], CrownCropReport* report) {
    using Method = ImageRegistration::RegistrationSettings::CrownCrop::Method;

    if (params.method == Method::Legacy) {
        return cropStlLegacy(inputMesh, params, occlusalUpWorldOut, report);
    }
    if (!inputMesh || inputMesh->GetNumberOfPoints() == 0) return inputMesh;

    const bool segment = params.method == Method::Classical;
    const ImageRegistration::StlCrownSegmenter::Result found =
        ImageRegistration::StlCrownSegmenter::run(inputMesh, params.classical,
                                                  segment);

    CrownCropReport local;
    local.inputPoints = found.inputPoints;
    local.cuspTips = found.cuspTips;

    if (!segment) {
        // Off: the STL is registered exactly as loaded - for scans already cut
        // down to the crowns, which any crop would only eat into. Only the
        // occlusal axis is taken from the levelling, and only if it held; an
        // unknown axis is safer than a wrong one, which would make TEASER throw
        // away its correct pose.
        local.method = "off";
        local.summary = "STL used as loaded; " + found.summary;
        local.keptPoints = static_cast<int>(inputMesh->GetNumberOfPoints());
        local.plausible = found.levelled;
        if (occlusalUpWorldOut != nullptr) {
            for (int k = 0; k < 3; ++k) {
                occlusalUpWorldOut[k] = found.levelled ? found.occlusalUpWorld[k] : 0.0;
            }
        }
        if (report != nullptr) {
            *report = local;
        }
        return inputMesh;
    }

    if (!found.plausible || found.crowns == nullptr ||
        found.crowns->GetNumberOfPoints() == 0) {
        qWarning().noquote() << "Classical crown extraction failed ("
                             << QString::fromStdString(found.summary)
                             << "); falling back to the legacy crop.";
        vtkSmartPointer<vtkPolyData> legacy =
            cropStlLegacy(inputMesh, params, occlusalUpWorldOut, report);
        if (report != nullptr) {
            report->method = "legacy, after classical failed";
            report->summary += " | classical: " + found.summary;
            report->fellBack = true;
        }
        return legacy;
    }

    local.method = "classical";
    local.summary = found.summary;
    local.crownAreaMm2 = found.crownAreaMm2;
    local.keptPoints = found.crownPoints;
    local.plausible = true;
    if (occlusalUpWorldOut != nullptr) {
        for (int k = 0; k < 3; ++k) {
            occlusalUpWorldOut[k] = found.occlusalUpWorld[k];
        }
    }
    if (report != nullptr) {
        *report = local;
    }
    return found.crowns;
}

vtkSmartPointer<vtkPolyData> RegistrationModel::cropStlLegacy(
    vtkSmartPointer<vtkPolyData> inputMesh,
    const ImageRegistration::RegistrationSettings::CrownCrop& params,
    double occlusalUpWorldOut[3], CrownCropReport* report) {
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
    // 5. Crown band (Stage 3)
    // ==========================================================
    // A single plane at finalMaxZ - thickness cannot follow the occlusal curve,
    // and a fixed budget below every cusp cannot tell a tooth from a palate:
    // both measure height against the wrong reference. The crowns are what
    // stands above the LOCAL gum surface, and everything else is background
    // however high it sits.
    CrownCropReport crownReport;
    vtkSmartPointer<vtkPolyData> crowns =
        selectCrownBand(alignedMesh, params, &crownReport);

    // A STARVED crop is dangerous - registering a sliver of one cusp will
    // silently produce a confident, wrong pose - so fall back to the whole
    // levelled mesh, which is only as bad as the previous behaviour. An
    // oversized crop is not worth falling back from for the same reason.
    const bool starved = crowns == nullptr || crowns->GetNumberOfPoints() == 0 ||
                         crownReport.crowns < params.minCrowns ||
                         crownReport.footprintMm2 < params.minFootprintMm2;
    if (starved) {
        qWarning() << "Crown band starved (" << crownReport.crowns << "crowns,"
                   << crownReport.footprintMm2
                   << "mm2); falling back to the levelled mesh uncropped. Check "
                      "the STL orientation and the diagnostic crop.";
        crowns = alignedMesh;
        crownReport.plausible = false;
    } else if (!crownReport.plausible) {
        qWarning() << "Crown band is larger than a dentition ("
                   << crownReport.crowns << "crowns," << crownReport.footprintMm2
                   << "mm2); using it, but non-tooth surface is getting through.";
    }
    crownReport.method = "legacy";
    crownReport.summary =
        std::to_string(crownReport.crowns) + " crowns, " +
        std::to_string(static_cast<int>(crownReport.footprintMm2)) + " mm2, kept " +
        std::to_string(crownReport.keptPoints) + "/" +
        std::to_string(crownReport.inputPoints) + " points" +
        (starved ? ", starved: the levelled mesh is used uncropped" : "");
    if (report != nullptr) {
        *report = crownReport;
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

// Offsets covering a disk of `radiusMm` on a grid of `cellSize`.
static void makeDiskOffsets(double radiusMm, double cellSize,
                            std::vector<int>& du, std::vector<int>& dv) {
    du.clear();
    dv.clear();
    const int r = static_cast<int>(std::ceil(radiusMm / cellSize));
    for (int j = -r; j <= r; ++j) {
        for (int i = -r; i <= r; ++i) {
            const double d =
                std::sqrt(static_cast<double>(i) * i + static_cast<double>(j) * j) *
                cellSize;
            if (d <= radiusMm + 1e-6) {
                du.push_back(i);
                dv.push_back(j);
            }
        }
    }
}

vtkSmartPointer<vtkPolyData> RegistrationModel::selectCrownBand(
    vtkPolyData* leveledMesh,
    const ImageRegistration::RegistrationSettings::CrownCrop& params,
    CrownCropReport* report) {
    vtkSmartPointer<vtkPolyData> out = vtkSmartPointer<vtkPolyData>::New();
    CrownCropReport local;
    if (leveledMesh == nullptr || leveledMesh->GetNumberOfPoints() == 0) {
        if (report != nullptr) *report = local;
        return out;
    }

    const vtkIdType numPts = leveledMesh->GetNumberOfPoints();
    local.inputPoints = static_cast<int>(numPts);

    const double cellSize = std::max(0.25, params.cellSizeMm);
    const float cut = static_cast<float>(params.cutOffsetMm);
    const float maxRelief = static_cast<float>(params.maxCrownReliefMm);

    double bounds[6];
    leveledMesh->GetBounds(bounds);
    const int nu = static_cast<int>((bounds[1] - bounds[0]) / cellSize) + 1;
    const int nv = static_cast<int>((bounds[3] - bounds[2]) / cellSize) + 1;
    if (nu < 5 || nv < 5) {
        if (report != nullptr) *report = local;
        return out;
    }
    const size_t numCells = static_cast<size_t>(nu) * static_cast<size_t>(nv);
    const double cellArea = cellSize * cellSize;

    // ==========================================================
    // Occlusal height field
    // ==========================================================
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

    // 3x3 median: drops the single-vertex spikes that make a raw per-cell max
    // useless as a datum, without smoothing away real cusps.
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

    // ==========================================================
    // C. The gum surface, as a morphological opening of the height field
    // ==========================================================
    // An opening keeps only what a disk of `backgroundRadiusMm` can sit on. The
    // dentition band is narrower than that disk, so the disk falls to the gum
    // beside it and the opening tracks the gum under the crowns. It is blind to
    // absolute height, which is exactly why a palate or a plaster flange reads
    // as background no matter how high it sits.
    std::vector<int> du;
    std::vector<int> dv;
    makeDiskOffsets(params.backgroundRadiusMm, cellSize, du, dv);
    const size_t numOffsets = du.size();

    std::vector<float> gum(numCells, 0.0f);
    std::vector<float> eroded(numCells, 0.0f);

    for (int v = 0; v < nv; ++v) {
        for (int u = 0; u < nu; ++u) {
            const size_t c = static_cast<size_t>(v) * nu + static_cast<size_t>(u);
            if (count[c] == 0) {
                continue;
            }
            float lo = height[c];
            for (size_t q = 0; q < numOffsets; ++q) {
                const int uu = u + du[q];
                const int vv = v + dv[q];
                if (uu < 0 || uu >= nu || vv < 0 || vv >= nv) {
                    continue;
                }
                const size_t c2 =
                    static_cast<size_t>(vv) * nu + static_cast<size_t>(uu);
                if (count[c2] == 0) {
                    continue;
                }
                if (height[c2] < lo) {
                    lo = height[c2];
                }
            }
            // The background may not sit further than maxRelief below the
            // surface. Without this a mandibular model's lingual trench, ~20 mm
            // deep, drags the estimate down with it and the cut takes 20 mm of
            // gingiva along with the crown.
            eroded[c] = std::max(lo, height[c] - maxRelief);
        }
    }

    for (int v = 0; v < nv; ++v) {
        for (int u = 0; u < nu; ++u) {
            const size_t c = static_cast<size_t>(v) * nu + static_cast<size_t>(u);
            if (count[c] == 0) {
                continue;
            }
            float hi = eroded[c];
            for (size_t q = 0; q < numOffsets; ++q) {
                const int uu = u + du[q];
                const int vv = v + dv[q];
                if (uu < 0 || uu >= nu || vv < 0 || vv >= nv) {
                    continue;
                }
                const size_t c2 =
                    static_cast<size_t>(vv) * nu + static_cast<size_t>(uu);
                if (count[c2] == 0) {
                    continue;
                }
                if (eroded[c2] > hi) {
                    hi = eroded[c2];
                }
            }
            // The dilation can only raise the floor, but clamp again so the
            // guarantee holds for every cell rather than on average.
            gum[c] = std::min(std::max(hi, height[c] - maxRelief), height[c]);
        }
    }

    std::vector<float> elev(numCells, 0.0f);
    for (size_t c = 0; c < numCells; ++c) {
        if (count[c] > 0) {
            elev[c] = height[c] - gum[c];
        }
    }

    // ==========================================================
    // D.1 Crown mask, by hysteresis on the elevation
    // ==========================================================
    // Seeding high and growing low keeps the crown whole: the seed level is
    // reached only on the occlusal table, and the flood level carries the
    // region down the buccal and lingual walls to the gum.
    const float seedElev = static_cast<float>(params.seedElevationMm);
    const float floodElev = static_cast<float>(params.floodElevationMm);

    std::vector<char> mask(numCells, 0);
    std::queue<size_t> pending;
    for (size_t c = 0; c < numCells; ++c) {
        if (count[c] > 0 && elev[c] >= seedElev) {
            mask[c] = 1;
            pending.push(c);
        }
    }
    const int du8[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int dv8[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    while (!pending.empty()) {
        const size_t c = pending.front();
        pending.pop();
        const int u = static_cast<int>(c % static_cast<size_t>(nu));
        const int v = static_cast<int>(c / static_cast<size_t>(nu));
        for (int d = 0; d < 8; ++d) {
            const int uu = u + du8[d];
            const int vv = v + dv8[d];
            if (uu < 0 || uu >= nu || vv < 0 || vv >= nv) {
                continue;
            }
            const size_t c2 = static_cast<size_t>(vv) * nu + static_cast<size_t>(uu);
            if (count[c2] == 0 || mask[c2] != 0 || elev[c2] < floodElev) {
                continue;
            }
            mask[c2] = 1;
            pending.push(c2);
        }
    }

    // ==========================================================
    // D.2 Split the mask into one basin per tooth
    // ==========================================================
    // Flooding downhill in elevation from the local maxima parts touching
    // crowns at their interproximal saddle, so each tooth can be judged on its
    // own relief and footprint rather than as part of one arch-long blob.
    std::vector<size_t> order;
    order.reserve(numCells);
    for (size_t c = 0; c < numCells; ++c) {
        if (mask[c] != 0) {
            order.push_back(c);
        }
    }
    std::sort(order.begin(), order.end(),
              [&elev](size_t a, size_t b) { return elev[a] > elev[b]; });

    std::vector<int> basin(numCells, -1);
    std::vector<size_t> basinPeak;
    for (const size_t c : order) {
        const int u = static_cast<int>(c % static_cast<size_t>(nu));
        const int v = static_cast<int>(c / static_cast<size_t>(nu));
        int label = -1;
        float bestPeak = -std::numeric_limits<float>::max();
        for (int d = 0; d < 8; ++d) {
            const int uu = u + du8[d];
            const int vv = v + dv8[d];
            if (uu < 0 || uu >= nu || vv < 0 || vv >= nv) {
                continue;
            }
            const size_t c2 = static_cast<size_t>(vv) * nu + static_cast<size_t>(uu);
            if (basin[c2] < 0) {
                continue;
            }
            const float peak = elev[basinPeak[static_cast<size_t>(basin[c2])]];
            if (peak > bestPeak) {
                bestPeak = peak;
                label = basin[c2];
            }
        }
        if (label < 0) {
            basin[c] = static_cast<int>(basinPeak.size());
            basinPeak.push_back(c);
        } else {
            basin[c] = label;
        }
    }
    local.basins = static_cast<int>(basinPeak.size());

    // Largest disk that fits inside each basin's own footprint, by two-pass
    // chamfer. Only needed when the width gate is switched on.
    std::vector<float> distToEdge;
    if (params.maxBasinRadiusMm > 0.0) {
        distToEdge.assign(numCells, 0.0f);
        for (size_t c = 0; c < numCells; ++c) {
            distToEdge[c] = (mask[c] != 0) ? std::numeric_limits<float>::max() : 0.0f;
        }
        const float wOrtho = static_cast<float>(cellSize);
        const float wDiag = static_cast<float>(cellSize * 1.4142135623730951);
        for (int pass = 0; pass < 2; ++pass) {
            for (size_t k = 0; k < numCells; ++k) {
                const size_t c = (pass == 0) ? k : (numCells - 1 - k);
                if (mask[c] == 0) {
                    continue;
                }
                const int u = static_cast<int>(c % static_cast<size_t>(nu));
                const int v = static_cast<int>(c / static_cast<size_t>(nu));
                float best = distToEdge[c];
                for (int d = 0; d < 8; ++d) {
                    const int uu = u + du8[d];
                    const int vv = v + dv8[d];
                    const float w = (du8[d] != 0 && dv8[d] != 0) ? wDiag : wOrtho;
                    if (uu < 0 || uu >= nu || vv < 0 || vv >= nv) {
                        best = std::min(best, w);
                        continue;
                    }
                    const size_t c2 =
                        static_cast<size_t>(vv) * nu + static_cast<size_t>(uu);
                    const float neighbour = (mask[c2] != 0) ? distToEdge[c2] : 0.0f;
                    if (neighbour + w < best) {
                        best = neighbour + w;
                    }
                }
                distToEdge[c] = best;
            }
        }
    }

    // ==========================================================
    // D.3 Accept the basins that look like teeth
    // ==========================================================
    const size_t numBasins = basinPeak.size();
    std::vector<int> basinCells(numBasins, 0);
    std::vector<float> basinRadius(numBasins, 0.0f);
    for (size_t c = 0; c < numCells; ++c) {
        const int b = basin[c];
        if (b < 0) {
            continue;
        }
        ++basinCells[static_cast<size_t>(b)];
        if (!distToEdge.empty() && distToEdge[c] > basinRadius[static_cast<size_t>(b)]) {
            basinRadius[static_cast<size_t>(b)] = distToEdge[c];
        }
    }

    std::vector<char> accepted(numBasins, 0);
    for (size_t b = 0; b < numBasins; ++b) {
        const float relief = elev[basinPeak[b]];
        const double area = basinCells[b] * cellArea;
        if (relief < params.minBasinReliefMm) continue;
        if (area < params.minBasinAreaMm2) continue;
        if (params.maxBasinAreaMm2 > 0.0 && area > params.maxBasinAreaMm2) continue;
        if (params.maxBasinRadiusMm > 0.0 &&
            basinRadius[b] > params.maxBasinRadiusMm) {
            continue;
        }
        accepted[b] = 1;
        ++local.crowns;
        local.footprintMm2 += area;
    }

    // ==========================================================
    // D.4 Grow each accepted crown down its own walls
    // ==========================================================
    // Monotone descent, seeded from every cell of every accepted basin - not
    // only their peaks, because a groove between two cusps of the same tooth
    // would otherwise strand the lower cusp. The walk stops where the surface
    // meets the gum, so it cannot cross a gingival margin onto the palate: it
    // would have to descend past the margin and then climb, and climbing is not
    // allowed.
    std::vector<char> reached(numCells, 0);
    std::priority_queue<std::pair<float, size_t>> frontier;
    for (size_t c = 0; c < numCells; ++c) {
        const int b = basin[c];
        if (b >= 0 && accepted[static_cast<size_t>(b)] != 0) {
            reached[c] = 1;
            frontier.push({height[c], c});
        }
    }
    const int du4[4] = {1, -1, 0, 0};
    const int dv4[4] = {0, 0, 1, -1};
    while (!frontier.empty()) {
        const size_t c = frontier.top().second;
        frontier.pop();
        const int u = static_cast<int>(c % static_cast<size_t>(nu));
        const int v = static_cast<int>(c / static_cast<size_t>(nu));
        for (int d = 0; d < 4; ++d) {
            const int uu = u + du4[d];
            const int vv = v + dv4[d];
            if (uu < 0 || uu >= nu || vv < 0 || vv >= nv) {
                continue;
            }
            const size_t c2 = static_cast<size_t>(vv) * nu + static_cast<size_t>(uu);
            if (count[c2] == 0 || reached[c2] != 0) {
                continue;
            }
            if (height[c2] > height[c]) {
                continue;  // uphill: not reachable
            }
            if (height[c2] < gum[c2] + cut) {
                continue;  // arrived at the gum
            }
            reached[c2] = 1;
            frontier.push({height[c2], c2});
        }
    }

    // ==========================================================
    // Cut every column at the gum surface
    // ==========================================================
    // Bilinear rather than nearest-cell: the gum estimate is a smooth surface
    // sampled on a 1 mm grid, and a nearest-cell lookup makes the cut a
    // staircase that punches rectangular holes through the middle of a crown.
    auto sampleGum = [&](double x, double y, size_t fallbackCell) -> float {
        const double fu = (x - bounds[0]) / cellSize - 0.5;
        const double fv = (y - bounds[2]) / cellSize - 0.5;
        const int u0 = static_cast<int>(std::floor(fu));
        const int v0 = static_cast<int>(std::floor(fv));
        const double tu = fu - u0;
        const double tv = fv - v0;
        double acc = 0.0;
        double wsum = 0.0;
        for (int j = 0; j < 2; ++j) {
            for (int i = 0; i < 2; ++i) {
                const int uu = u0 + i;
                const int vv = v0 + j;
                if (uu < 0 || uu >= nu || vv < 0 || vv >= nv) {
                    continue;
                }
                const size_t c2 =
                    static_cast<size_t>(vv) * nu + static_cast<size_t>(uu);
                if (count[c2] == 0) {
                    continue;
                }
                const double w = (i == 0 ? 1.0 - tu : tu) * (j == 0 ? 1.0 - tv : tv);
                acc += w * gum[c2];
                wsum += w;
            }
        }
        if (wsum < 1e-6) {
            return gum[fallbackCell];
        }
        return static_cast<float>(acc / wsum);
    };

    std::vector<vtkIdType> remap(static_cast<size_t>(numPts), -1);
    vtkNew<vtkPoints> pts;
    for (vtkIdType id = 0; id < numPts; ++id) {
        const int c = cellOf[static_cast<size_t>(id)];
        if (c < 0 || reached[static_cast<size_t>(c)] == 0) {
            continue;
        }
        double p[3];
        leveledMesh->GetPoint(id, p);
        if (static_cast<float>(p[2]) < sampleGum(p[0], p[1], static_cast<size_t>(c)) + cut) {
            continue;
        }
        remap[static_cast<size_t>(id)] = pts->InsertNextPoint(p);
    }
    out->SetPoints(pts);
    local.keptPoints = static_cast<int>(pts->GetNumberOfPoints());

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

    local.plausible = local.crowns >= params.minCrowns &&
                      local.crowns <= params.maxCrowns &&
                      local.footprintMm2 >= params.minFootprintMm2 &&
                      local.footprintMm2 <= params.maxFootprintMm2 &&
                      local.keptPoints > 0;

    qDebug().nospace() << "Stage 3 crown band: " << local.crowns << "/"
                       << local.basins << " basins accepted, footprint "
                       << local.footprintMm2 << " mm2, kept " << local.keptPoints
                       << "/" << local.inputPoints << " points"
                       << (local.plausible ? "" : "  [IMPLAUSIBLE]");

    if (report != nullptr) {
        *report = local;
    }
    return out;
}

void RegistrationModel::saveDiagnosticCrop(
    vtkSmartPointer<vtkPolyData> inputStl, const QString& outputPath) {
    if (!m_enableDiagnostics || outputPath.isEmpty()) {
        return;
    }

    // The parameters the pipeline actually uses, so the diagnostic STL shows
    // what ran. This used to pass a hardcoded 8.0 against a pipeline value of
    // 10.0, and therefore wrote a crop nobody had registered with.
    const ImageRegistration::RegistrationSettings::CrownCrop defaults;
    vtkSmartPointer<vtkPolyData> croppedMesh = cropStlInVtk(inputStl, defaults);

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

    // Written whenever diagnostics are on (the host's debug_dump folder), so the
    // clouds always belong to the latest run.
    if (cloud.empty()) {
        return;
    }
    pcl::io::savePLYFileBinary(filename, cloud);
}
