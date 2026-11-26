#include "stlcrownsegmenter.h"

#include <vtkCellArray.h>
#include <vtkCellType.h>
#include <vtkCleanPolyData.h>
#include <vtkIdList.h>
#include <vtkNew.h>
#include <vtkPoints.h>
#include <vtkTriangleFilter.h>

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <numeric>
#include <sstream>
#include <utility>
#include <vector>

namespace ImageRegistration {
namespace {

using Params = RegistrationSettings::CrownCrop::Classical;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();

double radToDeg(double r) { return r * 180.0 / kPi; }
double degToRad(double d) { return d * kPi / 180.0; }

// ---------------------------------------------------------------------------
// Mesh and topology
// ---------------------------------------------------------------------------
struct Mesh {
    std::vector<Vec3> p;
    std::vector<std::array<int, 3>> tri;
};

struct Graph {
    // Unique undirected edges, ea[e] < eb[e].
    std::vector<int> ea, eb;
    // The same edges as a symmetric adjacency: the neighbours of vertex i are
    // nbr[off[i] .. off[i+1]) and edgeOf[] names the edge each one uses. A
    // gather over this is race-free, so the hot loops can run in parallel.
    std::vector<int> off, nbr, edgeOf;
    // Pairs of faces that share an edge.
    std::vector<std::array<int, 2>> faceAdj;
    // Vertex on an edge used by a single face: the scan's free edge.
    std::vector<char> boundary;
    bool closed = false;
};

// Triangles with exactly coincident points merged; nothing else changes.
bool toMesh(vtkPolyData* input, Mesh& m) {
    vtkNew<vtkTriangleFilter> triangles;
    triangles->SetInputData(input);
    triangles->PassVertsOff();
    triangles->PassLinesOff();

    vtkNew<vtkCleanPolyData> clean;
    clean->SetInputConnection(triangles->GetOutputPort());
    clean->PointMergingOn();
    clean->SetTolerance(0.0);
    clean->ConvertLinesToPointsOff();
    clean->ConvertPolysToLinesOff();
    clean->ConvertStripsToPolysOff();
    clean->Update();

    vtkPolyData* pd = clean->GetOutput();
    if (pd == nullptr || pd->GetNumberOfPoints() == 0) {
        return false;
    }
    // A non-finite coordinate would poison every centroid and fit downstream,
    // so such points and the triangles using them are left out.
    const vtkIdType numPoints = pd->GetNumberOfPoints();
    std::vector<int> remap(static_cast<size_t>(numPoints), -1);
    m.p.reserve(static_cast<size_t>(numPoints));
    for (vtkIdType i = 0; i < numPoints; ++i) {
        double q[3];
        pd->GetPoint(i, q);
        if (std::isfinite(q[0]) && std::isfinite(q[1]) && std::isfinite(q[2])) {
            remap[static_cast<size_t>(i)] = static_cast<int>(m.p.size());
            m.p.emplace_back(q[0], q[1], q[2]);
        }
    }

    pd->BuildCells();
    vtkNew<vtkIdList> ids;
    const vtkIdType numCells = pd->GetNumberOfCells();
    m.tri.reserve(static_cast<size_t>(numCells));
    for (vtkIdType c = 0; c < numCells; ++c) {
        if (pd->GetCellType(c) != VTK_TRIANGLE) {
            continue;
        }
        pd->GetCellPoints(c, ids);
        if (ids->GetNumberOfIds() != 3) {
            continue;
        }
        const int a = remap[static_cast<size_t>(ids->GetId(0))];
        const int b = remap[static_cast<size_t>(ids->GetId(1))];
        const int d = remap[static_cast<size_t>(ids->GetId(2))];
        if (a < 0 || b < 0 || d < 0 || a == b || b == d || a == d) {
            continue;
        }
        m.tri.push_back({a, b, d});
    }
    return !m.tri.empty();
}

Graph buildGraph(const Mesh& m) {
    Graph g;
    const int nv = static_cast<int>(m.p.size());
    const int nf = static_cast<int>(m.tri.size());

    std::vector<std::pair<std::uint64_t, int>> occ;  // (edge key, face)
    occ.reserve(static_cast<size_t>(nf) * 3);
    for (int f = 0; f < nf; ++f) {
        for (int k = 0; k < 3; ++k) {
            int a = m.tri[static_cast<size_t>(f)][static_cast<size_t>(k)];
            int b = m.tri[static_cast<size_t>(f)][static_cast<size_t>((k + 1) % 3)];
            if (a > b) {
                std::swap(a, b);
            }
            occ.emplace_back((static_cast<std::uint64_t>(a) << 32) |
                                 static_cast<std::uint32_t>(b),
                             f);
        }
    }
    std::sort(occ.begin(), occ.end());

    g.boundary.assign(static_cast<size_t>(nv), 0);
    bool anyBoundary = false;
    size_t i = 0;
    while (i < occ.size()) {
        size_t j = i + 1;
        while (j < occ.size() && occ[j].first == occ[i].first) {
            ++j;
        }
        const int a = static_cast<int>(occ[i].first >> 32);
        const int b = static_cast<int>(occ[i].first & 0xffffffffULL);
        g.ea.push_back(a);
        g.eb.push_back(b);
        if (j - i == 1) {
            g.boundary[static_cast<size_t>(a)] = 1;
            g.boundary[static_cast<size_t>(b)] = 1;
            anyBoundary = true;
        }
        for (size_t k = i; k + 1 < j; ++k) {
            g.faceAdj.push_back({occ[k].second, occ[k + 1].second});
        }
        i = j;
    }
    g.closed = !anyBoundary;

    std::vector<int> degree(static_cast<size_t>(nv), 0);
    for (size_t e = 0; e < g.ea.size(); ++e) {
        ++degree[static_cast<size_t>(g.ea[e])];
        ++degree[static_cast<size_t>(g.eb[e])];
    }
    g.off.assign(static_cast<size_t>(nv) + 1, 0);
    for (int v = 0; v < nv; ++v) {
        g.off[static_cast<size_t>(v) + 1] =
            g.off[static_cast<size_t>(v)] + degree[static_cast<size_t>(v)];
    }
    g.nbr.resize(static_cast<size_t>(g.off.back()));
    g.edgeOf.resize(static_cast<size_t>(g.off.back()));
    std::vector<int> fill(g.off.begin(), g.off.end() - 1);
    for (size_t e = 0; e < g.ea.size(); ++e) {
        const int a = g.ea[e];
        const int b = g.eb[e];
        const size_t sa = static_cast<size_t>(fill[static_cast<size_t>(a)]++);
        const size_t sb = static_cast<size_t>(fill[static_cast<size_t>(b)]++);
        g.nbr[sa] = b;
        g.edgeOf[sa] = static_cast<int>(e);
        g.nbr[sb] = a;
        g.edgeOf[sb] = static_cast<int>(e);
    }
    return g;
}

class DisjointSets {
   public:
    explicit DisjointSets(int n) : m_parent(static_cast<size_t>(n)) {
        std::iota(m_parent.begin(), m_parent.end(), 0);
    }

    int find(int x) {
        while (m_parent[static_cast<size_t>(x)] != x) {
            const int up = m_parent[static_cast<size_t>(m_parent[static_cast<size_t>(x)])];
            m_parent[static_cast<size_t>(x)] = up;
            x = up;
        }
        return x;
    }

    void unite(int a, int b) {
        a = find(a);
        b = find(b);
        if (a != b) {
            m_parent[static_cast<size_t>(std::max(a, b))] = std::min(a, b);
        }
    }

    // Labels 0..count-1.
    std::vector<int> labels(int& count) {
        std::vector<int> lab(m_parent.size(), -1);
        std::vector<int> map(m_parent.size(), -1);
        count = 0;
        for (size_t i = 0; i < m_parent.size(); ++i) {
            const int root = find(static_cast<int>(i));
            if (map[static_cast<size_t>(root)] < 0) {
                map[static_cast<size_t>(root)] = count++;
            }
            lab[i] = map[static_cast<size_t>(root)];
        }
        return lab;
    }

   private:
    std::vector<int> m_parent;
};

void faceGeometry(const Mesh& m, std::vector<Vec3>& normal, std::vector<double>& area) {
    normal.resize(m.tri.size());
    area.resize(m.tri.size());
    for (size_t f = 0; f < m.tri.size(); ++f) {
        const Vec3& a = m.p[static_cast<size_t>(m.tri[f][0])];
        const Vec3 c = (m.p[static_cast<size_t>(m.tri[f][1])] - a)
                           .cross(m.p[static_cast<size_t>(m.tri[f][2])] - a);
        const double n = c.norm();
        area[f] = 0.5 * n;
        normal[f] = n > 1e-12 ? Vec3(c / n) : Vec3(0.0, 0.0, 0.0);
    }
}

std::vector<double> vertexAreas(const Mesh& m, const std::vector<double>& faceArea) {
    std::vector<double> va(m.p.size(), 0.0);
    for (size_t f = 0; f < m.tri.size(); ++f) {
        for (int k = 0; k < 3; ++k) {
            va[static_cast<size_t>(m.tri[f][static_cast<size_t>(k)])] += faceArea[f] / 3.0;
        }
    }
    return va;
}

Mesh subMesh(const Mesh& m, const std::vector<char>& keep) {
    Mesh out;
    std::vector<int> remap(m.p.size(), -1);
    for (size_t i = 0; i < m.p.size(); ++i) {
        if (keep[i] != 0) {
            remap[i] = static_cast<int>(out.p.size());
            out.p.push_back(m.p[i]);
        }
    }
    for (const auto& t : m.tri) {
        const int a = remap[static_cast<size_t>(t[0])];
        const int b = remap[static_cast<size_t>(t[1])];
        const int c = remap[static_cast<size_t>(t[2])];
        if (a >= 0 && b >= 0 && c >= 0) {
            out.tri.push_back({a, b, c});
        }
    }
    return out;
}

double median(std::vector<double> v) {
    if (v.empty()) {
        return 0.0;
    }
    const size_t mid = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid), v.end());
    double m = v[mid];
    if (v.size() % 2 == 0) {
        m = 0.5 * (m + *std::max_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid)));
    }
    return m;
}

// Linear interpolation between order statistics, as numpy.quantile.
double quantile(std::vector<double> v, double q) {
    if (v.empty()) {
        return 0.0;
    }
    const double pos = q * static_cast<double>(v.size() - 1);
    const size_t lo = static_cast<size_t>(std::floor(pos));
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(lo), v.end());
    const double a = v[lo];
    if (lo + 1 >= v.size()) {
        return a;
    }
    const double b = *std::min_element(v.begin() + static_cast<std::ptrdiff_t>(lo) + 1, v.end());
    return a + (pos - static_cast<double>(lo)) * (b - a);
}

// The rotation taking unit direction `from` onto `to`.
Mat3 rotationTaking(const Vec3& fromDir, const Vec3& toDir) {
    const Vec3 a = fromDir.normalized();
    const Vec3 b = toDir.normalized();
    const double c = a.dot(b);
    Vec3 axis = a.cross(b);
    const double s = axis.norm();
    if (s < 1e-5) {
        if (c > 0.0) {
            return Mat3::Identity();
        }
        Mat3 flip = Mat3::Identity();
        flip(1, 1) = -1.0;
        flip(2, 2) = -1.0;
        return flip;
    }
    axis /= s;
    const double angle = std::acos(std::clamp(c, -1.0, 1.0));
    Mat3 k;
    k << 0.0, -axis.z(), axis.y(), axis.z(), 0.0, -axis.x(), -axis.y(), axis.x(), 0.0;
    return Mat3::Identity() + std::sin(angle) * k + (1.0 - std::cos(angle)) * k * k;
}

void rotateInPlace(std::vector<Vec3>& pts, const Mat3& r) {
    const double r00 = r(0, 0), r01 = r(0, 1), r02 = r(0, 2);
    const double r10 = r(1, 0), r11 = r(1, 1), r12 = r(1, 2);
    const double r20 = r(2, 0), r21 = r(2, 1), r22 = r(2, 2);
    for (Vec3& q : pts) {
        const double x = q.x(), y = q.y(), z = q.z();
        q = Vec3(r00 * x + r01 * y + r02 * z, r10 * x + r11 * y + r12 * z,
                 r20 * x + r21 * y + r22 * z);
    }
}

// ---------------------------------------------------------------------------
// Clean-up
// ---------------------------------------------------------------------------
Mesh dropJunkPieces(const Mesh& m, const Params& params, int& dropped) {
    dropped = 0;
    const int nv = static_cast<int>(m.p.size());
    DisjointSets sets(nv);
    for (const auto& t : m.tri) {
        sets.unite(t[0], t[1]);
        sets.unite(t[1], t[2]);
    }
    int numPieces = 0;
    const std::vector<int> lab = sets.labels(numPieces);

    std::vector<Vec3> fn;
    std::vector<double> fa;
    faceGeometry(m, fn, fa);
    const std::vector<double> va = vertexAreas(m, fa);

    const size_t np = static_cast<size_t>(numPieces);
    std::vector<double> area(np, 0.0);
    std::vector<double> count(np, 0.0);
    std::vector<Vec3> mean(np, Vec3::Zero());
    for (size_t i = 0; i < m.p.size(); ++i) {
        const size_t c = static_cast<size_t>(lab[i]);
        area[c] += va[i];
        count[c] += 1.0;
        mean[c] += m.p[i];
    }
    for (size_t c = 0; c < np; ++c) {
        if (count[c] > 0.0) {
            mean[c] /= count[c];
        }
    }
    std::vector<Mat3> cov(np, Mat3::Zero());
    for (size_t i = 0; i < m.p.size(); ++i) {
        const size_t c = static_cast<size_t>(lab[i]);
        const Vec3 d = m.p[i] - mean[c];
        cov[c] += d * d.transpose();
    }

    const double total = std::accumulate(area.begin(), area.end(), 0.0);
    std::vector<char> keepPiece(np, 0);
    size_t largest = 0;
    bool anyKept = false;
    for (size_t c = 0; c < np; ++c) {
        if (area[c] > area[largest]) {
            largest = c;
        }
        double thickness = 0.0;
        if (count[c] >= 4.0) {
            Eigen::SelfAdjointEigenSolver<Mat3> es(cov[c] / count[c]);
            thickness = std::sqrt(std::max(es.eigenvalues()(0), 0.0));
        }
        keepPiece[c] = area[c] >= params.junkMinAreaFraction * total &&
                       thickness >= params.junkMinThicknessMm;
        anyKept = anyKept || keepPiece[c] != 0;
    }
    if (!anyKept) {
        keepPiece[largest] = 1;
    }

    std::vector<char> keepVertex(m.p.size(), 0);
    for (size_t i = 0; i < m.p.size(); ++i) {
        keepVertex[i] = keepPiece[static_cast<size_t>(lab[i])];
    }
    for (size_t c = 0; c < np; ++c) {
        if (keepPiece[c] == 0) {
            ++dropped;
        }
    }
    return subMesh(m, keepVertex);
}

// Faces in large regions that are flat to within `flatMaxAngleDeg`.
std::vector<char> flatFaces(const Mesh& m, const Graph& g, const std::vector<Vec3>& fn,
                            const std::vector<double>& fa, const Params& params) {
    const int nf = static_cast<int>(m.tri.size());
    DisjointSets sets(nf);
    const double cosJoin = std::cos(degToRad(0.5 * params.flatMaxAngleDeg));
    for (const auto& pair : g.faceAdj) {
        if (fn[static_cast<size_t>(pair[0])].dot(fn[static_cast<size_t>(pair[1])]) > cosJoin) {
            sets.unite(pair[0], pair[1]);
        }
    }
    int numRegions = 0;
    const std::vector<int> lab = sets.labels(numRegions);

    const size_t nr = static_cast<size_t>(numRegions);
    std::vector<double> area(nr, 0.0);
    std::vector<Vec3> meanNormal(nr, Vec3::Zero());
    for (size_t f = 0; f < m.tri.size(); ++f) {
        const size_t r = static_cast<size_t>(lab[f]);
        area[r] += fa[f];
        meanNormal[r] += fa[f] * fn[f];
    }
    for (size_t r = 0; r < nr; ++r) {
        const double n = meanNormal[r].norm();
        meanNormal[r] = n > 1e-12 ? Vec3(meanNormal[r] / n) : Vec3(0.0, 0.0, 0.0);
    }
    std::vector<double> worst(nr, 1.0);
    for (size_t f = 0; f < m.tri.size(); ++f) {
        const size_t r = static_cast<size_t>(lab[f]);
        worst[r] = std::min(worst[r], fn[f].dot(meanNormal[r]));
    }
    const double cosMax = std::cos(degToRad(params.flatMaxAngleDeg));
    std::vector<char> flat(m.tri.size(), 0);
    for (size_t f = 0; f < m.tri.size(); ++f) {
        const size_t r = static_cast<size_t>(lab[f]);
        flat[f] = area[r] >= params.flatMinAreaMm2 && worst[r] > cosMax;
    }
    return flat;
}

// ---------------------------------------------------------------------------
// Curvature
// ---------------------------------------------------------------------------
double medianEdgeLength(const Mesh& m, const Graph& g) {
    std::vector<double> len(g.ea.size());
    for (size_t e = 0; e < g.ea.size(); ++e) {
        len[e] = (m.p[static_cast<size_t>(g.eb[e])] - m.p[static_cast<size_t>(g.ea[e])]).norm();
    }
    return len.empty() ? 1.0 : median(len);
}

// Averaging over the 1-ring k times reaches about sqrt(k) edges, so this is
// the k that reaches `scaleMm` whatever the mesh density.
int smoothingIterations(double scaleMm, double edgeMm) {
    const double ratio = scaleMm / std::max(edgeMm, 1e-3);
    return std::clamp(static_cast<int>(std::lround(ratio * ratio)), 1, 80);
}

// Area-weighted vertex normals, averaged over the 1-ring `iterations` times.
// `reverse` turns inward-wound triangles' normals outward.
std::vector<Vec3> smoothedNormals(const Mesh& m, const Graph& g, int iterations, bool reverse) {
    const int nv = static_cast<int>(m.p.size());
    std::vector<double> x(static_cast<size_t>(nv) * 3, 0.0);
    for (const auto& t : m.tri) {
        const Vec3& a = m.p[static_cast<size_t>(t[0])];
        const Vec3 c = (m.p[static_cast<size_t>(t[1])] - a).cross(m.p[static_cast<size_t>(t[2])] - a);
        for (int k = 0; k < 3; ++k) {
            const size_t v = static_cast<size_t>(t[static_cast<size_t>(k)]) * 3;
            x[v] += c.x();
            x[v + 1] += c.y();
            x[v + 2] += c.z();
        }
    }
    const double sign = reverse ? -1.0 : 1.0;
    for (int v = 0; v < nv; ++v) {
        double* q = &x[static_cast<size_t>(v) * 3];
        const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
        const double s = n > 1e-12 ? sign / n : 0.0;
        q[0] *= s;
        q[1] *= s;
        q[2] *= s;
    }

    // Raw pointers: release builds here are /Od, where every operator[] is a
    // real call.
    std::vector<double> y(x.size());
    const int* off = g.off.data();
    const int* nbr = g.nbr.data();
    for (int it = 0; it < iterations; ++it) {
        const double* xs = x.data();
        double* ys = y.data();
#pragma omp parallel for
        for (int v = 0; v < nv; ++v) {
            const int sv = 3 * v;
            double sx = xs[sv], sy = xs[sv + 1], sz = xs[sv + 2];
            const int begin = off[v];
            const int end = off[v + 1];
            for (int k = begin; k < end; ++k) {
                const int sj = 3 * nbr[k];
                sx += xs[sj];
                sy += xs[sj + 1];
                sz += xs[sj + 2];
            }
            const double inv = 1.0 / static_cast<double>(1 + end - begin);
            ys[sv] = sx * inv;
            ys[sv + 1] = sy * inv;
            ys[sv + 2] = sz * inv;
        }
        x.swap(y);
    }

    std::vector<Vec3> normals(static_cast<size_t>(nv));
    for (int v = 0; v < nv; ++v) {
        const size_t sv = static_cast<size_t>(v) * 3;
        const double n = std::sqrt(x[sv] * x[sv] + x[sv + 1] * x[sv + 1] + x[sv + 2] * x[sv + 2]);
        normals[static_cast<size_t>(v)] =
            n > 1e-12 ? Vec3(x[sv] / n, x[sv + 1] / n, x[sv + 2] / n) : Vec3(0.0, 0.0, 0.0);
    }
    return normals;
}

// Normal curvature along each edge, 1/mm. Negative = concave (a valley).
std::vector<double> edgeCurvature(const Mesh& m, const Graph& g, const std::vector<Vec3>& n) {
    const int numEdges = static_cast<int>(g.ea.size());
    std::vector<double> k(g.ea.size());
    double* kp = k.data();
    const int* ea = g.ea.data();
    const int* eb = g.eb.data();
    const Vec3* pts = m.p.data();
    const Vec3* nrm = n.data();
#pragma omp parallel for
    for (int e = 0; e < numEdges; ++e) {
        const double* pa = pts[ea[e]].data();
        const double* pb = pts[eb[e]].data();
        const double* na = nrm[ea[e]].data();
        const double* nb = nrm[eb[e]].data();
        const double dx = pb[0] - pa[0], dy = pb[1] - pa[1], dz = pb[2] - pa[2];
        const double l2 = std::max(dx * dx + dy * dy + dz * dz, 1e-12);
        kp[e] = ((nb[0] - na[0]) * dx + (nb[1] - na[1]) * dy + (nb[2] - na[2]) * dz) / l2;
    }
    return k;
}

std::vector<double> roughness(const Graph& g, const std::vector<double>& kappa) {
    const size_t nv = g.off.size() - 1;
    std::vector<double> r(nv, 0.0);
    for (size_t v = 0; v < nv; ++v) {
        const int begin = g.off[v];
        const int end = g.off[v + 1];
        double s = 0.0;
        for (int k = begin; k < end; ++k) {
            s += std::abs(kappa[static_cast<size_t>(g.edgeOf[static_cast<size_t>(k)])]);
        }
        r[v] = end > begin ? s / static_cast<double>(end - begin) : 0.0;
    }
    return r;
}

// ---------------------------------------------------------------------------
// Cusp tips and the occlusal plane / surface
// ---------------------------------------------------------------------------
// Strict maxima of the occlusal height field that stand `tipProminenceMm`
// above the lowest occupied cell within `tipRadiusMm`.
std::vector<Vec3> cuspTips(const std::vector<Vec3>& pts, const Params& params) {
    std::vector<Vec3> tips;
    if (pts.size() < 3) {
        return tips;
    }
    double x0 = kInf, y0 = kInf, x1 = -kInf, y1 = -kInf;
    for (const Vec3& q : pts) {
        x0 = std::min(x0, q.x());
        y0 = std::min(y0, q.y());
        x1 = std::max(x1, q.x());
        y1 = std::max(y1, q.y());
    }
    const double cell = std::max(0.25, params.tipCellMm);
    const double cellsU = (x1 - x0) / cell + 1.0;
    const double cellsV = (y1 - y0) / cell + 1.0;
    if (!(cellsU * cellsV <= 4.0e6)) {
        return tips;  // not a dental arch in millimetres (or not finite)
    }
    const int nu = static_cast<int>(cellsU);
    const int nv = static_cast<int>(cellsV);
    std::vector<double> top(static_cast<size_t>(nu) * static_cast<size_t>(nv), -kInf);
    for (const Vec3& q : pts) {
        const int u = std::clamp(static_cast<int>((q.x() - x0) / cell), 0, nu - 1);
        const int v = std::clamp(static_cast<int>((q.y() - y0) / cell), 0, nv - 1);
        double& t = top[static_cast<size_t>(v) * static_cast<size_t>(nu) + static_cast<size_t>(u)];
        t = std::max(t, q.z());
    }

    const int r = static_cast<int>(std::ceil(params.tipRadiusMm / cell));
    std::vector<std::pair<int, int>> offsets;
    for (int j = -r; j <= r; ++j) {
        for (int i = -r; i <= r; ++i) {
            if ((i != 0 || j != 0) &&
                std::hypot(static_cast<double>(i), static_cast<double>(j)) * cell <=
                    params.tipRadiusMm + 1e-6) {
                offsets.emplace_back(i, j);
            }
        }
    }

    for (int v = 0; v < nv; ++v) {
        for (int u = 0; u < nu; ++u) {
            const double t = top[static_cast<size_t>(v) * static_cast<size_t>(nu) + static_cast<size_t>(u)];
            if (t == -kInf) {
                continue;
            }
            double hi = -kInf;
            double lo = kInf;
            for (const auto& o : offsets) {
                const int uu = u + o.first;
                const int vv = v + o.second;
                if (uu < 0 || uu >= nu || vv < 0 || vv >= nv) {
                    continue;
                }
                const double t2 = top[static_cast<size_t>(vv) * static_cast<size_t>(nu) + static_cast<size_t>(uu)];
                if (t2 == -kInf) {
                    continue;
                }
                hi = std::max(hi, t2);
                lo = std::min(lo, t2);
            }
            if (t > hi && t - lo >= params.tipProminenceMm) {
                tips.emplace_back(x0 + (u + 0.5) * cell, y0 + (v + 0.5) * cell, t);
            }
        }
    }
    return tips;
}

double tukey(double r, double c) {
    if (std::abs(r) >= c) {
        return 0.0;
    }
    const double s = 1.0 - (r / c) * (r / c);
    return s * s;
}

// z = a x + b y + c with Tukey reweighting. Returns the plane's unit normal
// (+z side); `w` receives the final weights (> 0.5 = agrees with the plane).
Vec3 fitPlaneRobust(const std::vector<Vec3>& pts, std::vector<double>& w) {
    const size_t n = pts.size();
    w.assign(n, 1.0);
    Vec3 coef = Vec3::Zero();
    std::vector<double> res(n, 0.0);
    for (int it = 0; it < 10; ++it) {
        Mat3 ata = Mat3::Zero();
        Vec3 atb = Vec3::Zero();
        for (size_t i = 0; i < n; ++i) {
            const Vec3 row(pts[i].x(), pts[i].y(), 1.0);
            ata += w[i] * (row * row.transpose());
            atb += (w[i] * pts[i].z()) * row;
        }
        const Vec3 sol = ata.colPivHouseholderQr().solve(atb);
        if (!sol.allFinite()) {
            break;
        }
        coef = sol;
        std::vector<double> active;
        for (size_t i = 0; i < n; ++i) {
            res[i] = pts[i].z() - (coef(0) * pts[i].x() + coef(1) * pts[i].y() + coef(2));
            if (w[i] > 0.0) {
                active.push_back(res[i]);
            }
        }
        const double centre = active.empty() ? median(res) : median(active);
        std::vector<double> dev(n);
        for (size_t i = 0; i < n; ++i) {
            dev[i] = std::abs(res[i] - centre);
        }
        const double s = 1.4826 * median(dev) + 1e-6;
        const double c = 4.685 * std::max(s, 0.75);
        for (size_t i = 0; i < n; ++i) {
            w[i] = tukey(res[i], c);
        }
    }
    return Vec3(-coef(0), -coef(1), 1.0).normalized();
}

// The occlusal SURFACE through the cusp tips - z as a quadratic in x and y,
// which follows the curves of Spee and Wilson - with Tukey reweighting.
struct Quadric {
    Eigen::Matrix<double, 6, 1> c = Eigen::Matrix<double, 6, 1>::Zero();
    double operator()(double x, double y) const {
        return c(0) + c(1) * x + c(2) * y + c(3) * x * x + c(4) * x * y + c(5) * y * y;
    }
};

Quadric fitQuadricRobust(const std::vector<Vec3>& pts, std::vector<double>& w) {
    Quadric q;
    const size_t n = pts.size();
    w.assign(n, 1.0);
    std::vector<double> res(n, 0.0);
    for (int it = 0; it < 10; ++it) {
        Eigen::Matrix<double, 6, 6> ata = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> atb = Eigen::Matrix<double, 6, 1>::Zero();
        for (size_t i = 0; i < n; ++i) {
            const double x = pts[i].x();
            const double y = pts[i].y();
            Eigen::Matrix<double, 6, 1> row;
            row << 1.0, x, y, x * x, x * y, y * y;
            ata += w[i] * (row * row.transpose());
            atb += (w[i] * pts[i].z()) * row;
        }
        const Eigen::Matrix<double, 6, 1> sol = ata.colPivHouseholderQr().solve(atb);
        if (!sol.allFinite()) {
            break;
        }
        q.c = sol;
        std::vector<double> active;
        for (size_t i = 0; i < n; ++i) {
            res[i] = pts[i].z() - q(pts[i].x(), pts[i].y());
            if (w[i] > 0.0) {
                active.push_back(res[i]);
            }
        }
        if (active.empty()) {
            break;
        }
        const double centre = median(active);
        for (double& a : active) {
            a = std::abs(a - centre);
        }
        const double s = 1.4826 * median(active) + 1e-6;
        const double c = 4.685 * std::max(s, 0.75);
        for (size_t i = 0; i < n; ++i) {
            w[i] = tukey(res[i], c);
        }
    }
    return q;
}

// ---------------------------------------------------------------------------
// Levelling
// ---------------------------------------------------------------------------
struct Levelled {
    std::vector<Vec3> a;  // rotation * (p - centroid): +z occlusal
    Mat3 rotation = Mat3::Identity();
    Vec3 centroid = Vec3::Zero();
    bool valid = false;
    int tips = 0;
    double spreadMm = 0.0;
    std::string source = "none";
};

// The side from which the given faces are seen: maximises
// sum(area * max(0, n.d)). Fixed-point iteration from `start`.
Vec3 facingDirection(const std::vector<Vec3>& fn, const std::vector<double>& fa,
                     const std::vector<int>& faces, const Vec3& start) {
    Vec3 d = start.normalized();
    for (int it = 0; it < 20; ++it) {
        Vec3 nd = Vec3::Zero();
        for (const int f : faces) {
            const Vec3& n = fn[static_cast<size_t>(f)];
            if (n.dot(d) > 0.0) {
                nd += fa[static_cast<size_t>(f)] * n;
            }
        }
        const double len = nd.norm();
        if (len < 1e-12) {
            break;
        }
        nd /= len;
        if (nd.dot(d) > 1.0 - 1e-10) {
            break;
        }
        d = nd;
    }
    return d;
}

// Direction of least spread of the area-weighted surface in `use`.
Vec3 minVarianceAxis(const Mesh& m, const std::vector<double>& va, const std::vector<char>& use) {
    double wsum = 0.0;
    Vec3 c = Vec3::Zero();
    for (size_t i = 0; i < m.p.size(); ++i) {
        if (use[i] != 0) {
            c += va[i] * m.p[i];
            wsum += va[i];
        }
    }
    if (wsum <= 0.0) {
        return Vec3::UnitZ();
    }
    c /= wsum;
    double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
    for (size_t i = 0; i < m.p.size(); ++i) {
        if (use[i] == 0) {
            continue;
        }
        const double w = va[i];
        const double dx = m.p[i].x() - c.x();
        const double dy = m.p[i].y() - c.y();
        const double dz = m.p[i].z() - c.z();
        xx += w * dx * dx;
        xy += w * dx * dy;
        xz += w * dx * dz;
        yy += w * dy * dy;
        yz += w * dy * dz;
        zz += w * dz * dz;
    }
    Mat3 cov;
    cov << xx, xy, xz, xy, yy, yz, xz, yz, zz;
    Eigen::SelfAdjointEigenSolver<Mat3> es(cov);
    return es.eigenvectors().col(0);
}

// Re-levels `a` (in place) to the robust plane through its cusp tips, a few
// rounds. Returns the tips that agree with the final plane - empty if there
// were never enough to define one.
std::vector<Vec3> refineToCuspPlane(std::vector<Vec3>& a, Mat3& rotation,
                                    const std::vector<char>& use, const Params& params) {
    std::vector<Vec3> inliers;
    std::vector<Vec3> pts;
    for (int round = 0; round < 4; ++round) {
        pts.clear();
        for (size_t i = 0; i < a.size(); ++i) {
            if (use[i] != 0) {
                pts.push_back(a[i]);
            }
        }
        const std::vector<Vec3> tips = cuspTips(pts, params);
        if (static_cast<int>(tips.size()) < params.minCuspTips) {
            return {};
        }
        std::vector<double> w;
        const Vec3 n = fitPlaneRobust(tips, w);
        const double tilt = radToDeg(std::acos(std::clamp(n.z(), -1.0, 1.0)));
        if (tilt > params.maxTiltStepDeg) {
            break;
        }
        const Mat3 r2 = rotationTaking(n, Vec3::UnitZ());
        rotateInPlace(a, r2);
        rotation = r2 * rotation;
        inliers.clear();
        for (size_t k = 0; k < tips.size(); ++k) {
            if (w[k] > 0.5) {
                inliers.push_back(r2 * tips[k]);
            }
        }
        if (tilt < 0.2) {
            break;
        }
    }
    return inliers;
}

Levelled levelMesh(const Mesh& m, const std::vector<Vec3>& fn, const std::vector<double>& fa,
                   const std::vector<double>& va, const std::vector<char>& flatVertex,
                   const std::vector<double>& rough, const Params& params) {
    Levelled best;
    const size_t nv = m.p.size();

    // The rough part of the surface is the teeth.
    std::vector<double> candidatesRough;
    candidatesRough.reserve(nv);
    for (size_t i = 0; i < nv; ++i) {
        if (flatVertex[i] == 0) {
            candidatesRough.push_back(rough[i]);
        }
    }
    const double threshold = quantile(candidatesRough, params.roughQuantile);
    std::vector<char> roughVertex(nv, 0);
    std::vector<char> nonFlat(nv, 0);
    for (size_t i = 0; i < nv; ++i) {
        nonFlat[i] = flatVertex[i] == 0;
        roughVertex[i] = nonFlat[i] != 0 && rough[i] >= threshold;
    }
    std::vector<int> roughFaces;
    Vec3 facing = Vec3::Zero();
    for (size_t f = 0; f < m.tri.size(); ++f) {
        const auto& t = m.tri[f];
        if (roughVertex[static_cast<size_t>(t[0])] != 0 && roughVertex[static_cast<size_t>(t[1])] != 0 &&
            roughVertex[static_cast<size_t>(t[2])] != 0) {
            roughFaces.push_back(static_cast<int>(f));
            facing += fa[f] * fn[f];
        }
    }
    if (roughFaces.empty() || facing.norm() < 1e-9) {
        return best;
    }
    const Vec3 facingDir = facing.normalized();

    const std::pair<const char*, Vec3> candidates[3] = {
        {"facing", facingDirection(fn, fa, roughFaces, facingDir)},
        {"pca-all", minVarianceAxis(m, va, nonFlat)},
        {"pca-rough", minVarianceAxis(m, va, roughVertex)},
    };

    Vec3 centroid = Vec3::Zero();
    for (const Vec3& q : m.p) {
        centroid += q;
    }
    centroid /= static_cast<double>(std::max<size_t>(1, nv));

    // Each candidate is refined to its own cusp plane. A valid occlusal plane
    // has its tips spread over an arch - not along one edge or one side - and
    // leaves the teeth facing up; among the valid ones the most tips wins.
    bool haveBest = false;
    for (const auto& candidate : candidates) {
        Vec3 d = candidate.second;
        if (d.dot(facing) < 0.0) {
            d = -d;  // teeth face up
        }
        Mat3 rotation = rotationTaking(d, Vec3::UnitZ());
        std::vector<Vec3> a(nv);
        for (size_t i = 0; i < nv; ++i) {
            a[i] = m.p[i] - centroid;
        }
        rotateInPlace(a, rotation);
        const std::vector<Vec3> tips = refineToCuspPlane(a, rotation, nonFlat, params);

        const Vec3 up = rotation.transpose() * Vec3::UnitZ();
        const double vsFacing = radToDeg(std::acos(std::clamp(up.dot(facingDir), -1.0, 1.0)));
        double spread = 0.0;
        const int numTips = static_cast<int>(tips.size());
        if (numTips >= params.minCuspTips) {
            double mx = 0.0, my = 0.0;
            for (const Vec3& t : tips) {
                mx += t.x();
                my += t.y();
            }
            mx /= numTips;
            my /= numTips;
            double cxx = 0.0, cxy = 0.0, cyy = 0.0;
            for (const Vec3& t : tips) {
                cxx += (t.x() - mx) * (t.x() - mx);
                cxy += (t.x() - mx) * (t.y() - my);
                cyy += (t.y() - my) * (t.y() - my);
            }
            cxx /= (numTips - 1);
            cxy /= (numTips - 1);
            cyy /= (numTips - 1);
            const double minor = 0.5 * (cxx + cyy) -
                                 std::sqrt(0.25 * (cxx - cyy) * (cxx - cyy) + cxy * cxy);
            spread = std::sqrt(std::max(minor, 0.0));
        }
        const bool ok = numTips >= params.minCuspTips && spread >= params.minTipSpreadMm &&
                        vsFacing <= params.maxFacingDeviationDeg;

        if (!haveBest || (ok && !best.valid) || (ok == best.valid && numTips > best.tips)) {
            haveBest = true;
            best.a = std::move(a);
            best.rotation = rotation;
            best.centroid = centroid;
            best.valid = ok;
            best.tips = numTips;
            best.spreadMm = spread;
            best.source = candidate.first;
        }
    }
    return best;
}

// Mean height of an open scan's free edge minus the mean height of the whole
// (non-flat) surface, in the levelled frame. The free edge is the gum or
// flange edge, so for a correctly levelled scan this is negative. NaN when the
// edge is too short to say anything.
double freeEdgeOffsetMm(const Levelled& lev, const Graph& g, const std::vector<char>& flatVertex) {
    double all = 0.0, edge = 0.0;
    int numAll = 0, numEdge = 0;
    for (size_t i = 0; i < lev.a.size(); ++i) {
        if (flatVertex[i] != 0) {
            continue;
        }
        all += lev.a[i].z();
        ++numAll;
        if (g.boundary[i] != 0) {
            edge += lev.a[i].z();
            ++numEdge;
        }
    }
    if (numEdge < 100 || numAll == 0) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return edge / numEdge - all / numAll;
}

// ---------------------------------------------------------------------------
// Segmentation
// ---------------------------------------------------------------------------
// out = A v on the free vertices, where A is the graph Laplacian with the
// seeds' rows and columns removed (their values enter through the right-hand
// side instead).
void applyReducedLaplacian(const Graph& g, const double* w, const char* seed,
                           const double* degree, const double* v, double* out, int nv) {
    const int* off = g.off.data();
    const int* nbr = g.nbr.data();
    const int* edgeOf = g.edgeOf.data();
#pragma omp parallel for
    for (int i = 0; i < nv; ++i) {
        if (seed[i] != 0) {
            out[i] = 0.0;
            continue;
        }
        double s = 0.0;
        const int end = off[i + 1];
        for (int k = off[i]; k < end; ++k) {
            const int j = nbr[k];
            if (seed[j] == 0) {
                s += w[edgeOf[k]] * v[j];
            }
        }
        out[i] = degree[i] * v[i] - s;
    }
}

double dot(const double* a, const double* b, int n) {
    double s = 0.0;
#pragma omp parallel for reduction(+ : s)
    for (int i = 0; i < n; ++i) {
        s += a[i] * b[i];
    }
    return s;
}

// Probability that a random walk from each vertex reaches a tooth seed (seed
// value 1) before a gum seed (value 2). Jacobi-preconditioned conjugate
// gradients on the reduced graph Laplacian. Raw pointers throughout: release
// builds here are /Od, and this is the hottest loop of the crop.
std::vector<double> randomWalker(const Graph& g, const std::vector<double>& weights,
                                 const std::vector<char>& seeds, double tolerance,
                                 int maxIterations, int& iterations) {
    const int nv = static_cast<int>(g.off.size()) - 1;
    const size_t n = static_cast<size_t>(nv);
    const double* w = weights.data();
    const char* seed = seeds.data();
    const int* off = g.off.data();
    const int* nbr = g.nbr.data();
    const int* edgeOf = g.edgeOf.data();

    std::vector<double> degree(n, 0.0), fixedValue(n, 0.0), b(n, 0.0);
    double* dg = degree.data();
    double* fv = fixedValue.data();
    double* bp = b.data();
    for (int i = 0; i < nv; ++i) {
        fv[i] = seed[i] == 1 ? 1.0 : 0.0;
    }
#pragma omp parallel for
    for (int i = 0; i < nv; ++i) {
        double d = 0.0, s = 0.0;
        const int end = off[i + 1];
        for (int k = off[i]; k < end; ++k) {
            const double we = w[edgeOf[k]];
            d += we;
            s += we * fv[nbr[k]];
        }
        dg[i] = std::max(d, 1e-12);
        bp[i] = seed[i] != 0 ? 0.0 : s;
    }

    std::vector<double> u(n, 0.0), r(b), z(n, 0.0), p(n, 0.0), ap(n, 0.0);
    double* up = u.data();
    double* rp = r.data();
    double* zp = z.data();
    double* pp = p.data();
    double* app = ap.data();

    double rz = 0.0;
#pragma omp parallel for reduction(+ : rz)
    for (int i = 0; i < nv; ++i) {
        zp[i] = rp[i] / dg[i];
        pp[i] = zp[i];
        rz += rp[i] * zp[i];
    }
    const double bNorm = std::sqrt(dot(bp, bp, nv)) + 1e-30;
    iterations = 0;
    for (int it = 0; it < maxIterations; ++it) {
        iterations = it;
        applyReducedLaplacian(g, w, seed, dg, pp, app, nv);
        const double alpha = rz / std::max(dot(pp, app, nv), 1e-30);
        double rr = 0.0;
#pragma omp parallel for reduction(+ : rr)
        for (int i = 0; i < nv; ++i) {
            up[i] += alpha * pp[i];
            rp[i] -= alpha * app[i];
            rr += rp[i] * rp[i];
        }
        if (std::sqrt(rr) < tolerance * bNorm) {
            break;
        }
        double rzNext = 0.0;
#pragma omp parallel for reduction(+ : rzNext)
        for (int i = 0; i < nv; ++i) {
            zp[i] = rp[i] / dg[i];
            rzNext += rp[i] * zp[i];
        }
        const double beta = rzNext / rz;
#pragma omp parallel for
        for (int i = 0; i < nv; ++i) {
            pp[i] = zp[i] + beta * pp[i];
        }
        rz = rzNext;
    }

    std::vector<double> prob(n);
    for (int i = 0; i < nv; ++i) {
        prob[static_cast<size_t>(i)] = seed[i] != 0 ? fv[i] : std::clamp(up[i], 0.0, 1.0);
    }
    return prob;
}

// Tooth (1) / gum (0) per vertex of the levelled mesh. False if the occlusal
// surface could not be fitted.
bool segmentTeeth(const Mesh& m, const Graph& g, const std::vector<Vec3>& a,
                  const std::vector<char>& flatVertex, const std::vector<Vec3>& creaseNormals,
                  const Params& params, std::vector<char>& tooth, int& iterations) {
    const size_t nv = m.p.size();

    // The occlusal surface through the cusp tips.
    std::vector<Vec3> pts;
    for (size_t i = 0; i < nv; ++i) {
        if (flatVertex[i] == 0) {
            pts.push_back(a[i]);
        }
    }
    // A quadric has 6 coefficients, so it needs at least 6 tips whatever the
    // levelling settled for.
    const int minTips = std::max(6, params.minCuspTips);
    const std::vector<Vec3> tips = cuspTips(pts, params);
    if (static_cast<int>(tips.size()) < minTips) {
        return false;
    }
    std::vector<double> tipWeight;
    const Quadric surface = fitQuadricRobust(tips, tipWeight);
    std::vector<Vec3> goodTips;
    for (size_t k = 0; k < tips.size(); ++k) {
        if (tipWeight[k] > 0.5) {
            goodTips.push_back(tips[k]);
        }
    }
    if (static_cast<int>(goodTips.size()) < minTips) {
        return false;
    }

    // Seeds: 1 = tooth, 2 = gum, 0 = free.
    std::vector<char> seed(nv, 0);
    const double tipR2 = params.tipSeedRadiusMm * params.tipSeedRadiusMm;
    const int n = static_cast<int>(nv);
#pragma omp parallel for
    for (int ii = 0; ii < n; ++ii) {
        const size_t i = static_cast<size_t>(ii);
        const Vec3& q = a[i];
        const double h = q.z() - surface(q.x(), q.y());  // above the occlusal surface
        double nearest = kInf;                           // to a tip, horizontally
        bool atTip = false;
        for (const Vec3& t : goodTips) {
            const double dx = q.x() - t.x();
            const double dy = q.y() - t.y();
            const double dz = q.z() - t.z();
            nearest = std::min(nearest, std::sqrt(dx * dx + dy * dy));
            atTip = atTip || dx * dx + dy * dy + dz * dz <= tipR2;
        }
        const bool flat = flatVertex[i] != 0;
        // Anything within a millimetre or two of the occlusal surface, inside
        // the arch, is the top of a crown.
        if (atTip || (h >= -params.envelopeBandMm && nearest <= params.envelopeReachMm && !flat)) {
            seed[i] = 1;
        } else if (h < -params.gumDepthMm || nearest > params.farFromTipsMm ||
                   (g.boundary[i] != 0 && h < -params.boundaryGumDepthMm) || flat) {
            seed[i] = 2;
        }
    }

    // Edge weights: concave creases slow the walk down; convex and flat
    // surface does not.
    const std::vector<double> kappa = edgeCurvature(m, g, creaseNormals);
    std::vector<double> w(kappa.size());
    for (size_t e = 0; e < kappa.size(); ++e) {
        const double concavity = std::max(0.0, -kappa[e]);
        w[e] = std::max(std::exp(-params.creaseBetaMm * concavity), params.creaseWeightFloor);
    }

    const std::vector<double> prob = randomWalker(g, w, seed, params.solverTolerance,
                                                  params.solverMaxIterations, iterations);
    tooth.assign(nv, 0);
    for (size_t i = 0; i < nv; ++i) {
        tooth[i] = prob[i] > 0.5;
    }
    return true;
}

vtkSmartPointer<vtkPolyData> crownPolyData(const Mesh& m, const std::vector<char>& tooth,
                                           const std::vector<double>& faceArea, int& numPoints,
                                           double& areaMm2) {
    vtkNew<vtkPoints> points;
    std::vector<vtkIdType> remap(m.p.size(), -1);
    for (size_t i = 0; i < m.p.size(); ++i) {
        if (tooth[i] != 0) {
            remap[i] = points->InsertNextPoint(m.p[i].x(), m.p[i].y(), m.p[i].z());
        }
    }
    vtkNew<vtkCellArray> polys;
    areaMm2 = 0.0;
    for (size_t f = 0; f < m.tri.size(); ++f) {
        const vtkIdType a = remap[static_cast<size_t>(m.tri[f][0])];
        const vtkIdType b = remap[static_cast<size_t>(m.tri[f][1])];
        const vtkIdType c = remap[static_cast<size_t>(m.tri[f][2])];
        if (a < 0 || b < 0 || c < 0) {
            continue;
        }
        polys->InsertNextCell(3);
        polys->InsertCellPoint(a);
        polys->InsertCellPoint(b);
        polys->InsertCellPoint(c);
        areaMm2 += faceArea[f];
    }
    auto out = vtkSmartPointer<vtkPolyData>::New();
    out->SetPoints(points);
    out->SetPolys(polys);
    numPoints = static_cast<int>(points->GetNumberOfPoints());
    return out;
}

// Out-of-range settings would index out of bounds or divide by zero further
// down, so each is clamped to the nearest value that is safe.
Params sanitized(Params p) {
    p.junkMinAreaFraction = std::clamp(p.junkMinAreaFraction, 0.0, 1.0);
    p.junkMinThicknessMm = std::max(0.0, p.junkMinThicknessMm);
    p.flatMinAreaMm2 = std::max(0.0, p.flatMinAreaMm2);
    p.flatMaxAngleDeg = std::clamp(p.flatMaxAngleDeg, 0.0, 90.0);
    p.roughnessScaleMm = std::max(0.05, p.roughnessScaleMm);
    p.roughQuantile = std::clamp(p.roughQuantile, 0.0, 1.0);
    p.windingEvidenceMm = std::max(0.0, p.windingEvidenceMm);
    p.tipCellMm = std::max(0.25, p.tipCellMm);
    p.tipRadiusMm = std::max(p.tipCellMm, p.tipRadiusMm);
    p.tipProminenceMm = std::max(0.0, p.tipProminenceMm);
    p.minCuspTips = std::max(3, p.minCuspTips);
    p.minTipSpreadMm = std::max(0.0, p.minTipSpreadMm);
    p.maxFacingDeviationDeg = std::clamp(p.maxFacingDeviationDeg, 0.0, 180.0);
    p.maxTiltStepDeg = std::clamp(p.maxTiltStepDeg, 0.0, 180.0);
    p.creaseScaleMm = std::max(0.05, p.creaseScaleMm);
    p.creaseBetaMm = std::max(0.0, p.creaseBetaMm);
    p.creaseWeightFloor = std::clamp(p.creaseWeightFloor, 1e-9, 1.0);
    p.tipSeedRadiusMm = std::max(0.0, p.tipSeedRadiusMm);
    p.solverTolerance = std::clamp(p.solverTolerance, 1e-12, 1e-1);
    p.solverMaxIterations = std::max(1, p.solverMaxIterations);
    return p;
}

double signedVolume(const Mesh& m) {
    double v = 0.0;
    for (const auto& t : m.tri) {
        const Vec3& a = m.p[static_cast<size_t>(t[0])];
        const Vec3& b = m.p[static_cast<size_t>(t[1])];
        const Vec3& c = m.p[static_cast<size_t>(t[2])];
        v += a.dot(b.cross(c));
    }
    return v / 6.0;
}

// Area share of the rough (tooth) faces that face away from occlusal-up, among
// those facing clearly up or down. One arch: its crowns face up. Both arches in
// occlusion: the other arch's crowns face down.
double downFacingRoughShare(const Mesh& m, const std::vector<Vec3>& fnOriented, const std::vector<double>& fa,
                            const std::vector<double>& rough, const std::vector<char>& flatFace,
                            const Vec3& up, double roughQuantile) {
    std::vector<double> faceRough(m.tri.size(), 0.0);
    std::vector<double> values;
    values.reserve(m.tri.size());
    for (size_t f = 0; f < m.tri.size(); ++f) {
        if (flatFace[f] != 0) {
            continue;
        }
        const auto& t = m.tri[f];
        faceRough[f] = (rough[static_cast<size_t>(t[0])] + rough[static_cast<size_t>(t[1])] +
                        rough[static_cast<size_t>(t[2])]) / 3.0;
        values.push_back(faceRough[f]);
    }
    if (values.empty()) {
        return 0.0;
    }
    const double threshold = quantile(values, roughQuantile);
    double upArea = 0.0, downArea = 0.0;
    for (size_t f = 0; f < m.tri.size(); ++f) {
        if (flatFace[f] != 0 || faceRough[f] < threshold) {
            continue;
        }
        const double d = fnOriented[f].dot(up);
        if (d > 0.5) {
            upArea += fa[f];
        } else if (d < -0.5) {
            downArea += fa[f];
        }
    }
    return upArea + downArea > 0.0 ? downArea / (upArea + downArea) : 0.0;
}

}  // namespace

StlCrownSegmenter::Result StlCrownSegmenter::run(vtkPolyData* stl, const Params& requested,
                                                 bool segment) {
    const Params params = sanitized(requested);
    Result res;
    const auto started = std::chrono::steady_clock::now();
    auto finish = [&res, &started](const std::string& text) {
        res.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        std::ostringstream s;
        s << std::fixed << std::setprecision(1) << text << " (" << res.seconds << " s)";
        res.summary = s.str();
    };

    Mesh raw;
    if (stl == nullptr || !toMesh(stl, raw)) {
        finish("no triangles in the STL");
        return res;
    }
    res.inputPoints = static_cast<int>(raw.p.size());

    int dropped = 0;
    const Mesh m = dropJunkPieces(raw, params, dropped);
    res.droppedPieces = dropped;
    if (m.tri.empty()) {
        finish("nothing left after removing junk pieces");
        return res;
    }
    const Graph g = buildGraph(m);
    res.closedMesh = g.closed;

    std::vector<Vec3> fn;
    std::vector<double> fa;
    faceGeometry(m, fn, fa);
    const std::vector<double> va = vertexAreas(m, fa);

    // STL triangles face outward by convention. A closed mesh can prove it:
    // its signed volume is positive.
    bool reversed = g.closed && signedVolume(m) < 0.0;

    const std::vector<char> flatFace = flatFaces(m, g, fn, fa, params);
    std::vector<char> flatVertex(m.p.size(), 0);
    for (size_t f = 0; f < m.tri.size(); ++f) {
        if (flatFace[f] != 0) {
            res.flatAreaMm2 += fa[f];
            for (int k = 0; k < 3; ++k) {
                flatVertex[static_cast<size_t>(m.tri[f][static_cast<size_t>(k)])] = 1;
            }
        }
    }

    // Roughness is |curvature|, which no orientation question affects.
    const double edgeMm = medianEdgeLength(m, g);
    const std::vector<double> rough = roughness(
        g, edgeCurvature(m, g,
                         smoothedNormals(m, g, smoothingIterations(params.roughnessScaleMm, edgeMm),
                                         false)));

    auto oriented = [&fn](bool flip) {
        std::vector<Vec3> out(fn.size());
        for (size_t f = 0; f < fn.size(); ++f) {
            out[f] = flip ? Vec3(-fn[f]) : fn[f];
        }
        return out;
    };
    Levelled lev = levelMesh(m, oriented(reversed), fa, va, flatVertex, rough, params);

    // An open scan cannot prove its winding, but its free edge must end up
    // below the teeth. Either orientation puts the edge on one side of the
    // mean, so a bare above/below test would flip any scan whose edge happens
    // to sit high; the winding is reversed only on clear evidence both ways.
    double edgeOffset = g.closed ? std::numeric_limits<double>::quiet_NaN()
                                 : freeEdgeOffsetMm(lev, g, flatVertex);
    if (std::isfinite(edgeOffset) && edgeOffset > params.windingEvidenceMm) {
        Levelled other = levelMesh(m, oriented(!reversed), fa, va, flatVertex, rough, params);
        const double otherOffset = freeEdgeOffsetMm(other, g, flatVertex);
        if (other.valid && std::isfinite(otherOffset) &&
            otherOffset < -params.windingEvidenceMm) {
            lev = std::move(other);
            reversed = !reversed;
            edgeOffset = otherOffset;
        }
    }
    res.windingReversed = reversed;
    res.levelled = lev.valid;
    res.cuspTips = lev.tips;
    res.tipSpreadMm = lev.spreadMm;
    res.axisSource = lev.source;
    const Vec3 up = lev.rotation.transpose() * Vec3::UnitZ();
    res.occlusalUpWorld[0] = up.x();
    res.occlusalUpWorld[1] = up.y();
    res.occlusalUpWorld[2] = up.z();
    res.downFacingShare = downFacingRoughShare(m, oriented(reversed), fa, rough, flatFace, up, params.roughQuantile);
    res.bothArches = lev.valid && res.downFacingShare > params.bothArchesMaxDownShare;

    std::ostringstream head;
    head << std::fixed << std::setprecision(1);
    head << (lev.valid ? "levelled" : "NOT levelled") << " on " << lev.tips << " cusp tips (axis "
         << lev.source << ", spread " << lev.spreadMm << " mm)";
    if (res.closedMesh) {
        head << ", closed mesh";
    }
    if (reversed) {
        head << ", inward winding";
    }
    if (std::isfinite(edgeOffset)) {
        head << ", free edge " << edgeOffset << " mm from mean";
        if (edgeOffset > 0.0) {
            head << " [ABOVE - check up/down]";
        }
    }
    if (res.bothArches) {
        head << ", " << std::setprecision(0) << 100.0 * res.downFacingShare
             << "% of the tooth surface faces down [BOTH ARCHES?]" << std::setprecision(1);
    }
    if (dropped > 0) {
        head << ", " << dropped << " junk piece(s) dropped";
    }
    if (res.flatAreaMm2 > 0.0) {
        head << ", " << std::setprecision(0) << res.flatAreaMm2 << " mm2 flat set aside";
    }

    if (!segment || !lev.valid) {
        finish(head.str());
        return res;
    }

    const std::vector<Vec3> creaseNormals =
        smoothedNormals(m, g, smoothingIterations(params.creaseScaleMm, edgeMm), reversed);
    std::vector<char> tooth;
    int iterations = 0;
    if (!segmentTeeth(m, g, lev.a, flatVertex, creaseNormals, params, tooth, iterations)) {
        finish(head.str() + "; occlusal surface could not be fitted");
        return res;
    }
    res.solverIterations = iterations;
    res.crowns = crownPolyData(m, tooth, fa, res.crownPoints, res.crownAreaMm2);
    res.plausible = res.crownPoints > 0 && res.crownAreaMm2 >= params.minCrownAreaMm2 &&
                    res.crownAreaMm2 <= params.maxCrownAreaMm2;

    std::ostringstream tail;
    tail << std::fixed << std::setprecision(0) << "; crowns " << res.crownAreaMm2 << " mm2, "
         << res.crownPoints << "/" << res.inputPoints << " points, " << iterations
         << " solver iterations" << (res.plausible ? "" : " [IMPLAUSIBLE]");
    finish(head.str() + tail.str());
    return res;
}

}  // namespace ImageRegistration
