#include "toothlabelvolume.h"

#include <vtkCellArray.h>
#include <vtkIdList.h>
#include <vtkNIFTIImageReader.h>
#include <vtkNew.h>
#include <vtkPoints.h>

#include <QDir>
#include <QFileInfo>
#include <QString>

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <sstream>

namespace ImageRegistration {
namespace {

constexpr uint8_t kLabelMask = 0x07;
constexpr uint8_t kFlagShell = 0x08;
constexpr uint8_t kFlagShellDilated = 0x10;

// Three bits are reserved for the label, so anything above this cannot be
// packed alongside the flags. Guards against an upstream relabelling.
constexpr int kMaxLabel = 7;

constexpr const char* kLabelFileName = "temp_seg_5class.nii.gz";

// A signed axis mapping from DICOM index space to label index space. Only i/j
// may swap: a swap involving k is ruled out by the dimensions (538x538x403),
// and the i/j swap is only ever offered when nx == ny.
struct Candidate {
    bool swapIJ = false;
    bool flipI = false;
    bool flipJ = false;
    bool flipK = false;
};

struct JawHypothesis {
    Jaw jaw = Jaw::Unknown;
    int boneLabel = 0;
    int teethLabel = 0;
};

// The two exports the upstream pipeline writes. Verified on all four reference
// patients: the non-air region of `Mandible` is EXACTLY labels {2,4} and of
// `Maxilla` exactly {1,3}, intersection == both counts, zero remainder.
const JawHypothesis kHypotheses[2] = {
    {Jaw::Mandible, 2, 4},
    {Jaw::Maxilla, 1, 3},
};

struct Grid {
    int nx = 0;
    int ny = 0;
    int nz = 0;

    inline size_t offset(int i, int j, int k) const {
        return (static_cast<size_t>(k) * ny + static_cast<size_t>(j)) * nx +
               static_cast<size_t>(i);
    }
};

inline void mapIndex(const Candidate& c, const Grid& g, int i, int j, int k, int& li,
                     int& lj, int& lk) {
    li = c.flipI ? (g.nx - 1 - i) : i;
    lj = c.flipJ ? (g.ny - 1 - j) : j;
    lk = c.flipK ? (g.nz - 1 - k) : k;
    if (c.swapIJ) {
        std::swap(li, lj);
    }
}

std::vector<Candidate> buildCandidates(const Grid& g) {
    std::vector<Candidate> out;
    const int swaps = (g.nx == g.ny) ? 2 : 1;
    for (int s = 0; s < swaps; ++s) {
        for (int fi = 0; fi < 2; ++fi) {
            for (int fj = 0; fj < 2; ++fj) {
                for (int fk = 0; fk < 2; ++fk) {
                    Candidate c;
                    c.swapIJ = (s == 1);
                    c.flipI = (fi == 1);
                    c.flipJ = (fj == 1);
                    c.flipK = (fk == 1);
                    out.push_back(c);
                }
            }
        }
    }
    return out;
}

// Scores every (orientation, jaw) pair by Dice between the loaded volume's
// non-air region and the hypothesised jaw's label set. The true pairing scores
// 1.00 on the reference data; the best rival scores 0.39.
template <typename T>
bool searchOrientation(const T* dicom, const uint8_t* label, const Grid& g, double airCut,
                       const ToothLabelVolume::Params& prm, Candidate& bestCand,
                       JawHypothesis& bestHyp, double& bestDice, double& runnerUpDice) {
    const int stride = std::max(1, prm.orientationStride);

    long occupied = 0;
    for (int k = 0; k < g.nz; k += stride) {
        for (int j = 0; j < g.ny; j += stride) {
            for (int i = 0; i < g.nx; i += stride) {
                if (static_cast<double>(dicom[g.offset(i, j, k)]) > airCut) {
                    ++occupied;
                }
            }
        }
    }
    if (occupied == 0) {
        return false;
    }

    bestDice = -1.0;
    runnerUpDice = -1.0;

    for (const Candidate& c : buildCandidates(g)) {
        long inter[2] = {0, 0};
        long labCount[2] = {0, 0};

        for (int k = 0; k < g.nz; k += stride) {
            for (int j = 0; j < g.ny; j += stride) {
                for (int i = 0; i < g.nx; i += stride) {
                    int li = 0;
                    int lj = 0;
                    int lk = 0;
                    mapIndex(c, g, i, j, k, li, lj, lk);

                    const uint8_t lv = label[g.offset(li, lj, lk)];
                    if (lv == 0) {
                        continue;
                    }
                    const bool occ =
                        static_cast<double>(dicom[g.offset(i, j, k)]) > airCut;

                    for (int h = 0; h < 2; ++h) {
                        if (lv != kHypotheses[h].boneLabel &&
                            lv != kHypotheses[h].teethLabel) {
                            continue;
                        }
                        ++labCount[h];
                        if (occ) {
                            ++inter[h];
                        }
                    }
                }
            }
        }

        for (int h = 0; h < 2; ++h) {
            const double denom = static_cast<double>(occupied + labCount[h]);
            const double dice = denom > 0.0 ? 2.0 * static_cast<double>(inter[h]) / denom : 0.0;
            if (dice > bestDice) {
                runnerUpDice = bestDice;
                bestDice = dice;
                bestCand = c;
                bestHyp = kHypotheses[h];
            } else if (dice > runnerUpDice) {
                runnerUpDice = dice;
            }
        }
    }

    if (bestDice < prm.minDice) {
        return false;
    }
    if (runnerUpDice > 0.0 && bestDice < prm.minDiceRatio * runnerUpDice) {
        return false;
    }
    return true;
}

QString findLabelFile(const QString& dicomFolder) {
    const QFileInfo info(dicomFolder);
    const QDir parent = info.dir();

    // The pipeline writes the label file beside the Mandible/Maxilla folders.
    const QString beside = parent.filePath(kLabelFileName);
    if (QFileInfo(beside).isFile()) {
        return beside;
    }

    // Tolerate a layout where it sits inside the series folder instead.
    const QString inside = QDir(dicomFolder).filePath(kLabelFileName);
    if (QFileInfo(inside).isFile()) {
        return inside;
    }

    return QString();
}

}  // namespace

std::shared_ptr<ToothLabelVolume> ToothLabelVolume::loadFor(const std::string& dicomFolderPath,
                                                            vtkImageData* dicomVolume,
                                                            std::string* report) {
    // Inside a member function body the class is complete, so Params' default
    // member initializers are available here.
    return loadFor(dicomFolderPath, dicomVolume, report, Params());
}

std::shared_ptr<ToothLabelVolume> ToothLabelVolume::loadFor(const std::string& dicomFolderPath,
                                                           vtkImageData* dicomVolume,
                                                           std::string* report,
                                                           const Params& params) {
    std::ostringstream log;
    auto finish = [&](bool ok) {
        if (report != nullptr) {
            *report = log.str();
        }
        return ok;
    };

    if (dicomVolume == nullptr || dicomVolume->GetNumberOfPoints() == 0) {
        log << "No DICOM volume loaded; tooth labels not used.";
        finish(false);
        return nullptr;
    }

    const QString labelPath = findLabelFile(QString::fromStdString(dicomFolderPath));
    if (labelPath.isEmpty()) {
        log << "No " << kLabelFileName << " beside the DICOM folder; "
            << "falling back to the threshold path.";
        finish(false);
        return nullptr;
    }

    const std::string labelPathUtf8 = labelPath.toUtf8().constData();

    vtkNew<vtkNIFTIImageReader> reader;
    if (reader->CanReadFile(labelPathUtf8.c_str()) == 0) {
        log << "vtkNIFTIImageReader cannot read " << labelPathUtf8 << ".";
        finish(false);
        return nullptr;
    }
    reader->SetFileName(labelPathUtf8.c_str());
    reader->Update();

    vtkImageData* labelImage = reader->GetOutput();
    if (labelImage == nullptr || labelImage->GetNumberOfPoints() == 0) {
        log << "Label file read produced no voxels: " << labelPathUtf8 << ".";
        finish(false);
        return nullptr;
    }

    int labDim[3] = {0, 0, 0};
    int dcmDim[3] = {0, 0, 0};
    labelImage->GetDimensions(labDim);
    dicomVolume->GetDimensions(dcmDim);
    if (labDim[0] != dcmDim[0] || labDim[1] != dcmDim[1] || labDim[2] != dcmDim[2]) {
        log << "Label grid " << labDim[0] << "x" << labDim[1] << "x" << labDim[2]
            << " does not match the DICOM grid " << dcmDim[0] << "x" << dcmDim[1] << "x"
            << dcmDim[2] << "; refusing the label file.";
        finish(false);
        return nullptr;
    }

    double labSp[3] = {0.0, 0.0, 0.0};
    double dcmSp[3] = {0.0, 0.0, 0.0};
    labelImage->GetSpacing(labSp);
    dicomVolume->GetSpacing(dcmSp);
    for (int a = 0; a < 3; ++a) {
        if (std::abs(std::abs(labSp[a]) - std::abs(dcmSp[a])) > 1.0e-3) {
            log << "Label spacing " << labSp[a] << " differs from DICOM spacing " << dcmSp[a]
                << " on axis " << a << "; refusing the label file.";
            finish(false);
            return nullptr;
        }
    }

    if (labelImage->GetScalarType() != VTK_UNSIGNED_CHAR &&
        labelImage->GetScalarType() != VTK_CHAR &&
        labelImage->GetScalarType() != VTK_SIGNED_CHAR) {
        log << "Label scalar type is " << labelImage->GetScalarTypeAsString()
            << ", expected 8-bit; refusing the label file.";
        finish(false);
        return nullptr;
    }

    const uint8_t* labelArray = static_cast<const uint8_t*>(labelImage->GetScalarPointer());
    if (labelArray == nullptr) {
        log << "Label scalar pointer is null; refusing the label file.";
        finish(false);
        return nullptr;
    }

    Grid grid;
    grid.nx = dcmDim[0];
    grid.ny = dcmDim[1];
    grid.nz = dcmDim[2];
    const size_t voxelCount =
        static_cast<size_t>(grid.nx) * static_cast<size_t>(grid.ny) * static_cast<size_t>(grid.nz);

    // Anything above kMaxLabel cannot be packed alongside the flag bits.
    uint8_t maxLabel = 0;
    for (size_t t = 0; t < voxelCount; ++t) {
        if (labelArray[t] > maxLabel) {
            maxLabel = labelArray[t];
        }
    }
    if (maxLabel > kMaxLabel) {
        log << "Label file contains value " << static_cast<int>(maxLabel)
            << ", above the supported maximum of " << kMaxLabel
            << "; refusing the label file.";
        finish(false);
        return nullptr;
    }

    // Background in a masked export is a single constant at the bottom of the
    // range, so "min + 100" adapts to a series that is not in true Hounsfield
    // units instead of hardcoding -900.
    double range[2] = {0.0, 0.0};
    dicomVolume->GetScalarRange(range);
    const double airCut = range[0] + 100.0;

    Candidate cand;
    JawHypothesis hyp;
    double bestDice = 0.0;
    double runnerUpDice = 0.0;
    bool resolved = false;

    switch (dicomVolume->GetScalarType()) {
        vtkTemplateMacro(resolved = searchOrientation(
                             static_cast<const VTK_TT*>(dicomVolume->GetScalarPointer()),
                             labelArray, grid, airCut, params, cand, hyp, bestDice,
                             runnerUpDice));
        default:
            resolved = false;
            break;
    }

    if (!resolved) {
        log << "Could not match the label file to the loaded volume "
            << "(best Dice " << bestDice << ", runner-up " << runnerUpDice
            << "); refusing the label file.";
        finish(false);
        return nullptr;
    }

    std::shared_ptr<ToothLabelVolume> self(new ToothLabelVolume());
    self->m_params = params;
    self->m_dim[0] = grid.nx;
    self->m_dim[1] = grid.ny;
    self->m_dim[2] = grid.nz;
    dicomVolume->GetExtent(self->m_ext);
    dicomVolume->GetOrigin(self->m_origin);
    dicomVolume->GetSpacing(self->m_spacing);
    self->m_jaw = hyp.jaw;
    self->m_boneLabel = hyp.boneLabel;
    self->m_teethLabel = hyp.teethLabel;
    self->m_dice = bestDice;

    // k increases superiorly in this series (ImagePositionPatient z runs from
    // -172.29 on slice 0 to 0.0 on slice 402), so mandibular crowns sit at
    // higher k and maxillary crowns at lower k - unless the winning orientation
    // reverses k, which flips the sense.
    const bool mandible = (hyp.jaw == Jaw::Mandible);
    self->m_crownTowardHigherK = (mandible != cand.flipK);

    // Materialise the labels in the DICOM volume's index order so every later
    // lookup is a plain array index with no per-point matrix work.
    self->m_voxel.assign(voxelCount, 0);
    for (int k = 0; k < grid.nz; ++k) {
        for (int j = 0; j < grid.ny; ++j) {
            for (int i = 0; i < grid.nx; ++i) {
                int li = 0;
                int lj = 0;
                int lk = 0;
                mapIndex(cand, grid, i, j, k, li, lj, lk);
                self->m_voxel[grid.offset(i, j, k)] =
                    static_cast<uint8_t>(labelArray[grid.offset(li, lj, lk)] & kLabelMask);
            }
        }
    }

    self->buildShell();
    self->buildCrestMap();
    self->validateCrownFraction();

    std::ostringstream s;
    s << (mandible ? "mandible" : "maxilla") << " (bone label " << hyp.boneLabel
      << ", teeth label " << hyp.teethLabel << "), orientation Dice "
      << std::fixed;
    s.precision(3);
    s << bestDice << " vs runner-up " << runnerUpDice << ", flips["
      << (cand.swapIJ ? "swapIJ " : "") << (cand.flipI ? "i" : "-")
      << (cand.flipJ ? "j" : "-") << (cand.flipK ? "k" : "-") << "], crest cut "
      << (self->m_crestCutActive ? "on" : "OFF") << " keeping " << self->m_crownFraction
      << " of the tooth label";
    self->m_summary = s.str();

    log << "Tooth labels loaded from " << labelPathUtf8 << ": " << self->m_summary;
    finish(true);
    return self;
}

void ToothLabelVolume::buildShell() {
    const int nx = m_dim[0];
    const int ny = m_dim[1];
    const int nz = m_dim[2];

    const Grid g{nx, ny, nz};
    const uint8_t teeth = static_cast<uint8_t>(m_teethLabel);

    // A shell voxel carries the teeth label and touches something that does
    // not. Because the label is solid, this is the outer tooth surface only -
    // there is no interior cavity to generate a second sheet.
    std::vector<size_t> shell;
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                const size_t t = g.offset(i, j, k);
                if ((m_voxel[t] & kLabelMask) != teeth) {
                    continue;
                }
                bool boundary = false;
                if (i == 0 || i == nx - 1 || j == 0 || j == ny - 1 || k == 0 || k == nz - 1) {
                    boundary = true;
                } else {
                    boundary = ((m_voxel[g.offset(i - 1, j, k)] & kLabelMask) != teeth) ||
                               ((m_voxel[g.offset(i + 1, j, k)] & kLabelMask) != teeth) ||
                               ((m_voxel[g.offset(i, j - 1, k)] & kLabelMask) != teeth) ||
                               ((m_voxel[g.offset(i, j + 1, k)] & kLabelMask) != teeth) ||
                               ((m_voxel[g.offset(i, j, k - 1)] & kLabelMask) != teeth) ||
                               ((m_voxel[g.offset(i, j, k + 1)] & kLabelMask) != teeth);
                }
                if (boundary) {
                    m_voxel[t] |= kFlagShell;
                    shell.push_back(t);
                }
            }
        }
    }

    // Stamp a ball of the requested radius around every shell voxel. The band
    // reaches inwards as well as outwards, but only by a fraction of a
    // millimetre - nowhere near the pulp.
    const int r = std::max(0, m_params.shellDilationVoxels);
    const int r2 = r * r;
    for (const size_t t : shell) {
        const int k = static_cast<int>(t / (static_cast<size_t>(nx) * ny));
        const int rem = static_cast<int>(t % (static_cast<size_t>(nx) * ny));
        const int j = rem / nx;
        const int i = rem % nx;

        for (int dk = -r; dk <= r; ++dk) {
            const int kk = k + dk;
            if (kk < 0 || kk >= nz) {
                continue;
            }
            for (int dj = -r; dj <= r; ++dj) {
                const int jj = j + dj;
                if (jj < 0 || jj >= ny) {
                    continue;
                }
                for (int di = -r; di <= r; ++di) {
                    if (di * di + dj * dj + dk * dk > r2) {
                        continue;
                    }
                    const int ii = i + di;
                    if (ii < 0 || ii >= nx) {
                        continue;
                    }
                    m_voxel[g.offset(ii, jj, kk)] |= kFlagShellDilated;
                }
            }
        }
    }
}

void ToothLabelVolume::buildCrestMap() {
    const int nx = m_dim[0];
    const int ny = m_dim[1];
    const int nz = m_dim[2];
    const Grid g{nx, ny, nz};
    const size_t nc = static_cast<size_t>(nx) * static_cast<size_t>(ny);

    const uint8_t bone = static_cast<uint8_t>(m_boneLabel);
    const uint8_t teeth = static_cast<uint8_t>(m_teethLabel);

    std::vector<int32_t> boneK(nc, -1);
    std::vector<int32_t> teethCount(nc, 0);
    std::vector<int32_t> teethMinK(nc, std::numeric_limits<int32_t>::max());
    std::vector<int32_t> teethMaxK(nc, -1);

    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            const size_t colBase = static_cast<size_t>(j) * nx;
            for (int i = 0; i < nx; ++i) {
                const uint8_t lv = m_voxel[g.offset(i, j, k)] & kLabelMask;
                const size_t c = colBase + static_cast<size_t>(i);
                if (lv == bone) {
                    // The crest is the bone extreme on the crown side.
                    if (m_crownTowardHigherK) {
                        if (k > boneK[c]) {
                            boneK[c] = k;
                        }
                    } else if (boneK[c] < 0 || k < boneK[c]) {
                        boneK[c] = k;
                    }
                } else if (lv == teeth) {
                    ++teethCount[c];
                    if (k < teethMinK[c]) {
                        teethMinK[c] = k;
                    }
                    if (k > teethMaxK[c]) {
                        teethMaxK[c] = k;
                    }
                }
            }
        }
    }

    // 2D distance from the tooth footprint, so samples can be restricted to the
    // alveolar ring immediately around the teeth.
    std::vector<int32_t> dist(nc, std::numeric_limits<int32_t>::max());
    std::queue<size_t> q;
    for (size_t c = 0; c < nc; ++c) {
        if (teethCount[c] > 0) {
            dist[c] = 0;
            q.push(c);
        }
    }
    const int ringMax = std::max(m_params.crestRingMaxVoxels, m_params.shellDilationVoxels + 1);
    while (!q.empty()) {
        const size_t c = q.front();
        q.pop();
        if (dist[c] >= ringMax + 2) {
            continue;   // no consumer looks past this, so stop expanding
        }
        const int ci = static_cast<int>(c % nx);
        const int cj = static_cast<int>(c / nx);
        const int di[4] = {1, -1, 0, 0};
        const int dj[4] = {0, 0, 1, -1};
        for (int d = 0; d < 4; ++d) {
            const int ni = ci + di[d];
            const int nj = cj + dj[d];
            if (ni < 0 || ni >= nx || nj < 0 || nj >= ny) {
                continue;
            }
            const size_t n = static_cast<size_t>(nj) * nx + static_cast<size_t>(ni);
            if (dist[n] > dist[c] + 1) {
                dist[n] = dist[c] + 1;
                q.push(n);
            }
        }
    }

    // Crest samples: bone-bearing columns BESIDE the teeth, inside the ring.
    // A column through the middle of a tooth is useless - it runs crown, root,
    // apex and only then reaches bone, so its bone extreme sits below the root
    // rather than at the crest. That is why the plan's per-column version
    // removed almost no root.
    std::vector<int32_t> sample(nc, -1);
    for (size_t c = 0; c < nc; ++c) {
        if (boneK[c] < 0 || teethCount[c] > 0) {
            continue;
        }
        if (dist[c] < m_params.crestRingMinVoxels || dist[c] > m_params.crestRingMaxVoxels) {
            continue;
        }
        sample[c] = boneK[c];
    }

    m_crestK.assign(nc, -1);
    std::vector<int32_t> window;

    const int fillReach = m_params.shellDilationVoxels + 1;
    for (int cj = 0; cj < ny; ++cj) {
        for (int ci = 0; ci < nx; ++ci) {
            const size_t c = static_cast<size_t>(cj) * nx + static_cast<size_t>(ci);
            // Every column the dilated shell can touch needs a crest, not just
            // the strict tooth footprint.
            if (teethCount[c] == 0 && dist[c] > fillReach) {
                continue;
            }

            int chosen = -1;
            for (int w = std::max(1, m_params.crestWindowVoxels); w <= 30 && chosen < 0; w += 4) {
                window.clear();
                const int i0 = std::max(0, ci - w);
                const int i1 = std::min(nx - 1, ci + w);
                const int j0 = std::max(0, cj - w);
                const int j1 = std::min(ny - 1, cj + w);
                for (int jj = j0; jj <= j1; ++jj) {
                    const size_t rowBase = static_cast<size_t>(jj) * nx;
                    for (int ii = i0; ii <= i1; ++ii) {
                        const int s = sample[rowBase + static_cast<size_t>(ii)];
                        if (s >= 0) {
                            window.push_back(s);
                        }
                    }
                }
                if (static_cast<int>(window.size()) >= m_params.crestMinSamples) {
                    const size_t mid = window.size() / 2;
                    std::nth_element(window.begin(), window.begin() + mid, window.end());
                    chosen = window[mid];
                }
            }
            if (chosen < 0) {
                continue;   // stays -1: this column is not cut at all
            }

            // Pure sanity, no tuned constant: the crest cannot sit outside the
            // tooth's own extent in this column. This is what bounds the
            // failure mode where a sample came from the palate or the
            // zygomatic process.
            if (teethCount[c] > 0) {
                if (chosen < teethMinK[c]) {
                    chosen = teethMinK[c];
                } else if (chosen > teethMaxK[c]) {
                    chosen = teethMaxK[c];
                }
            }
            m_crestK[c] = chosen;
        }
    }
}

bool ToothLabelVolume::validateCrownFraction() {
    const int nx = m_dim[0];
    const int ny = m_dim[1];
    const int nz = m_dim[2];
    const Grid g{nx, ny, nz};
    const uint8_t teeth = static_cast<uint8_t>(m_teethLabel);

    long total = 0;
    long kept = 0;
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                if ((m_voxel[g.offset(i, j, k)] & kLabelMask) != teeth) {
                    continue;
                }
                ++total;
                const int crest = m_crestK[static_cast<size_t>(j) * nx + static_cast<size_t>(i)];
                if (crest < 0) {
                    ++kept;
                } else if (m_crownTowardHigherK ? (k > crest) : (k < crest)) {
                    ++kept;
                }
            }
        }
    }

    m_crownFraction = total > 0 ? static_cast<double>(kept) / static_cast<double>(total) : 0.0;

    // Outside this band the crest is not describing a crown - most likely the
    // crown-side sense is inverted. Drop the cut rather than feed TEASER an
    // arch of root surfaces; Stage 5 still trims the overlap honestly.
    m_crestCutActive = (m_crownFraction >= m_params.minCrownFraction &&
                        m_crownFraction <= m_params.maxCrownFraction);
    if (!m_crestCutActive) {
        std::fill(m_crestK.begin(), m_crestK.end(), -1);
    }
    return m_crestCutActive;
}

void ToothLabelVolume::occlusalUpWorld(double out[3]) const {
    // The series is axial with an identity orientation, so image +k is world +z
    // and the crown direction reduces to a sign.
    out[0] = 0.0;
    out[1] = 0.0;
    out[2] = m_crownTowardHigherK ? 1.0 : -1.0;
}

bool ToothLabelVolume::isCrownSurfacePoint(const double p[3]) const {
    const int i =
        static_cast<int>(std::lround((p[0] - m_origin[0]) / m_spacing[0])) - m_ext[0];
    const int j =
        static_cast<int>(std::lround((p[1] - m_origin[1]) / m_spacing[1])) - m_ext[2];
    const int k =
        static_cast<int>(std::lround((p[2] - m_origin[2]) / m_spacing[2])) - m_ext[4];

    if (i < 0 || i >= m_dim[0] || j < 0 || j >= m_dim[1] || k < 0 || k >= m_dim[2]) {
        return false;
    }

    const size_t t =
        (static_cast<size_t>(k) * m_dim[1] + static_cast<size_t>(j)) * m_dim[0] +
        static_cast<size_t>(i);
    if ((m_voxel[t] & kFlagShellDilated) == 0) {
        return false;   // Stage 1: not on a tooth's outer surface
    }

    if (!m_crestCutActive) {
        return true;
    }
    const int crest = m_crestK[static_cast<size_t>(j) * m_dim[0] + static_cast<size_t>(i)];
    if (crest < 0) {
        return true;   // no crest here, keep it and let Stage 5 decide
    }
    return m_crownTowardHigherK ? (k > crest) : (k < crest);   // Stage 2
}

vtkSmartPointer<vtkPolyData> ToothLabelVolume::extractCrownSurface(vtkPolyData* surface) const {
    vtkSmartPointer<vtkPolyData> out = vtkSmartPointer<vtkPolyData>::New();
    if (surface == nullptr || surface->GetNumberOfPoints() == 0) {
        return out;
    }

    const vtkIdType n = surface->GetNumberOfPoints();
    std::vector<vtkIdType> remap(static_cast<size_t>(n), -1);

    vtkNew<vtkPoints> pts;
    for (vtkIdType id = 0; id < n; ++id) {
        double p[3];
        surface->GetPoint(id, p);
        if (!isCrownSurfacePoint(p)) {
            continue;
        }
        remap[static_cast<size_t>(id)] = pts->InsertNextPoint(p);
    }
    out->SetPoints(pts);

    surface->BuildCells();
    vtkNew<vtkCellArray> tris;
    vtkNew<vtkIdList> ids;
    const vtkIdType cells = surface->GetNumberOfCells();
    for (vtkIdType c = 0; c < cells; ++c) {
        surface->GetCellPoints(c, ids);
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
    return out;
}

}  // namespace ImageRegistration
