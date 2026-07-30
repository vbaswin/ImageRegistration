#pragma once

#include <vtkImageData.h>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ImageRegistration {

enum class Jaw { Unknown, Maxilla, Mandible };

// Reads the CNN's own 5-class segmentation (temp_seg_5class.nii.gz), which the
// DICOM export step merges back into bone and throws away, and answers the two
// geometric questions the registration pipeline needs about a point in the CBCT
// volume's frame:
//
//   Stage 1  is it on the OUTER surface of a tooth?  This tests the label's
//            dilated boundary SHELL, never its interior: the label is solid and
//            includes the pulp chamber, which is soft tissue, so contouring at
//            the full-jaw isovalue creates a spurious closed surface inside
//            every tooth. An "inside the label" test would keep those.
//
//   Stage 2  is it beyond the alveolar crest, i.e. crown rather than root?
//
// Nothing about the two grids is assumed. Dimensions, index orientation and
// which jaw was loaded are all measured against the DICOM volume at load time,
// because the two readers do not agree on index order (vtkDICOMReader defaults
// to MemoryRowOrder BottomUp and flips rows on read; vtkNIFTIImageReader does
// not). If any check fails, loadFor() returns nullptr and the caller must fall
// back to the old threshold path rather than silently misregister.
class ToothLabelVolume {
   public:
    struct Params {
        // Dilation applied to the label's boundary shell, in voxels. The
        // contour sits on the partial-volume transition, within roughly a voxel
        // of the label edge; 2 voxels (0.86 mm at this spacing) is forgiving
        // without reaching the pulp, which is millimetres deeper.
        int shellDilationVoxels = 2;

        // Crest samples come from bone-bearing columns in this ring around the
        // teeth, in voxels. Restricting to the immediate alveolar ring is what
        // keeps the palate, the sinus wall and the zygomatic process out of the
        // estimate - without it the crest lands up to 90 mm off.
        int crestRingMinVoxels = 1;
        int crestRingMaxVoxels = 4;

        // Half-width of the median window that makes the crest robust, in
        // voxels; grows by 4 (up to 30) until crestMinSamples are in range.
        int crestWindowVoxels = 6;
        int crestMinSamples = 8;

        // Sub-sampling stride for the orientation search. 3 keeps it to a few
        // million samples per candidate while preserving the decision margin,
        // which is measured at 1.00 for the true orientation against 0.39 for
        // the best rival.
        int orientationStride = 3;

        // Orientation is accepted only if the winner reaches this Dice against
        // the loaded volume AND beats the runner-up by this ratio.
        double minDice = 0.70;
        double minDiceRatio = 1.25;

        // The crest cut has to retain a plausible share of the tooth label.
        // Measured 0.55-0.68 across all four reference patients, both jaws.
        double minCrownFraction = 0.25;
        double maxCrownFraction = 0.90;
    };

    // Looks for temp_seg_5class.nii.gz beside `dicomFolderPath` (its parent
    // first, then the folder itself). Returns nullptr if there is no usable
    // label file; `report` always receives a human-readable explanation.
    //
    // Two overloads rather than one defaulted `const Params& = Params()`: a
    // default argument sits in the enclosing class's definition but not inside
    // a member function body, so Params' default member initializers are not
    // yet usable there while ToothLabelVolume is still incomplete.
    static std::shared_ptr<ToothLabelVolume> loadFor(const std::string& dicomFolderPath,
                                                     vtkImageData* dicomVolume,
                                                     std::string* report);

    static std::shared_ptr<ToothLabelVolume> loadFor(const std::string& dicomFolderPath,
                                                     vtkImageData* dicomVolume,
                                                     std::string* report,
                                                     const Params& params);

    // Stage 1 + Stage 2 in a single O(1) voxel lookup. `p` is in the DICOM
    // volume's world frame - the same frame vtkFlyingEdges3D emits.
    bool isCrownSurfacePoint(const double p[3]) const;

    // The subset of `surface` whose points pass isCrownSurfacePoint(), carrying
    // over every triangle that survives intact.
    vtkSmartPointer<vtkPolyData> extractCrownSurface(vtkPolyData* surface) const;

    Jaw jaw() const { return m_jaw; }
    int teethLabel() const { return m_teethLabel; }
    int boneLabel() const { return m_boneLabel; }
    double orientationDice() const { return m_dice; }
    bool crestCutActive() const { return m_crestCutActive; }
    double crownFraction() const { return m_crownFraction; }
    const std::string& summary() const { return m_summary; }

    // Unit vector in the DICOM volume's world frame, pointing from the alveolar
    // crest toward the crowns.
    void occlusalUpWorld(double out[3]) const;

   private:
    ToothLabelVolume() = default;

    void buildShell();
    void buildCrestMap();
    bool validateCrownFraction();

    Params m_params;

    int m_dim[3] = {0, 0, 0};
    int m_ext[6] = {0, 0, 0, 0, 0, 0};
    double m_origin[3] = {0.0, 0.0, 0.0};
    double m_spacing[3] = {1.0, 1.0, 1.0};

    Jaw m_jaw = Jaw::Unknown;
    int m_teethLabel = 0;
    int m_boneLabel = 0;
    double m_dice = 0.0;

    // True when the crown lies at HIGHER k than the crest in the DICOM
    // volume's index order. Derived from the jaw and from whether the winning
    // orientation flips k - never assumed.
    bool m_crownTowardHigherK = true;

    bool m_crestCutActive = false;
    double m_crownFraction = 0.0;
    std::string m_summary;

    // One byte per voxel, in the DICOM volume's index order:
    //   bits 0-2  the raw 5-class label (0-5)
    //   bit 3     on the teeth label's boundary shell
    //   bit 4     within shellDilationVoxels of that shell
    std::vector<uint8_t> m_voxel;

    // Alveolar crest slice index per (i,j) column, -1 where undefined.
    std::vector<int32_t> m_crestK;
};

}  // namespace ImageRegistration
