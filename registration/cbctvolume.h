#pragma once

// The CBCT/CT volume as the registration sees it: geometry in LPS, the values
// exactly as stored (no HU mapping) and the padding (no data). Wraps the
// vtkImageData without copying.

#include <vtkImageData.h>

#include <cstdint>
#include <string>
#include <vector>

#include "RegistrationTypes.h"
#include "regmath.h"

namespace ImageRegistration {

class CbctVolume {
   public:
    bool init(vtkImageData* image, const double indexToLps16[16],
              std::string* error);

    const int* dims() const { return m_dims; }
    const double* spacing() const { return m_spacing; }
    const rm::Affine& indexToLps() const { return m_i2l; }
    const rm::Affine& lpsToIndex() const { return m_l2i; }
    // The vtkImageData's physical frame (origin + direction * index * spacing).
    const rm::Affine& indexToData() const { return m_i2d; }
    double maxSpacing() const;

    // The value range the AI and the crown surface see (padding included):
    // the stored values plus valueOffset(), which is 0 unless the AI-driven
    // retry chose another (dentalregistrationengine.cpp).
    double minValue() const { return m_rawMin + m_valueOffset; }
    double maxValue() const { return m_rawMax + m_valueOffset; }
    void setValueOffset(double offset) { m_valueOffset = offset; }
    double valueOffset() const { return m_valueOffset; }
    // Stored values of the histogram peaks (padding excluded), lowest first.
    const std::vector<double>& histogramPeaks() const { return m_peaks; }
    const std::string& summary() const { return m_summary; }

    // Batch samplers at LPS points. They never touch shared state.
    // 1 = inside the volume by at least marginMm and no padding voxel within
    // about marginMm.
    void validAt(const rm::V3* p, size_t n, double marginMm, uint8_t* out) const;

    // Values (stored + valueOffset) of voxels i0..i1 (inclusive) of row (j, k).
    void readRow(int j, int k, int i0, int i1, float* out) const;
    bool paddingAt(int i, int j, int k) const;
    // Padding: one exact raw value (the minimum) marking no data, such as the
    // fill outside the mask of a Mandible/Maxilla export.
    bool hasPadding() const { return m_hasPadding; }
    double paddingShare() const { return m_paddingShare; }


   private:
    template <typename T>
    friend struct CbctTyped;

    vtkImageData* m_image = nullptr;
    const void* m_scalars = nullptr;
    int m_type = 0;
    int m_dims[3] = {0, 0, 0};
    double m_spacing[3] = {1, 1, 1};
    rm::Affine m_i2l, m_l2i, m_i2d;

    double m_rawMin = 0.0, m_rawMax = 0.0;
    bool m_hasPadding = false;
    double m_paddingRaw = 0.0;
    double m_paddingShare = 0.0;
    double m_valueOffset = 0.0;
    std::vector<double> m_peaks;


    std::string m_summary;
};

}  // namespace ImageRegistration
