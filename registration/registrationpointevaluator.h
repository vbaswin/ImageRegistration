#pragma once

#include <vtkMatrix4x4.h>
#include <vtkSmartPointer.h>

#include <array>
#include <string>
#include <vector>

namespace ImageRegistration {

struct RmsResult {
    bool valid = false;   // false => rms is meaningless, read `message` instead
    double rms = 0.0;     // average RMS error, same units as the data (mm)
    int pairCount = 0;
    std::vector<double> pairErrors;
    std::string message;
};

class RegistrationPointEvaluator {
   public:
    void savePoint(const std::array<double, 3>& point, bool isStl);
    void clearPoints();
    void setTransform(vtkMatrix4x4* transformMatrix);
    RmsResult calculateRMS() const;

   private:
    std::vector<std::array<double, 3>> m_stlPoints;
    std::vector<std::array<double, 3>> m_cbctPoints;
    vtkSmartPointer<vtkMatrix4x4> m_transformMatrix;
};

}  // namespace ImageRegistration
