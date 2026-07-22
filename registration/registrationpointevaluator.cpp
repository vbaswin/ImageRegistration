#include "RegistrationPointEvaluator.h"

#include <vtkNew.h>
#include <vtkTransform.h>

#include <QDebug>
#include <cmath>

namespace ImageRegistration {
namespace {

using Point3D = std::array<double, 3>;

Point3D transformPoint(const Point3D& point, vtkTransform* transform) {
    Point3D transformedPoint{};
    transform->TransformPoint(point.data(), transformedPoint.data());
    return transformedPoint;
}

double squaredDistance(const Point3D& a, const Point3D& b) {
    const double dx = a[0] - b[0];
    const double dy = a[1] - b[1];
    const double dz = a[2] - b[2];

    return dx * dx + dy * dy + dz * dz;
}

}  // namespace

void RegistrationPointEvaluator::savePoint(const std::array<double, 3>& point,
                                           bool isStl) {
    if (isStl) {
        m_stlPoints.push_back(point);
    } else {
        m_cbctPoints.push_back(point);
    }
}

void RegistrationPointEvaluator::clearPoints() {
    m_stlPoints.clear();
    m_cbctPoints.clear();
}

void RegistrationPointEvaluator::setTransform(vtkMatrix4x4* transformMatrix) {
    if (!transformMatrix) {
        m_transformMatrix = nullptr;
        return;
    }

    if (!m_transformMatrix) {
        m_transformMatrix = vtkSmartPointer<vtkMatrix4x4>::New();
    }

    m_transformMatrix->DeepCopy(transformMatrix);
}

RmsResult RegistrationPointEvaluator::calculateRMS() const {
    RmsResult result;

    if (m_stlPoints.empty() && m_cbctPoints.empty()) {
        result.message = "No picked points";
        return result;
    }

    if (m_stlPoints.size() != m_cbctPoints.size()) {
        result.message = "Pick pairs: STL " + std::to_string(m_stlPoints.size()) +
                         " / CBCT " + std::to_string(m_cbctPoints.size());
        return result;
    }

    if (!m_transformMatrix) {
        result.message = std::to_string(m_stlPoints.size()) +
                         " pairs picked - run Auto Register";
        return result;
    }

    vtkNew<vtkTransform> stlToCbctTransform;
    stlToCbctTransform->SetMatrix(m_transformMatrix);

    double sumSquaredDistance = 0.0;
    result.pairErrors.reserve(m_stlPoints.size());

    for (size_t i = 0; i < m_stlPoints.size(); ++i) {
        const Point3D transformedStlPoint =
            transformPoint(m_stlPoints[i], stlToCbctTransform);

        const double pairSquaredDistance =
            squaredDistance(transformedStlPoint, m_cbctPoints[i]);

        result.pairErrors.push_back(std::sqrt(pairSquaredDistance));
        sumSquaredDistance += pairSquaredDistance;
    }

    result.valid = true;
    result.pairCount = static_cast<int>(m_stlPoints.size());
    result.rms = std::sqrt(sumSquaredDistance / m_stlPoints.size());
    return result;
}

}  // namespace ImageRegistration
