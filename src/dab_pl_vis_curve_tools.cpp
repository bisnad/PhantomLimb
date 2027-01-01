/** \file dab_pl_vis_curve_tools.cpp
*/

#include "dab_pl_vis_curve_tools.h"

using namespace dab;
using namespace dab::pl;

int
CurveTools::pointCount(int pControlCount, int pSubdivisionCount)
{
    if (pControlCount < 1 || pSubdivisionCount < 1) return 0;

    return (pControlCount - 1) * pSubdivisionCount + 1;
}

std::vector<Vectorf<3>>
CurveTools::smooth(const std::vector<Vectorf<3>>& pPoints, int pSubdivisionCount, float pTension)
{
    const int controlCount = static_cast<int>(pPoints.size());

    std::vector<Vectorf<3>> curve;
    if (controlCount < 1 || pSubdivisionCount < 1) return curve;
    curve.reserve(pointCount(controlCount, pSubdivisionCount));

    // at both ends, the curve points to the neighbouring point
    auto tangent = [&](int pIndex) -> Vectorf<3>
    {
        const int prevIndex = pIndex > 0 ? pIndex - 1 : 0;
        const int nextIndex = pIndex < controlCount - 1 ? pIndex + 1 : pIndex;
        return (pPoints[nextIndex] - pPoints[prevIndex]).normalized();
    };

    for (int cI = 0; cI < controlCount - 1; ++cI)
    {
        const Vectorf<3>& p0 = pPoints[cI];
        const Vectorf<3>& p3 = pPoints[cI + 1];
        const float handleLength = (p3 - p0).norm() * pTension;
        const Vectorf<3> p1 = p0 + tangent(cI) * handleLength;
        const Vectorf<3> p2 = p3 - tangent(cI + 1) * handleLength;

        for (int s = 0; s < pSubdivisionCount; ++s)
        {
            const float t = static_cast<float>(s) / static_cast<float>(pSubdivisionCount);
            const float u = 1.0f - t;
            curve.push_back(u * u * u * p0 + 3.0f * u * u * t * p1 + 3.0f * u * t * t * p2 + t * t * t * p3);
        }
    }

    curve.push_back(pPoints.back());

    return curve;
}

std::vector<float>
CurveTools::linear(const std::vector<float>& pValues, int pSubdivisionCount)
{
    std::vector<float> curve;
    if (pValues.empty() || pSubdivisionCount < 1) return curve;
    curve.reserve(pointCount(static_cast<int>(pValues.size()), pSubdivisionCount));

    for (size_t vI = 0; vI + 1 < pValues.size(); ++vI)
    {
        for (int s = 0; s < pSubdivisionCount; ++s)
        {
            const float t = static_cast<float>(s) / static_cast<float>(pSubdivisionCount);
            curve.push_back((1.0f - t) * pValues[vI] + t * pValues[vI + 1]);
        }
    }

    curve.push_back(pValues.back());

    return curve;
}
