/** \file dab_pl_vis_cross_section.cpp
*/

#include "dab_pl_vis_cross_section.h"

#include <cmath>

using namespace dab;
using namespace dab::pl;

CrossSection::CrossSection()
: CrossSection(circle(6, 0.005f))
{}

CrossSection::CrossSection(const std::vector<Vectorf<3>>& pPoints)
: mPoints(pPoints)
{
    const size_t pointCount = mPoints.size();
    mNormals.reserve(pointCount);

    for (size_t pI = 0; pI < pointCount; ++pI)
    {
        const Vectorf<3>& point = mPoints[pI];
        const Vectorf<3> fromPrev = (point - mPoints[(pI + pointCount - 1) % pointCount]).normalized();
        const Vectorf<3> fromNext = (point - mPoints[(pI + 1) % pointCount]).normalized();

        Vectorf<3> normal = fromPrev + fromNext;
        // in the middle of a straight line, both directions cancel each other out
        if (normal.norm() < 0.001f) normal = point;
        mNormals.push_back(normal.normalized());
    }
}

CrossSection
CrossSection::circle(int pPointCount, float pRadius)
{
    std::vector<Vectorf<3>> points;

    for (int pI = 0; pI < pPointCount; ++pI)
    {
        const float angle = 2.0f * 3.14159265f * static_cast<float>(pI) / static_cast<float>(pPointCount);
        points.push_back(Vectorf<3>(std::cos(angle) * pRadius, std::sin(angle) * pRadius, 0.0f));
    }

    return CrossSection(points);
}
