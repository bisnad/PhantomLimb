/** \file dab_pl_sim_contour.cpp
*/

#include "dab_pl_sim_contour.h"
#include "clipper/clipper.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

using namespace dab;
using namespace dab::pl;

namespace
{

/// Clipper uses integers. This is the number of steps per unit.
const double sClipperScale = 1000000.0;

} // namespace

Contour::Contour(const std::vector<Vectorf<2>>& pPoints)
: mPoints(pPoints)
{
    if (mPoints.empty()) return;

    mMin = mMax = mPoints.front();
    double doubleArea = 0.0;

    for (size_t pI = 0; pI < mPoints.size(); ++pI)
    {
        // relative to the first point, because this is more precise
        const Vectorf<2> a = mPoints[pI] - mPoints.front();
        const Vectorf<2> b = mPoints[(pI + 1) % mPoints.size()] - mPoints.front();
        doubleArea += static_cast<double>(a.x()) * b.y() - static_cast<double>(a.y()) * b.x();

        mMin = mMin.cwiseMin(mPoints[pI]);
        mMax = mMax.cwiseMax(mPoints[pI]);
    }

    mArea = static_cast<float>(std::abs(doubleArea) * 0.5);
    mCounterClockwise = doubleArea >= 0.0;
}

bool
Contour::contains(const Vectorf<2>& pPoint) const
{
    if ((pPoint.array() < mMin.array()).any() || (pPoint.array() > mMax.array()).any()) return false;

    // counts how often a line from the point to the right crosses the outline
    bool inside = false;
    for (size_t pI = 0, prevI = mPoints.size() - 1; pI < mPoints.size(); prevI = pI++)
    {
        const Vectorf<2>& a = mPoints[pI];
        const Vectorf<2>& b = mPoints[prevI];
        if ((a.y() > pPoint.y()) == (b.y() > pPoint.y())) continue;
        if (pPoint.x() < (b.x() - a.x()) * (pPoint.y() - a.y()) / (b.y() - a.y()) + a.x()) inside = !inside;
    }

    return inside;
}

Vectorf<2>
Contour::closestPoint(const Vectorf<2>& pPoint) const
{
    Vectorf<2> closest = pPoint;
    float minDistance = std::numeric_limits<float>::max();

    for (size_t pI = 0; pI < mPoints.size(); ++pI)
    {
        const Vectorf<2>& start = mPoints[pI];
        const Vectorf<2> edge = mPoints[(pI + 1) % mPoints.size()] - start;
        const float squaredLength = edge.squaredNorm();
        const float position = squaredLength > 0.0f ? (pPoint - start).dot(edge) / squaredLength : 0.0f;
        const Vectorf<2> candidate = start + edge * std::max(0.0f, std::min(position, 1.0f));
        const float distance = (pPoint - candidate).squaredNorm();

        if (distance < minDistance)
        {
            minDistance = distance;
            closest = candidate;
        }
    }

    return closest;
}

Contour
Contour::offset(float pDistance) const
{
    ClipperLib::Path path;
    for (const Vectorf<2>& point : mPoints)
    {
        path.push_back(ClipperLib::IntPoint(std::llround(point.x() * sClipperScale), std::llround(point.y() * sClipperScale)));
    }

    ClipperLib::ClipperOffset clipper;
    clipper.AddPath(path, ClipperLib::jtSquare, ClipperLib::etClosedPolygon);
    ClipperLib::Paths results;
    clipper.Execute(results, pDistance * sClipperScale);

    // holes have a negative area
    const ClipperLib::Path* largest = nullptr;
    double largestArea = 0.0;
    for (const ClipperLib::Path& result : results)
    {
        const double area = ClipperLib::Area(result);
        if (area <= largestArea) continue;
        largestArea = area;
        largest = &result;
    }

    std::vector<Vectorf<2>> points;
    if (largest != nullptr)
    {
        for (const ClipperLib::IntPoint& point : *largest)
        {
            points.push_back(Vectorf<2>(static_cast<float>(point.X / sClipperScale), static_cast<float>(point.Y / sClipperScale)));
        }
    }

    return Contour(points);
}
